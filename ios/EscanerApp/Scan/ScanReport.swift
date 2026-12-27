import EscanerCore
import Foundation
import simd
import SwiftUI

/// Informe de cada escaneo: qué ha salido bien, qué mal y con qué ajustes. Se guarda solo en `informe.json`, sin fotos ni ubicación,
/// y viaja con los datos del escaneo si se comparten.
struct ScanReport: Codable {
    struct Problem: Codable, Identifiable {
        var code: String
        var text: String
        var advice: String
        var serious: Bool
        var id: String { code }
    }

    var app = LicensesView.version
    var date = Date()
    var mode = ""
    var object = false
    var voxelMM = 0.0
    var aiLive = false
    var refinePoses = false
    /// Opcional: los informes anteriores a la 0.9.8 no lo llevan.
    var splitSides: Bool?
    var seconds = 0.0
    var frames = 0
    var dropped = 0
    var photos = 0
    /// Parte del tiempo (0–1) con cada aviso en pantalla y con el seguimiento de ARKit perdido.
    var warnings: [String: Double] = [:]
    var trackingLost = 0.0
    /// Cuánto se ha llegado a corregir la posición de ARKit (mm, en la cámara).
    var maxDriftMM = 0.0
    var minFreeMB = 0
    var fusionMS = 0.0
    var aiMS = 0.0
    /// Parte del objeto escaneada (0–1) según «Qué falta».
    var covered: Double?
    var triangles = 0
    var looseParts = 0
    /// Lo que se ha hecho después (afinar, texturas…) y cómo ha ido.
    var events: [String] = []
    /// Tiempo, memoria y temperatura de cada paso, y en qué iPhone. Opcional: desde la 0.17.
    var steps: [StepCost]?
    var device: String?
    /// Lo que dice quien ha escaneado.
    var opinion: [String] = []
    var comment = ""

    static func url(_ folder: URL) -> URL { folder.appending(path: "informe.json") }

    static func load(_ folder: URL) -> ScanReport? {
        guard let data = try? Data(contentsOf: url(folder)) else { return nil }
        let d = JSONDecoder()
        d.dateDecodingStrategy = .iso8601
        return try? d.decode(ScanReport.self, from: data)
    }

    func save(_ folder: URL) {
        let e = JSONEncoder()
        e.dateEncodingStrategy = .iso8601
        e.outputFormatting = [.prettyPrinted, .sortedKeys]
        try? e.encode(self).write(to: Self.url(folder), options: .atomic)
    }

    /// Añade algo a un informe ya guardado. Los escaneos de versiones anteriores no tienen.
    @MainActor static func note(_ folder: URL, _ event: String) {
        guard var r = load(folder) else { return }
        r.events.append(event)
        r.save(folder)
    }

    @MainActor static func note(_ folder: URL, _ cost: StepCost) {
        var r = load(folder) ?? ScanReport()
        r.steps = (r.steps ?? []) + [cost]
        var u = utsname()
        uname(&u)
        r.device = withUnsafeBytes(of: &u.machine) { String(decoding: $0.prefix { $0 != 0 }, as: UTF8.self) } + " · iOS " + ProcessInfo.processInfo.operatingSystemVersionString
        r.save(folder)
    }

    var problems: [Problem] {
        var out: [Problem] = []
        func add(_ code: String, _ serious: Bool, _ text: String, _ advice: String) { out.append(Problem(code: code, text: text, advice: advice, serious: serious)) }
        func share(_ start: String) -> Double { warnings.filter { $0.key.hasPrefix(start) }.values.reduce(0, +) }
        if trackingLost > 0.1 {
            add("seguimiento", true, "El iPhone perdió la posición el \(percent(trackingLost)) del tiempo", "Apunta a zonas con dibujo o relieve, no solo a una pared lisa.")
        }
        if share("Muévete más despacio") > 0.1 { add("rapido", true, "Demasiado rápido el \(percent(share("Muévete"))) del tiempo", "Muévete más despacio: las fotos salen movidas.") }
        if share("Hay poca luz") > 0.2 { add("luz", true, "Poca luz el \(percent(share("Hay poca luz"))) del tiempo", "Enciende más luces: las fotos ayudan a corregir la forma.") }
        if share("Aléjate") > 0.2 { add("cerca", false, "Demasiado cerca a ratos", "A menos de 25 cm el LiDAR no mide bien.") }
        if share("Acércate") > 0.2 { add("lejos", false, "Demasiado lejos a ratos", "A más de 3 metros se pierde el detalle.") }
        if frames > 0, seconds > 0, frames < 60 { add("corto", false, "Escaneo muy corto (\(frames) fotogramas)", "Dale una vuelta completa, y otra más alta.") }
        if object, let covered, covered < 0.85 { add("falta", true, "Falta por escanear cerca del \(percent(1 - covered)) del objeto", "Usa «Añadir más datos» y sigue las marcas rojas.") }
        if photos > 0, photos < 20, object { add("fotos", false, "Pocas fotos (\(photos))", "Con más de 30 alrededor, el modelo se puede afinar mucho mejor.") }
        if maxDriftMM > 30 { add("deriva", false, String(format: "La posición se corrigió hasta %.0f mm", maxDriftMM), "Si ves superficies dobles, repite más despacio.") }
        if dropped > frames * 2 { add("lento", false, "El iPhone no daba abasto: \(dropped) fotogramas sin usar", "Prueba con menos resolución o sin IA en directo.") }
        if minFreeMB > 0, minFreeMB < 700 { add("memoria", false, "Memoria muy justa (\(minFreeMB) MB libres)", "Divide el escaneo o baja la resolución.") }
        if looseParts > 40 { add("ruido", false, "\(looseParts) trozos sueltos alrededor", "Aísla lo que quieres con «Medir y recortar», pestaña «Objeto».") }
        return out
    }

    private func percent(_ v: Double) -> String { "\(Int((v * 100).rounded())) %" }

    /// Todos los informes en un solo archivo, sin fotos ni mallas, para enviarlos.
    static func bundle() -> URL? {
        let all = ScanStorage.allScans().compactMap { f in load(f).map { (f.lastPathComponent, $0) } }
        guard !all.isEmpty else { return nil }
        let e = JSONEncoder()
        e.dateEncodingStrategy = .iso8601
        e.outputFormatting = [.prettyPrinted, .sortedKeys]
        let out = URL.temporaryDirectory.appending(path: "informes-escaner3d.json")
        guard let data = try? e.encode(Dictionary(all, uniquingKeysWith: { a, _ in a })), (try? data.write(to: out, options: .atomic)) != nil else { return nil }
        return out
    }
}

/// Lo que se apunta mientras se escanea. Los contadores de pantalla van en el hilo principal; el resto, en la cola de fusión.
final class ScanReportBuilder {
    private var ticks = 0, lost = 0
    private var shown: [String: Int] = [:]
    private var drift = 0.0
    private var free = Int.max
    private let started = Date()

    /// Dos veces por segundo, en el hilo principal.
    func tick(advice: String, tracking: Bool) {
        ticks += 1
        if !tracking { lost += 1 }
        if !advice.isEmpty { shown[advice, default: 0] += 1 }
    }

    /// En la cola de fusión, tras cada fotograma.
    func fused(correction c: simd_float4x4, camera: simd_float4x4) {
        let p = camera.columns.3
        drift = max(drift, Double(simd_distance(c * p, p)) * 1000)
        free = min(free, Int(os_proc_available_memory() / 1_048_576))
    }

    func fill(_ r: inout ScanReport) {
        let n = Double(max(ticks, 1))
        r.warnings = shown.mapValues { Double($0) / n }
        r.trackingLost = Double(lost) / n
        r.maxDriftMM = drift
        r.minFreeMB = free == .max ? 0 : free
        r.seconds = Date().timeIntervalSince(started)
    }
}

/// El informe en la pantalla del resultado: avisos claros y qué ha fallado según quien escanea.
struct ScanReportView: View {
    let folder: URL
    @State private var report: ScanReport?
    @State private var comment = ""
    static let opinions = ["Lo plano sale ondulado", "Falta una parte", "Ruido en los bordes", "Cables o piezas finas aplastados", "Superficies dobles", "Colores mal puestos", "Ha salido bien"]

    var body: some View {
        List {
            if let r = report {
                Section("Lo que ha notado la app") {
                    if r.problems.isEmpty { Label("Sin problemas durante el escaneo", systemImage: "checkmark.circle.fill").foregroundStyle(.green) }
                    ForEach(r.problems) { p in
                        Label {
                            VStack(alignment: .leading, spacing: 2) {
                                Text(p.text)
                                Text(p.advice).font(.caption).foregroundStyle(.secondary)
                            }
                        } icon: { Image(systemName: p.serious ? "exclamationmark.triangle.fill" : "info.circle").foregroundStyle(p.serious ? .orange : .blue) }
                    }
                }
                Section {
                    ForEach(Self.opinions, id: \.self) { o in
                        Button {
                            if let i = report?.opinion.firstIndex(of: o) { report?.opinion.remove(at: i) } else { report?.opinion.append(o) }
                            keep()
                        } label: {
                            HStack { Text(o); Spacer(); if r.opinion.contains(o) { Image(systemName: "checkmark").foregroundStyle(.tint) } }
                        }
                        .foregroundStyle(.primary)
                    }
                    TextField("Qué ha fallado y dónde", text: $comment, axis: .vertical)
                } header: { Text("¿Qué ves tú?") } footer: { Text("Se guarda con el escaneo. Sirve para saber qué corregir primero.") }
                Section("Datos") {
                    LabeledContent("Duración", value: "\(Int(r.seconds)) s")
                    LabeledContent("Fotogramas", value: "\(r.frames)")
                    LabeledContent("Fotos", value: "\(r.photos)")
                    LabeledContent("Vóxel", value: String(format: "%.1f mm", r.voxelMM))
                    LabeledContent("Corrección de posición", value: String(format: "%.0f mm", r.maxDriftMM))
                    LabeledContent("Triángulos", value: "\(r.triangles)")
                    ForEach(Array(r.events.enumerated()), id: \.offset) { Text($0.element).font(.caption) }
                }
            } else {
                ContentUnavailableView("Sin informe", systemImage: "doc.text.magnifyingglass", description: Text("Este escaneo es de una versión anterior."))
            }
            Section {
                ShareLink(items: ScanFolder(url: folder).shareData) { Label("Enviar informe y datos del escaneo", systemImage: "paperplane") }
                    .disabled(ScanFolder(url: folder).shareData.isEmpty)
            } footer: { Text("Incluye las medidas del sensor y fotos reducidas, donde se ve lo que hayas escaneado. Solo salen del iPhone si las compartes.") }
        }
        .navigationTitle("Revisión del escaneo")
        .navigationBarTitleDisplayMode(.inline)
        .onAppear { report = ScanReport.load(folder); comment = report?.comment ?? "" }
        .onDisappear {
            guard report != nil, report?.comment != comment else { return }
            keep()
        }
    }

    /// Solo lo que dice quien escanea: mientras tanto, la mejora puede haber apuntado cosas en el archivo.
    private func keep() {
        guard let report, var saved = ScanReport.load(folder) else { return }
        (saved.opinion, saved.comment) = (report.opinion, comment)
        saved.save(folder)
    }
}
