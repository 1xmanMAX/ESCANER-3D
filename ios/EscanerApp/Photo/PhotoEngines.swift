#if canImport(EscanerColmap)
import EscanerColmap
#endif
import EscanerCore
import PhotosUI
import SwiftUI
import simd

/// Formas de pasar de unas fotos sin más datos a un modelo. Todas parten de lo mismo y dan lo mismo, para poder compararlas.
enum PhotoEngine: String, CaseIterable, Identifiable {
    case own, apple, mixed, colmap
    var id: String { rawValue }

    var title: String {
        switch self {
        case .own: "Motor propio"
        case .apple: "Apple Object Capture"
        case .mixed: "Apple + motor propio"
        case .colmap: "COLMAP"
        }
    }

    var detail: String {
        switch self {
        case .own: "Coloca las fotos como COLMAP (puntos SIFT y ajuste de haces) y mide la forma con nuestra fotogrametría en la GPU. Todo código nuestro."
        case .apple: "El motor cerrado de Apple. En el iPhone solo da el detalle «reducido»."
        case .mixed: "Apple coloca las fotos y da una primera forma; nuestra fotogrametría la afina."
        case .colmap: "El programa abierto de referencia coloca las fotos y nuestra fotogrametría mide la forma: así se ve quién las coloca mejor. Tarda bastante más y usa alrededor de 1 GB de memoria: mejor con 20 a 40 fotos."
        }
    }

    var symbol: String {
        switch self {
        case .own: "cpu"
        case .apple: "apple.logo"
        case .mixed: "plus.square.on.square"
        case .colmap: "globe"
        }
    }

    /// COLMAP se compila aparte (scripts/build-colmap-ios.sh) y no va en todas las versiones.
    static var available: [PhotoEngine] {
        #if canImport(EscanerColmap)
        allCases
        #else
        allCases.filter { $0 != .colmap }
        #endif
    }

    struct Made { let mesh: ScanMesh; let note: String }

    /// `folder/dataset/images` tiene que tener ya las fotos, derechas. Deja `malla.ply` y, si puede, las poses en `dataset/sparse/0`.
    func run(_ folder: URL, object: Bool, ordered: Bool, progress: @escaping @Sendable (String, Double) -> Void) async throws -> Made {
        let dataset = folder.appending(path: "dataset", directoryHint: .isDirectory)
        switch self {
        case .own, .colmap:
            let step = PhotoTexture.Progress()
            step.onChange = { v in progress("Buscando desde dónde se hizo cada foto…", v * 0.4) }
            return try await withTaskCancellationHandler {
                try await Task.detached(priority: .userInitiated) {
                    var info = EscColocaInforme(), error = [CChar](repeating: 0, count: 512)
                    let code = withExtendedLifetime(step) { self.place(dataset, step, &info, &error) }
                    if code == 1 || step.cancelled { throw CancellationError() }
                    guard code == 0 else { throw PhotogrammetryReconstructor.Failure.failed(String(cString: error)) }
                    guard info.puestas >= 6 else {
                        throw PhotogrammetryReconstructor.Failure.failed("Solo se han podido colocar \(info.puestas) de \(info.fotos) fotos. Haz más, y más juntas: cada una debe repetir más de la mitad de la anterior.")
                    }
                    step.restart()
                    step.onChange = { v in progress("Midiendo la forma…", 0.4 + v * 0.55) }
                    // El centro de lo que se mira queda en el origen, con las cámaras a distancia 1.
                    let mesh = try Self.shape(dataset, guide: nil, box: object ? [-0.6, -0.6, -0.6, 0.6, 0.6, 0.6] : nil, step)
                    let note = String(format: "%d de %d fotos colocadas, %.2f px de error%@", info.puestas, info.fotos, info.error, info.focal_supuesta == 1 ? ", sin saber la óptica" : "")
                    return Made(mesh: try Self.keep(mesh, folder), note: note)
                }.value
            } onCancel: { step.cancelled = true }
        case .apple, .mixed:
            let share = self == .apple ? 0.95 : 0.5
            let out = try await PhotogrammetryReconstructor.run(images: dataset.appending(path: "images"), output: folder, ordered: ordered, object: object) { progress("Reconstruyendo con Apple…", $0 * share) }
            let step = PhotoTexture.Progress()
            step.onChange = { v in progress("Midiendo la forma…", 0.5 + v * 0.45) }
            return try await withTaskCancellationHandler {
                try await Task.detached(priority: .userInitiated) {
                    let (first, _) = try PhotogrammetryReconstructor.adopt(out, folder: folder, arkit: false), note = "\(out.poses.count) fotos colocadas"
                    guard self == .mixed else { return Made(mesh: first, note: note) }
                    guard ScanFolder(url: folder).hasDataset else { throw PhotogrammetryReconstructor.Failure.failed("Apple no ha dicho desde dónde se hizo cada foto.") }
                    let (lo, hi) = first.bounds(), m = (hi - lo) * 0.1, (a, b) = (lo - m, hi + m)
                    let mesh = try Self.shape(dataset, guide: first, box: [a.x, a.y, a.z, b.x, b.y, b.z], step)
                    return Made(mesh: try Self.keep(mesh, folder), note: note)
                }.value
            } onCancel: { step.cancelled = true }
        }
    }

    /// Desde dónde se hizo cada foto.
    private func place(_ dataset: URL, _ step: PhotoTexture.Progress, _ info: inout EscColocaInforme, _ error: inout [CChar]) -> Int32 {
        let user = Unmanaged.passUnretained(step).toOpaque(), room = error.count
        #if canImport(EscanerColmap)
        if self == .colmap {
            var made = EscColmapInforme()
            let code = dataset.path.withCString { esc_colmap_coloca($0, Int32(ESC_COLMAP_INCREMENTAL), 0, 0, 0, Self.report, user, &made, &error, room) }
            (info.fotos, info.puestas, info.puntos, info.error, info.focal, info.focal_supuesta) = (made.fotos, made.puestas, made.puntos, made.error, made.focal, made.focal_supuesta)
            return code
        }
        #endif
        return dataset.path.withCString { esc_coloca_fotos($0, 0, nil, 0, Self.report, user, &info, &error, room) }
    }

    private static let report: EscTexturaProgreso = { v, user in Unmanaged<PhotoTexture.Progress>.fromOpaque(user!).takeUnretainedValue().report(Double(v)) ? 1 : 0 }

    private static func shape(_ dataset: URL, guide: ScanMesh?, box: [Float]?, _ step: PhotoTexture.Progress) throws -> ScanMesh {
        var out: OpaquePointer?, error = [CChar](repeating: 0, count: 512)
        let user = Unmanaged.passUnretained(step).toOpaque()
        let code = withExtendedLifetime((step, guide)) {
            dataset.path.withCString { d in
                if let box { return esc_densa(d, guide?.handle, box, 1280, 0, report, user, &out, &error, error.count) }
                return esc_densa(d, guide?.handle, nil, 1280, 0, report, user, &out, &error, error.count)
            }
        }
        if code == 1 { throw CancellationError() }
        guard code == 0, let out else { throw PhotogrammetryReconstructor.Failure.failed(String(cString: error)) }
        return ScanMesh(handle: out)
    }

    private static func keep(_ mesh: ScanMesh, _ folder: URL) throws -> ScanMesh {
        try mesh.export(to: folder.appending(path: "malla.ply"), format: .meshPLY)
        try? mesh.export(to: folder.appending(path: "dataset/init.ply"), format: .gaussianPLY)
        ScanFolder(url: folder).markImproved(true)
        return mesh
    }
}

/// Las mismas fotos con cada motor: qué tarda, cuánta memoria usa y cómo queda. Aparte del modo normal, que no cambia.
struct PhotoEngineTestView: View {
    private struct Source: Identifiable, Hashable { let folder: URL; let name: String; let photos: Int; var id: URL { folder } }
    private struct Run: Identifiable { let id = UUID(); let engine: PhotoEngine; var cost: StepCost?; var note = ""; var failed = false; var result: ScanResult? }

    @State private var sources: [Source] = []
    @State private var source: Source?
    @State private var items: [PhotosPickerItem] = []
    @State private var object = true
    @State private var runs: [Run] = []
    @State private var current: PhotoEngine?
    @State private var status = ""
    @State private var progress = 0.0
    @State private var copying = false
    @State private var problem: String?
    @State private var shown: ScanResult?
    @State private var job: Task<Void, Never>?

    private var busy: Bool { current != nil || copying }

    var body: some View {
        List {
            Section {
                if !sources.isEmpty {
                    Picker("Fotos", selection: $source) {
                        Text("Elige unas").tag(Source?.none)
                        ForEach(sources) { Text("\($0.name) (\($0.photos))").tag(Source?.some($0)) }
                    }
                    .pickerStyle(.navigationLink)
                }
                PhotosPicker(selection: $items, maxSelectionCount: 200, matching: .any(of: [.videos, .images])) { Label("Traer fotos o un vídeo", systemImage: "photo.on.rectangle") }
                Picker("Qué se ve", selection: $object) {
                    Text("Un objeto").tag(true)
                    Text("Un espacio").tag(false)
                }
                .pickerStyle(.segmented)
            } header: { Text("1. Las fotos") } footer: { Text("Valen las de cualquier escaneo que aún las conserve: aquí se usan sin su posición ni el LiDAR. Mejor de 30 a 60, y de un objeto: una habitación sale casi vacía.") }
            .disabled(busy)
            Section {
                ForEach(PhotoEngine.available) { e in
                    Button { start(e) } label: {
                        Label {
                            VStack(alignment: .leading, spacing: 2) {
                                Text("Probar \(e.title)").font(.headline)
                                Text(e.detail).font(.caption).foregroundStyle(.secondary)
                            }
                        } icon: { Image(systemName: e.symbol) }
                    }
                    .disabled(busy || source == nil)
                }
                if !PhotoEngine.available.contains(.colmap) { Label {
                    VStack(alignment: .leading, spacing: 2) {
                        Text("COLMAP").font(.headline)
                        Text("El programa abierto de referencia. Se está preparando para el iPhone.").font(.caption)
                    }
                } icon: { Image(systemName: "hourglass") }
                .foregroundStyle(.secondary) }
            } header: { Text("2. El motor") }
            if busy {
                Section {
                    VStack(alignment: .leading, spacing: 10) {
                        Text(status)
                        ProgressView(value: progress)
                        Text("No bloquees el iPhone. Puede tardar varios minutos.").font(.caption).foregroundStyle(.secondary)
                    }
                    Button("Cancelar", role: .destructive) { job?.cancel() }
                }
            }
            if let problem { Section { Label(problem, systemImage: "exclamationmark.triangle").foregroundStyle(.orange) } }
            if !runs.isEmpty {
                Section {
                    ForEach(runs) { r in
                        Button { shown = r.result } label: {
                            VStack(alignment: .leading, spacing: 4) {
                                HStack {
                                    Text(r.engine.title).font(.headline)
                                    Spacer()
                                    if r.result != nil { Text("Ver").foregroundStyle(.tint) }
                                }
                                if let c = r.cost { Text(summary(c, r.result?.mesh)).font(.callout.monospacedDigit()) }
                                Text(r.note).font(.caption).foregroundStyle(r.failed ? .orange : .secondary)
                            }
                        }
                        .buttonStyle(.plain)
                        .disabled(r.result == nil)
                    }
                } header: { Text("3. Compara") } footer: { Text("Cada prueba queda también en la biblioteca, con el nombre del motor. El tamaño no es real en ninguna.") }
            }
        }
        .navigationTitle("Probar motores de fotos")
        .navigationBarTitleDisplayMode(.inline)
        .navigationDestination(item: $shown) { MeshResultView(result: $0) }
        .task { if sources.isEmpty { await load() } }
        .onChange(of: items) { _, new in
            guard !new.isEmpty else { return }
            items = []
            bring(new)
        }
        .onDisappear { if shown == nil { job?.cancel() } }
    }

    private func summary(_ c: StepCost, _ mesh: ScanMesh?) -> String {
        let time = c.seconds < 90 ? "\(Int(c.seconds.rounded())) s" : String(format: "%d min %02d s", Int(c.seconds) / 60, Int(c.seconds) % 60)
        return "\(time) · \(c.peakMB) MB" + (mesh.map { " · \($0.triangleCount.formatted()) triángulos" } ?? "") + (c.heatWorst >= 2 ? " · se ha calentado" : "")
    }

    private func load() async {
        sources = await Task.detached {
            ScanStorage.allScans().compactMap { folder in
                let names = (try? FileManager.default.contentsOfDirectory(atPath: folder.appending(path: "dataset/images").path)) ?? []
                let n = names.filter { $0.lowercased().hasSuffix(".jpg") }.count, f = ScanFolder(url: folder)
                // Las pruebas ya hechas repiten las fotos de otro.
                guard n >= 12, !f.isTour, !f.isPhoto3D, !FileManager.default.fileExists(atPath: folder.appending(path: "prueba.txt").path) else { return nil }
                return Source(folder: folder, name: f.name ?? folder.lastPathComponent, photos: n)
            }
        }.value
    }

    private func bring(_ picked: [PhotosPickerItem]) {
        (copying, problem, progress, status) = (true, nil, 0, "Copiando…")
        job = Task {
            let folder = ScanStorage.newScanFolder(prefix: "fotos")
            do {
                let (n, _) = try await PhotoImport.bring(picked, to: folder.appending(path: "dataset/images", directoryHint: .isDirectory)) { text, p in (status, progress) = (text ?? status, p) }
                guard n >= 12 else { throw PhotogrammetryReconstructor.Failure.failed("Solo hay \(n) fotos. Hacen falta al menos 12, y mejor más de 30.") }
                ScanFolder(url: folder).rename("Fotos para probar (\(n))")
                await load()
                source = sources.first { $0.folder.lastPathComponent == folder.lastPathComponent }
            } catch {
                try? FileManager.default.removeItem(at: folder)
                if !(error is CancellationError) { problem = error.localizedDescription }
            }
            copying = false
        }
    }

    private func start(_ engine: PhotoEngine) {
        guard let source, !busy else { return }
        PhotoTexture.stopAll()
        (current, problem, progress, status) = (engine, nil, 0, "Preparando…")
        UIApplication.shared.isIdleTimerDisabled = true
        let object = object
        job = Task {
            var run = Run(engine: engine)
            let folder = ScanStorage.newScanFolder(prefix: "fotos"), images = folder.appending(path: "dataset/images", directoryHint: .isDirectory)
            do {
                try await Task.detached {
                    let fm = FileManager.default
                    try fm.createDirectory(at: images, withIntermediateDirectories: true)
                    // Sin duplicar los datos: la misma foto con dos nombres.
                    for f in try fm.contentsOfDirectory(at: source.folder.appending(path: "dataset/images"), includingPropertiesForKeys: nil) where f.pathExtension.lowercased() == "jpg" {
                        try fm.linkItem(at: f, to: images.appending(path: f.lastPathComponent))
                    }
                    try Data("\(engine.rawValue)\n".utf8).write(to: folder.appending(path: "prueba.txt"))
                    if object { try Data("Modo objeto\n".utf8).write(to: folder.appending(path: "objeto.txt")) }
                }.value
                let made = await StepMeter.measure(engine.title, folder) { () -> Result<PhotoEngine.Made, Error> in
                    do {
                        return .success(try await engine.run(folder, object: object, ordered: false) { text, p in Task { @MainActor in if current != nil { (status, progress) = (text, p) } } })
                    } catch { return .failure(error) }
                }
                run.cost = ScanReport.load(folder)?.steps?.last
                let out = try made.get()
                (run.note, run.result) = (out.note, ScanResult(mesh: out.mesh, folder: folder))
                ScanFolder(url: folder).rename("\(engine.title) · \(source.name)")
                runs.append(run)
            } catch {
                try? FileManager.default.removeItem(at: folder) // solo lo que ha creado esta prueba: las fotos siguen en su sitio
                if !(error is CancellationError) {
                    (run.failed, run.note) = (true, error.localizedDescription)
                    runs.append(run)
                }
            }
            current = nil
            UIApplication.shared.isIdleTimerDisabled = false
        }
    }
}
