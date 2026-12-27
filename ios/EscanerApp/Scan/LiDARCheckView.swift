import ARKit
import EscanerCore
import SwiftUI

/// Compara el LiDAR (y la profundidad IA) con una cinta métrica apuntando a una pared lisa.
///
/// No se sabe si el del iPhone mide de más o de menos: aquí se mide y, si falla siempre lo mismo, se
/// corrige. (Los 2 cm que parecía leer corto el iPad de ARKitScenes son casi seguro del láser.)
@Observable
final class LiDARChecker: NSObject, ARSessionDelegate {
    struct Reading {
        var lidar: Float
        var ai: Float?
        var tilt: Float
        var spread: Float   // variación entre fotogramas (m)
    }

    let session = ARSession()
    private(set) var live: Reading?
    private(set) var message = "Apunta a una pared lisa, mate y clara"
    private(set) var aiName: String?
    @ObservationIgnored private let queue = DispatchQueue(label: "escaner.comprobacion", qos: .userInitiated)
    /// Llega más tarde: el LiDAR se enseña sin esperarla. En la cola.
    @ObservationIgnored private var enhancer: DepthEnhancer?
    @ObservationIgnored private var lidar: [Float] = []
    @ObservationIgnored private var ai: [Float] = []
    @ObservationIgnored private var busy = false

    override init() {
        super.init()
        session.delegate = self
    }

    @MainActor func start() {
        if ScanSettings.shared.aiDepth, let loading = DepthEnhancer.shared(voxelSize: ScanSettings.shared.scanVoxel) {
            Task { let ready = await loading.value; queue.async { self.enhancer = ready } }
        }
        let config = ARWorldTrackingConfiguration()
        config.frameSemantics = .sceneDepth
        session.run(config, options: [.resetTracking])
    }

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        guard !busy else { return }
        busy = true
        queue.async { [self] in
            let a = wall(frame)
            // La red es lenta: una de cada varias medidas basta para la mediana.
            let b = a == nil ? nil : enhancer.flatMap { e in e.enhance(frame, aligned: false).flatMap { wall($0, frame) } }
            let name = enhancer?.kind.title
            if let a { push(&lidar, a.distance) } else { lidar = []; ai = [] }
            if let b { push(&ai, b.distance) }
            let reading: Reading? = a.flatMap { a in
                guard lidar.count >= 10 else { return nil }
                let s = lidar.sorted()
                return Reading(lidar: s[s.count / 2], ai: ai.isEmpty ? nil : ai.sorted()[ai.count / 2],
                               tilt: a.tilt_deg, spread: s[s.count * 9 / 10] - s[s.count / 10])
            }
            DispatchQueue.main.async { [self] in
                live = reading
                aiName = name
                message = a == nil ? "Apunta a una pared lisa, mate y clara" : reading == nil ? "Midiendo…" : "Mantén el iPhone quieto"
                busy = false
            }
        }
    }

    private func push(_ list: inout [Float], _ v: Float) {
        // Si el iPhone se mueve, empezar de nuevo.
        if let last = list.last, abs(last - v) > 0.02 { list = [] }
        list.append(v)
        if list.count > 40 { list.removeFirst() }
    }

    private func wall(_ frame: ARFrame) -> EscPlaneCheck? {
        guard let data = frame.sceneDepth else { return nil }
        let (d, c) = (data.depthMap, data.confidenceMap)
        CVPixelBufferLockBaseAddress(d, .readOnly)
        if let c { CVPixelBufferLockBaseAddress(c, .readOnly) }
        defer {
            CVPixelBufferUnlockBaseAddress(d, .readOnly)
            if let c { CVPixelBufferUnlockBaseAddress(c, .readOnly) }
        }
        let (w, h) = (CVPixelBufferGetWidth(d), CVPixelBufferGetHeight(d))
        var out = EscPlaneCheck()
        let rc = esc_wall_distance(
            CVPixelBufferGetBaseAddress(d)?.assumingMemoryBound(to: Float.self), UInt32(w), UInt32(h), UInt32(CVPixelBufferGetBytesPerRow(d)),
            c.flatMap { CVPixelBufferGetBaseAddress($0)?.assumingMemoryBound(to: UInt8.self) }, c.map { UInt32(CVPixelBufferGetBytesPerRow($0)) } ?? 0,
            intrinsics(frame, w, h), &out)
        return rc == 0 ? out : nil
    }

    private func wall(_ o: DepthEnhancer.Output, _ frame: ARFrame) -> EscPlaneCheck? {
        var out = EscPlaneCheck()
        let rc = esc_wall_distance(o.depth, UInt32(o.width), UInt32(o.height), UInt32(o.width * 4), nil, 0, intrinsics(frame, o.width, o.height), &out)
        return rc == 0 ? out : nil
    }

    private func intrinsics(_ frame: ARFrame, _ w: Int, _ h: Int) -> EscIntrinsics {
        let size = frame.camera.imageResolution
        return frame.camera.intrinsics.scaled(sx: Float(w) / Float(size.width), sy: Float(h) / Float(size.height))
    }
}

struct LiDARCheckView: View {
    struct Sample: Identifiable {
        let id = UUID()
        let real: Double, lidar: Double, ai: Double?
    }

    @State private var checker = LiDARChecker()
    @State private var settings = ScanSettings.shared
    @State private var realCm = ""
    @State private var samples: [Sample] = []

    var body: some View {
        VStack(spacing: 0) {
            ARPreview(session: checker.session)
                .overlay { Rectangle().strokeBorder(checker.live == nil ? .orange : .green, lineWidth: 3).aspectRatio(0.75, contentMode: .fit).padding(70) }
                .overlay(alignment: .top) { Text(checker.message).font(.callout).padding(8).background(.thinMaterial, in: Capsule()).padding() }
                .frame(maxHeight: 280)
            Form {
                Section {
                    LabeledContent("LiDAR", value: checker.live.map { cm(Double($0.lidar)) } ?? "—")
                    if let name = checker.aiName {
                        LabeledContent(name, value: checker.live?.ai.map { cm(Double($0)) } ?? "—")
                    }
                    HStack {
                        TextField("Distancia real en cm", text: $realCm).keyboardType(.decimalPad)
                        Button("Anotar", action: add).buttonStyle(.borderedProminent).disabled(checker.live == nil || real == nil)
                    }
                } footer: {
                    Text("Apoya el iPhone para que no se mueva. Mide con la cinta, en perpendicular, desde la pared hasta el cristal de las cámaras traseras. Hazlo al menos a 50, 100 y 200 cm. No hace falta apuntar perfectamente de frente.")
                }
                if !samples.isEmpty {
                    Section("Medidas (diferencia con la cinta)") {
                        ForEach(samples) { s in
                            VStack(alignment: .leading) {
                                Text("Cinta \(cm(s.real))").font(.headline)
                                Text("LiDAR \(mm(s.lidar - s.real))" + (s.ai.map { " · \(checker.aiName ?? "IA") \(mm($0 - s.real))" } ?? ""))
                                    .font(.caption.monospacedDigit()).foregroundStyle(.secondary)
                            }
                        }
                        .onDelete { samples.remove(atOffsets: $0) }
                    }
                    resultSection
                }
                Section("Corrección activa") {
                    LabeledContent("LiDAR", value: mm(settings.lidarOffset))
                    LabeledContent("Profundidad IA", value: settings.aiFollowsLidar ? "sigue al LiDAR" : mm(settings.aiOffset))
                    if settings.lidarOffset != 0 || settings.aiOffset != 0 || settings.aiFollowsLidar {
                        Button("Quitar la corrección", role: .destructive) { settings.lidarOffset = 0; settings.aiOffset = 0; settings.aiFollowsLidar = false }
                    }
                }
            }
        }
        .navigationTitle("Comprobar el LiDAR")
        .navigationBarTitleDisplayMode(.inline)
        .onAppear { checker.start(); UIApplication.shared.isIdleTimerDisabled = true }
        .onDisappear { checker.session.pause(); UIApplication.shared.isIdleTimerDisabled = false }
    }

    @ViewBuilder private var resultSection: some View {
        let l = summary(samples.map { $0.lidar - $0.real })
        let a = summary(samples.compactMap { s in s.ai.map { $0 - s.real } })
        Section {
            Text("LiDAR: \(verdict(l))")
            if a.count > 0, !l.steady { Text("\(checker.aiName ?? "IA"): \(verdict(a))") }
            if l.steady {
                if a.count > 0 { Text("\(checker.aiName ?? "IA"): se ajustará al LiDAR en cada foto") }
                Button("Usar en los próximos escaneos") {
                    settings.lidarOffset = l.usable ? -l.median : 0
                    settings.aiOffset = 0
                    settings.aiFollowsLidar = true
                }
            } else if a.usable {
                Button("Corregir solo la profundidad IA") { settings.aiOffset = -a.median; settings.aiFollowsLidar = false }
            }
        } header: { Text("Resultado") } footer: {
            Text("Diferencias de menos de 5 mm no se corrigen: son del orden del error de medir con la cinta y de no saber dónde está exactamente el centro de la cámara. Los escaneos ya hechos no cambian.")
        }
    }

    private struct Summary { let count: Int, median: Double, spread: Double
        /// El aparato es de fiar, mida bien o con un error fijo conocido.
        var steady: Bool { count >= 3 && spread <= 0.01 && abs(median) <= 0.06 }
        /// Tres medidas que coinciden entre sí a varias distancias: es un desplazamiento fijo y se puede quitar.
        var usable: Bool { steady && abs(median) >= 0.005 }
    }

    private func summary(_ d: [Double]) -> Summary {
        let s = d.sorted()
        return Summary(count: s.count, median: s.isEmpty ? 0 : s[s.count / 2], spread: (s.last ?? 0) - (s.first ?? 0))
    }

    private func verdict(_ s: Summary) -> String {
        if s.count < 3 { return "faltan medidas (mínimo 3, a distancias distintas)" }
        if s.spread > 0.01 { return "las diferencias varían \(mm(s.spread, sign: false)) entre medidas: no es un error fijo, repítelas" }
        if abs(s.median) < 0.005 { return "mide bien (\(mm(s.median)))" }
        return "lee \(mm(abs(s.median), sign: false)) \(s.median < 0 ? "corto" : "largo")"
    }

    private var real: Double? { Double(realCm.replacingOccurrences(of: ",", with: ".")).flatMap { (20...500).contains($0) ? $0 / 100 : nil } }

    private func add() {
        guard let r = checker.live, let real else { return }
        samples.append(Sample(real: real, lidar: Double(r.lidar), ai: r.ai.map(Double.init)))
        realCm = ""
    }

    private func cm(_ m: Double) -> String { String(format: "%.1f cm", m * 100) }
    private func mm(_ m: Double, sign: Bool = true) -> String { String(format: sign ? "%+.0f mm" : "%.0f mm", m * 1000) }
}
