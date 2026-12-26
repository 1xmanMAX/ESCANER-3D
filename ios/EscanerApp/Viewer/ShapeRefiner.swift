import EscanerCore
import Foundation

/// «Afinar la forma con las fotos»: mueve la superficie hasta donde coinciden varias fotos. Opcional: en objetos con dibujo gana (simulado: de un
/// 9 a un 70 % menos de error con fotos nítidas) y en lo liso deja lo que midió el LiDAR. docs/coordinacion/precision.md
@MainActor @Observable final class ShapeRefiner {
    private(set) var progress: Double?
    private(set) var note = ""
    private(set) var stage = ""
    private var job: Job?

    /// Avance y cancelación, desde los hilos de Rust.
    private final class Job: @unchecked Sendable {
        var cancelled = false
        /// Qué parte del total ocupa el paso en curso.
        var range = 0.0...0.5
        let report: @Sendable (Double) -> Void
        /// Solo al medir con IA.
        var network: DepthEnhancer?
        init(_ report: @escaping @Sendable (Double) -> Void) { self.report = report }
    }

    func cancel() { job?.cancelled = true }

    /// nil si no se ha podido, se ha cancelado o las fotos no ayudan. No cambia nada en disco. `ai`: antes, volver a medir cada foto con
    /// la red y fundir solo lo que coincide entre varias (core/src/relieve.rs).
    func refine(_ mesh: ScanMesh, folder: URL, ai: Bool = false) async -> ScanMesh? {
        guard progress == nil else { return nil }
        progress = 0
        stage = ai ? "Preparando la IA (la primera vez tarda)…" : "Afinando la forma con las fotos…"
        note = ""
        let job = Job { v in Task { @MainActor [weak self] in if self?.progress != nil { self?.progress = v } } }
        self.job = job
        if ai {
            job.network = await DepthEnhancer.shared(voxelSize: 0.005)?.value
            guard job.network != nil, !job.cancelled else {
                note = job.cancelled ? "" : "No se ha podido cargar la IA."
                progress = nil
                self.job = nil
                return nil
            }
            stage = "Midiendo con IA y fotos…"
        }
        let (refined, message) = await Task.detached(priority: .userInitiated) { Self.run(mesh, folder, job) }.value
        progress = nil
        self.job = nil
        note = message
        return refined
    }

    private nonisolated static func run(_ mesh: ScanMesh, _ folder: URL, _ job: Job) -> (ScanMesh?, String) {
        let dataset = folder.appending(path: "dataset").path
        let ply = FileManager.default.temporaryDirectory.appending(path: "afinar-\(UUID().uuidString).ply")
        // Las poses ajustadas son solo para esto: la textura y los splats parten siempre de las del escaneo.
        defer {
            try? FileManager.default.removeItem(at: ply)
            SplatTrainer.restorePoses(folder)
        }
        guard (try? mesh.export(to: ply, format: .meshPLY)) != nil else { return (nil, "No queda sitio para trabajar.") }
        let step: EscTexturaProgreso = { v, user in
            let j = Unmanaged<Job>.fromOpaque(user!).takeUnretainedValue()
            j.report(j.range.lowerBound + Double(v) * (j.range.upperBound - j.range.lowerBound))
            return j.cancelled ? 0 : 1
        }
        return withExtendedLifetime((mesh, job)) {
            let user = Unmanaged.passUnretained(job).toOpaque()
            // Si no se pueden alinear, siguen valiendo las del escaneo.
            job.range = job.network == nil ? 0...0.5 : 0...0.15
            _ = dataset.withCString { d in ply.path.withCString { esc_fotos_alinear(d, $0, step, user, nil, nil, 0) } }
            if job.cancelled { return (nil, "") }
            var mesh = mesh, summary = ""
            if job.network != nil {
                job.range = 0.15...0.8
                var out: OpaquePointer?, info = EscRelieveInforme()
                let red: EscRelieveRed = { photo, input, output, user in
                    let j = Unmanaged<Job>.fromOpaque(user!).takeUnretainedValue()
                    guard !j.cancelled, let network = j.network, let photo, let input, let output else { return 0 }
                    return network.complete(photo: URL(fileURLWithPath: String(cString: photo)), prompt: input, into: output) ? 1 : 0
                }
                let code = dataset.withCString { esc_relieve($0, mesh.handle, 0, red, step, user, &out, &info) }
                if code == 1 { return (nil, "") }
                guard code == 0, let out else { return (nil, "No se ha podido volver a medir: hacen falta al menos 4 fotos alrededor.") }
                mesh = ScanMesh(handle: out)
                guard info.con_red > 0 else { return (nil, "La IA no ha podido medir las fotos. Se queda como estaba.") }
                summary = "Medido con IA en \(info.con_red) fotos. "
                job.range = 0.8...1
            } else {
                job.range = 0.5...1
            }
            var out: OpaquePointer?
            var info = EscAcabadoInforme(), error = [CChar](repeating: 0, count: 512)
            let code = dataset.withCString { esc_acabado($0, mesh.handle, step, user, &out, &info, &error, error.count) }
            if code == 1 { return (nil, "") }
            // Lo medido con IA ya vale aunque las fotos no afinen más.
            guard code == 0, let out else { return summary.isEmpty ? (nil, "No se ha podido: \(String(cString: error))") : (mesh, summary) }
            let refined = ScanMesh(handle: out)
            if info.medidos < 0.02 { return summary.isEmpty ? (nil, "Las fotos no tienen dibujo suficiente para afinar: se queda como estaba.") : (mesh, summary) }
            return (refined, summary + String(format: "Afinado con %d fotos: %.0f %% de la superficie medida, movida %.1f mm de media.", Int(info.fotos), info.medidos * 100, info.movido_mm))
        }
    }
}
