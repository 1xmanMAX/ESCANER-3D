import EscanerCore
import Foundation

/// «Afinar la forma con las fotos»: mueve la superficie hasta donde coinciden varias fotos. Opcional: en objetos con dibujo gana (simulado: de un
/// 9 a un 70 % menos de error con fotos nítidas) y en lo liso deja lo que midió el LiDAR. docs/coordinacion/precision.md
@MainActor @Observable final class ShapeRefiner {
    private(set) var progress: Double?
    private(set) var note = ""
    private var job: Job?

    /// Avance y cancelación, desde los hilos de Rust.
    private final class Job: @unchecked Sendable {
        var cancelled = false
        /// Qué parte del total ocupa el paso en curso.
        var range = 0.0...0.5
        let report: @Sendable (Double) -> Void
        init(_ report: @escaping @Sendable (Double) -> Void) { self.report = report }
    }

    func cancel() { job?.cancelled = true }

    /// nil si no se ha podido, se ha cancelado o las fotos no ayudan. No cambia nada en disco.
    func refine(_ mesh: ScanMesh, folder: URL) async -> ScanMesh? {
        guard progress == nil else { return nil }
        progress = 0
        note = ""
        let job = Job { v in Task { @MainActor [weak self] in if self?.progress != nil { self?.progress = v } } }
        self.job = job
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
            _ = dataset.withCString { d in ply.path.withCString { esc_fotos_alinear(d, $0, step, user, nil, nil, 0) } }
            if job.cancelled { return (nil, "") }
            job.range = 0.5...1
            var out: OpaquePointer?
            var info = EscAcabadoInforme(), error = [CChar](repeating: 0, count: 512)
            let code = dataset.withCString { esc_acabado($0, mesh.handle, step, user, &out, &info, &error, error.count) }
            if code == 1 { return (nil, "") }
            guard code == 0, let out else { return (nil, "No se ha podido: \(String(cString: error))") }
            let refined = ScanMesh(handle: out)
            if info.medidos < 0.02 { return (nil, "Las fotos no tienen dibujo suficiente para afinar: se queda como estaba.") }
            return (refined, String(format: "Afinado con %d fotos: %.0f %% de la superficie medida, movida %.1f mm de media.", Int(info.fotos), info.medidos * 100, info.movido_mm))
        }
    }
}
