import EscanerCore
import Foundation
import UIKit

/// Entrena un Gaussian Splat con Brush (en Rust, GPU vía Metal) en un hilo en segundo plano.
@MainActor @Observable
final class SplatTrainer {
    enum Preset: UInt32, CaseIterable, Identifiable {
        case preview = 0, standard = 1, high = 2, maximum = 3, quick = 100
        var id: UInt32 { rawValue }
        static var allCases: [Preset] { [.preview, .standard, .high, .maximum] }
        var label: String {
            switch self {
            case .quick: "Rápido"
            case .preview: "Vista previa (3k pasos, ~minutos)"
            case .standard: "Estándar (7k pasos)"
            case .high: "Alta (15k pasos)"
            case .maximum: "Máxima (30k pasos, como 3DGS original)"
            }
        }
    }

    enum State: Equatable {
        case idle, running, finished(URL), failed(String), cancelled
    }

    private(set) var state: State = .idle
    private(set) var progress = EscSplatProgress()
    private(set) var pruneStats: EscPruneStats?
    /// Desactivada: en entrenamientos largos los splats quedan translúcidos y la malla sale mal
    /// (docs/ARQUITECTURA.md, «Brush geométrico»).
    nonisolated static let fineMeshEnabled = false
    /// Malla sacada de los splats.
    private(set) var fineMesh: ScanMesh?

    /// Una sola cola: dos entrenamientos a la vez agotarían la memoria.
    private nonisolated static let queue = DispatchQueue(label: "escaner.entrenamiento", qos: .userInitiated)
    private var job: Job?

    /// `esc_splat_cancel` es global y se borra al empezar cada entrenamiento: cada uno lleva además su propia marca.
    private final class Job: @unchecked Sendable {
        private let lock = NSLock()
        private var stopped = false
        var cancelled: Bool { lock.lock(); defer { lock.unlock() }; return stopped }
        func cancel() { lock.lock(); stopped = true; lock.unlock() }
    }

    /// iOS no deja usar la GPU en segundo plano: pausar, y no perder lo entrenado.
    private nonisolated static let watchBackground: Void = {
        for (name, paused) in [(UIApplication.willResignActiveNotification, UInt8(1)), (UIApplication.didBecomeActiveNotification, 0)] {
            NotificationCenter.default.addObserver(forName: name, object: nil, queue: nil) { _ in esc_splat_pause(paused) }
        }
    }()

    var fraction: Double { progress.total == 0 ? 0 : Double(progress.iter) / Double(progress.total) }

    var stageText: String {
        switch progress.stage {
        case 0: "Inicializando GPU y cargando fotos…"
        case 1: "Dataset cargado"
        case 2: "Entrenando"
        case 3: "Densificando gaussianas"
        case 4: "Evaluando"
        default: "Terminado"
        }
    }

    /// `scanFolder` contiene `dataset/` (fotos + poses + init.ply) y `puntos.ply` (nube LiDAR).
    func start(scanFolder: URL, preset: Preset, pruneWithLiDAR: Bool = true, useLiDARGuide: Bool = true) {
        guard state != .running else { return }
        _ = Self.watchBackground
        let job = Job()
        self.job = job
        state = .running
        progress = EscSplatProgress()
        pruneStats = nil
        fineMesh = nil
        let dataset = scanFolder.appending(path: "dataset")
        let exports = scanFolder.appending(path: "splat_entrenamiento")
        let lidar = scanFolder.appending(path: "puntos.ply")
        let tsdf = scanFolder.appending(path: "tsdf.bin")
        let hasTSDF = useLiDARGuide && FileManager.default.fileExists(atPath: tsdf.path)
        let voxel = max(0.002, ScanSettings.shared.quality.voxelSize / 2)

        Self.queue.async { [weak self] in
            guard !job.cancelled else { return Self.deliver(self, job, .cancelled) }
            let box = Unmanaged.passRetained(ProgressBox { p in
                if job.cancelled { esc_splat_cancel() }
                Task { @MainActor in if let self, self.job === job { self.progress = p } }
            })
            defer { box.release() }
            var out = [CChar](repeating: 0, count: 4096)
            let code: Int32 = dataset.path.withCString { ds in
                exports.path.withCString { ex in tsdf.path.withCString { ts in
                    var opts = EscSplatTrainOptions(
                        preset: preset == .quick ? 0 : preset.rawValue, total_steps: preset == .quick ? 1500 : 0, max_resolution: 0, max_splats: 0,
                        sh_degree: UInt32.max, export_every: preset == .quick ? 250 : 0, export_dir: ex,
                        surface_tsdf: hasTSDF ? ts : nil)
                    return esc_splat_train(ds, &opts, { p, user in
                        guard let user else { return }
                        Unmanaged<ProgressBox>.fromOpaque(user).takeUnretainedValue().send(p)
                    }, box.toOpaque(), &out, out.count)
                } }
            }
            let message = String(cString: out)
            var final: State
            var stats: EscPruneStats?
            var fine: ScanMesh?
            switch code {
            case 0:
                var result = URL(fileURLWithPath: message)
                if pruneWithLiDAR, FileManager.default.fileExists(atPath: lidar.path) {
                    let pruned = scanFolder.appending(path: "splat.ply")
                    var st = EscPruneStats()
                    let opts = EscPruneOptions(max_distance: 0.03, min_opacity: 0.02, bounds_margin: 0.15,
                                               crop_outside: 0, max_scale: 0.5)
                    let r = result.path.withCString { i in lidar.path.withCString { s in pruned.path.withCString { o in
                        esc_splat_prune(i, s, o, opts, &st)
                    } } }
                    if r == 0 { result = pruned; stats = st }
                }
                if Self.fineMeshEnabled, let h = dataset.path.withCString({ d in result.path.withCString { p in esc_splat_mesh(d, p, voxel, 4) } }) {
                    let m = ScanMesh(handle: h)
                    try? m.export(to: scanFolder.appending(path: "malla_fina.ply"), format: .meshPLY)
                    fine = m
                }
                final = .finished(result)
            case 1: final = .cancelled
            default: final = .failed(message)
            }
            Self.deliver(self, job, final, stats, fine)
        }
    }

    private nonisolated static func deliver(_ trainer: SplatTrainer?, _ job: Job, _ final: State, _ stats: EscPruneStats? = nil, _ fine: ScanMesh? = nil) {
        Task { @MainActor in
            guard let trainer, trainer.job === job else { return }
            trainer.pruneStats = stats
            trainer.fineMesh = fine
            trainer.state = final
        }
    }

    /// El entrenamiento para en el siguiente paso.
    func cancel() { job?.cancel() }

    /// Último resultado parcial ya escrito del todo, para enseñarlo mientras entrena.
    nonisolated static func latestPartial(_ scanFolder: URL) -> URL? {
        let dir = scanFolder.appending(path: "splat_entrenamiento")
        let files = (try? FileManager.default.contentsOfDirectory(at: dir, includingPropertiesForKeys: [.contentModificationDateKey])) ?? []
        return files.filter { $0.pathExtension == "ply" }
            .compactMap { u in (try? u.resourceValues(forKeys: [.contentModificationDateKey]).contentModificationDate).map { (u, $0) } }
            .filter { Date().timeIntervalSince($0.1) > 1.5 }
            .max { $0.1 < $1.1 }?.0
    }
}

/// Puente del callback C (sin capturas) a un closure Swift.
private final class ProgressBox {
    let send: (EscSplatProgress) -> Void
    init(_ send: @escaping (EscSplatProgress) -> Void) { self.send = send }
}
