import EscanerCore
import Foundation

/// Entrena un Gaussian Splat con Brush (en Rust, GPU vía Metal) en un hilo en segundo plano.
@MainActor @Observable
final class SplatTrainer {
    enum Preset: UInt32, CaseIterable, Identifiable {
        case preview = 0, standard = 1, high = 2, maximum = 3
        var id: UInt32 { rawValue }
        var label: String {
            switch self {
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
    func start(scanFolder: URL, preset: Preset, pruneWithLiDAR: Bool = true) {
        guard state != .running else { return }
        state = .running
        progress = EscSplatProgress()
        pruneStats = nil
        let dataset = scanFolder.appending(path: "dataset")
        let exports = scanFolder.appending(path: "splat_entrenamiento")
        let lidar = scanFolder.appending(path: "puntos.ply")

        Thread.detachNewThread { [weak self] in
            let box = Unmanaged.passRetained(ProgressBox { p in
                Task { @MainActor in self?.progress = p }
            })
            defer { box.release() }
            var out = [CChar](repeating: 0, count: 4096)
            let code: Int32 = dataset.path.withCString { ds in
                exports.path.withCString { ex in
                    var opts = EscSplatTrainOptions(
                        preset: preset.rawValue, total_steps: 0, max_resolution: 0, max_splats: 0,
                        sh_degree: UInt32.max, export_every: 0, export_dir: ex)
                    return esc_splat_train(ds, &opts, { p, user in
                        guard let user else { return }
                        Unmanaged<ProgressBox>.fromOpaque(user).takeUnretainedValue().send(p)
                    }, box.toOpaque(), &out, out.count)
                }
            }
            let message = String(cString: out)
            var final: State
            var stats: EscPruneStats?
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
                final = .finished(result)
            case 1: final = .cancelled
            default: final = .failed(message)
            }
            Task { @MainActor in
                self?.pruneStats = stats
                self?.state = final
            }
        }
    }

    func cancel() { esc_splat_cancel() }
}

/// Puente del callback C (sin capturas) a un closure Swift.
private final class ProgressBox {
    let send: (EscSplatProgress) -> Void
    init(_ send: @escaping (EscSplatProgress) -> Void) { self.send = send }
}
