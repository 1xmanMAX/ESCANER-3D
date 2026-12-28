import EscanerCore
import Foundation
import Metal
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
            case .preview: "Vista previa, borrosa"
            case .standard: "Estándar"
            case .high: "Alta, más del doble de tiempo"
            case .maximum: "Máxima, más del cuádruple"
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

    /// Zonas donde el resultado menos se parece a las fotos, de peor a mejor. Llegan unos segundos después de terminar.
    private(set) var weakZones: [WeakZone] = []
    private(set) var checking = false

    struct WeakZone: Identifiable, Sendable {
        let id: Int
        let center, eye: SIMD3<Float>
        /// Diámetro aproximado (m).
        let size: Float
    }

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

    /// Avance del alineado previo de las fotos; nil si no está en ello.
    private(set) var aligning: Double?

    var stageText: String {
        if let aligning { return "Alineando las fotos… \(Int(aligning * 100)) %" }
        return stageName
    }

    private var stageName: String {
        switch progress.stage {
        case 0: "Cargando las fotos…"
        case 1: "Fotos listas"
        case 2: "Creando la escena"
        case 3: "Añadiendo detalle"
        case 4: "Comprobando"
        default: "Terminado"
        }
    }

    /// `scanFolder` contiene `dataset/` (fotos + poses + init.ply) y `puntos.ply` (nube LiDAR).
    func start(scanFolder: URL, preset: Preset, pruneWithLiDAR: Bool = true, useLiDARGuide: Bool = true) {
        guard state != .running else { return }
        // Sin Metal 3 el entrenador cierra la app entera, sin un error que se pueda recoger.
        guard MTLCreateSystemDefaultDevice()?.supportsFamily(.metal3) == true else {
            state = .failed("Este iPhone no puede entrenar escenas: hace falta Metal 3.")
            return
        }
        PhotoTexture.stopAll()
        _ = Self.watchBackground
        let job = Job()
        self.job = job
        state = .running
        progress = EscSplatProgress()
        pruneStats = nil
        fineMesh = nil
        weakZones = []
        checking = false
        let dataset = scanFolder.appending(path: "dataset")
        let exports = scanFolder.appending(path: "splat_entrenamiento")
        let lidar = scanFolder.appending(path: "puntos.ply")
        let tsdf = scanFolder.appending(path: "tsdf.bin")
        let hasTSDF = useLiDARGuide && FileManager.default.fileExists(atPath: tsdf.path)
        let voxel = max(0.002, ScanSettings.shared.quality.voxelSize / 2)

        Self.queue.async { [weak self] in
            guard !job.cancelled else { return Self.deliver(self, job, .cancelled) }
            // ARKit se desvía unos milímetros a lo largo del recorrido, y eso emborrona el splat.
            Self.align(scanFolder, job) { v in Task { @MainActor in if let self, self.job === job { self.aligning = v } } }
            defer { Self.restorePoses(scanFolder) }
            guard !job.cancelled else { return Self.deliver(self, job, .cancelled) }
            let box = Unmanaged.passRetained(ProgressBox { p in
                if job.cancelled { esc_splat_cancel() }
                Task { @MainActor in if let self, self.job === job { self.progress = p } }
            })
            defer { box.release() }
            var out = [CChar](repeating: 0, count: 4096)
            let code: Int32 = dataset.path.withCString { ds in
                exports.path.withCString { ex in tsdf.path.withCString { ts in
                    // Un sitio, a 640 de lado: en dos salas se ve y se lee lo mismo que a tamaño completo, en un 40 % menos de tiempo. En objetos sí se pierde la letra pequeña.
                    let side: UInt32 = preset == .standard && !ScanFolder(url: scanFolder).isObject ? 640 : 0
                    var opts = EscSplatTrainOptions(
                        preset: preset == .quick ? 0 : preset.rawValue, total_steps: preset == .quick ? 1500 : 0, max_resolution: side, max_splats: 0,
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
                // Siempre en el mismo sitio, también sin LiDAR: es donde la biblioteca busca la escena.
                let kept = scanFolder.appending(path: "splat.ply")
                if result != kept, preset != .quick {
                    try? FileManager.default.removeItem(at: kept)
                    if (try? FileManager.default.copyItem(at: result, to: kept)) != nil { result = kept }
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
            // Antes de devolver las poses de ARKit: hay que comparar con las mismas con las que se entrenó.
            if case .finished(let url) = final, preset != .quick, !job.cancelled { Self.check(self, job, dataset, url) }
        }
    }

    /// Qué partes no se parecen a las fotos. Usa la GPU, así que no se empieza si la app no está delante.
    private nonisolated static func check(_ trainer: SplatTrainer?, _ job: Job, _ dataset: URL, _ splat: URL) {
        guard DispatchQueue.main.sync(execute: { UIApplication.shared.applicationState == .active }) else { return }
        Task { @MainActor in if let trainer, trainer.job === job { trainer.checking = true } }
        var raw = [EscMissingZone](repeating: EscMissingZone(), count: 5)
        let n = dataset.path.withCString { d in splat.path.withCString { esc_splat_error_zones(d, $0, &raw, nil) } }
        let zones = raw.prefix(Int(max(0, n))).enumerated().map { i, z in
            WeakZone(id: i + 1, center: SIMD3(z.center.0, z.center.1, z.center.2), eye: SIMD3(z.eye.0, z.eye.1, z.eye.2), size: z.size)
        }
        Task { @MainActor in
            guard let trainer, trainer.job === job else { return }
            trainer.checking = false
            trainer.weakZones = zones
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

    /// Corrige las poses para que las fotos coincidan entre sí sobre la malla. Si falla, se entrena con las de ARKit.
    private nonisolated static func align(_ folder: URL, _ job: Job, _ report: @escaping (Double?) -> Void) {
        let mesh = folder.appending(path: "malla.ply")
        guard FileManager.default.fileExists(atPath: mesh.path) else { return }
        final class Context { let job: Job, report: (Double?) -> Void; init(_ j: Job, _ r: @escaping (Double?) -> Void) { (job, report) = (j, r) } }
        let context = Context(job, report)
        report(0)
        withExtendedLifetime(context) {
            _ = folder.appending(path: "dataset").path.withCString { d in mesh.path.withCString { m in
                esc_fotos_alinear(d, m, { v, user in
                    let c = Unmanaged<Context>.fromOpaque(user!).takeUnretainedValue()
                    c.report(Double(v))
                    return c.job.cancelled ? 0 : 1
                }, Unmanaged.passUnretained(context).toOpaque(), nil, nil, 0)
            } }
        }
        report(nil)
    }

    /// Las poses alineadas mejoran la imagen, no la medida: al acabar se dejan las de ARKit, que son las de la malla y la textura.
    nonisolated static func restorePoses(_ folder: URL) {
        let sparse = folder.appending(path: "dataset/sparse/0"), original = sparse.appending(path: "images_arkit.txt")
        guard let data = try? Data(contentsOf: original), (try? data.write(to: sparse.appending(path: "images.txt"), options: .atomic)) != nil else { return }
        try? FileManager.default.removeItem(at: original)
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
