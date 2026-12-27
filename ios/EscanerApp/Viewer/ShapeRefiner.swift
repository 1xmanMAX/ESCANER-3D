import EscanerCore
import Foundation
import os
import simd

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
        var dense = false
        var multiview: MultiviewNetwork?
        init(_ report: @escaping @Sendable (Double) -> Void) { self.report = report }
    }

    func cancel() { job?.cancelled = true }

    enum Engine {
        /// Depth Anything 3 mira las fotos de 8 en 8 (core/src/multivista.rs), y después se afina con ellas.
        case multiview
        /// Mueve la superficie que hay hasta donde coinciden las fotos.
        case photos
        /// Vuelve a medir cada foto con la red y funde lo que coincide entre varias (core/src/relieve.rs).
        case network
        /// Vuelve a medir todo comparando las fotos entre sí, a mucha más resolución, en la GPU (core/src/densa).
        case dense
    }

    /// nil si no se ha podido, se ha cancelado o las fotos no ayudan. No cambia nada en disco.
    func refine(_ mesh: ScanMesh, folder: URL, engine: Engine = .photos) async -> ScanMesh? {
        guard progress == nil else { return nil }
        progress = 0
        stage = switch engine {
        case .photos: "Afinando la forma con las fotos…"
        case .network, .multiview: "Preparando la IA (la primera vez tarda)…"
        case .dense: "Comparando todas las fotos entre sí… No salgas de la app."
        }
        note = ""
        let job = Job { v in Task { @MainActor [weak self] in if self?.progress != nil { self?.progress = v } } }
        self.job = job
        job.dense = engine == .dense
        if engine == .multiview {
            job.multiview = await Task.detached(priority: .userInitiated) { MultiviewNetwork.load() }.value
            guard job.multiview != nil, !job.cancelled else {
                note = job.cancelled ? "" : "No se ha podido cargar la IA: falta memoria. Cierra otras apps y vuelve a intentarlo."
                progress = nil
                self.job = nil
                return nil
            }
            stage = "Midiendo con todas las fotos a la vez… No salgas de la app."
        }
        if engine == .network {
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

    /// Corrige por dónde se movió el iPhone y vuelve a fundir lo que midió el LiDAR. nil si no mejora; `note` vacía si se ha cancelado.
    func refit(_ mesh: ScanMesh, folder: URL) async -> ScanMesh? {
        guard progress == nil else { return nil }
        (progress, note, stage) = (0, "", "Corrigiendo la posición de lo escaneado…")
        let job = Job { v in Task { @MainActor [weak self] in if self?.progress != nil { self?.progress = v } } }
        self.job = job
        let (made, message) = await Task.detached(priority: .userInitiated) { ScanRefit.run(mesh, folder, { job.report($0); return !job.cancelled }) }.value
        (progress, note, self.job) = (nil, message, nil)
        return made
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
            // La fotogrametría corrige ella misma la posición de las fotos. Encajarlas antes sobre el LiDAR le pasaba sus errores:
            // en un puente de LEGO real, del 95 al 79 % de la superficie a menos de 2 mm.
            if job.dense { return dense(mesh, folder, dataset, job, step, user) }
            // Si no se pueden alinear, siguen valiendo las del escaneo.
            job.range = job.network == nil && job.multiview == nil ? 0...0.5 : 0...0.1
            _ = dataset.withCString { d in ply.path.withCString { esc_fotos_alinear(d, $0, step, user, nil, nil, 0) } }
            if job.cancelled { return (nil, "") }
            var mesh = mesh, summary = ""
            if let network = job.multiview {
                job.range = 0.1...0.85
                let start = Date()
                let (made, message) = network.reconstruct(dataset: dataset, guide: mesh) { step(Float($0), user) != 0 }
                job.multiview = nil // libera la red antes de afinar
                guard let made else { return (nil, message) }
                (mesh, summary) = (made, message + " en \(Int(Date().timeIntervalSince(start))) s. ")
                job.range = 0.85...1
            } else if job.network != nil {
                job.range = 0.1...0.8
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

    private nonisolated static func dense(_ mesh: ScanMesh, _ folder: URL, _ dataset: String, _ job: Job, _ step: @escaping EscTexturaProgreso, _ user: UnsafeMutableRawPointer) -> (ScanMesh?, String) {
        job.range = 0...1
        // Un objeto se rodea de cerca: lo que quede a más de 80 cm del centro no interesa y multiplica el tiempo.
        var box: [Float]?, voxel: Float = 0
        if ScanFolder(url: folder).isObject {
            let (lo, hi) = mesh.bounds(), c = (lo + hi) / 2
            let a = simd_max(lo - 0.02, c - 0.8), b = simd_min(hi + 0.02, c + 0.8)
            box = [a.x, a.y, a.z, b.x, b.y, b.z]
        } else {
            // Sin caja, a los 2 mm de fábrica una habitación no cabría en memoria: de 2 mm en una mesa a 1 cm en una casa.
            let (lo, hi) = mesh.bounds()
            voxel = min(0.01, max(0.002, simd_length(hi - lo) / 800))
        }
        // 60 fotos a 3 MP son 1,5 GB; con menos memoria, a algo más de 1 MP.
        let side: UInt32 = os_proc_available_memory() > 3_500_000_000 ? 2016 : 1280
        var out: OpaquePointer?, error = [CChar](repeating: 0, count: 512)
        let start = Date()
        let code = dataset.withCString { esc_densa($0, mesh.handle, box, side, voxel, step, user, &out, &error, error.count) }
        if code == 1 { return (nil, "") }
        guard code == 0, let out else { return (nil, "No se ha podido: \(String(cString: error))") }
        // Nunca cambiar un escaneo por algo peor: en una habitación real salieron paredes dobles.
        let made = ScanMesh(handle: out)
        var seen = [Float](repeating: 0, count: 4)
        let good = esc_mesh_vale(mesh.handle, made.handle, &seen) == 1
        let measured = String(format: "(capas dobles %.0f → %.0f %%, rugosidad %.1f → %.1f mm)", seen[0] * 100, seen[2] * 100, seen[1] * 1000, seen[3] * 1000)
        guard good else { return (nil, "Las fotos no casan bien con lo que midió el LiDAR: se queda la forma del LiDAR \(measured).") }
        return (made, "Medido comparando las fotos a \(side) píxeles, en \(Int(Date().timeIntervalSince(start))) s \(measured).")
    }
}
