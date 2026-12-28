import EscanerCore
import SceneKit
import SwiftUI

/// Pega las fotos del escaneo sobre la malla (Rust) y escribe `modelo_fotos.esc3d`.
@MainActor @Observable
final class PhotoTexture {
    enum State: Equatable { case idle, running(Double), ready(URL), failed(String) }
    private(set) var state = State.idle
    private(set) var note = ""
    private var job: Progress?
    private var work: Task<Void, Never>?

    nonisolated static func url(_ folder: URL) -> URL { folder.appending(path: "modelo_fotos.\(CompactModel.fileExtension)") }

    /// La que está en marcha: sigue aunque se salga de la pantalla. Una como mucho, porque llega a ocupar 0,9 GB.
    private static var live: (folder: String, texture: PhotoTexture)?
    static func running(_ folder: URL) -> PhotoTexture? { live?.folder == folder.path ? live?.texture : nil }
    /// Al abrir la cámara o entrenar: hace falta la memoria. Se vuelve a empezar al abrir ese escaneo.
    static func stopAll() { live?.texture.cancel() }

    /// Si ya están puestas sobre la malla guardada, no hay nada que repetir.
    func reuse(_ folder: URL) -> Bool {
        let date = { (name: String) in (try? FileManager.default.attributesOfItem(atPath: folder.appending(path: name).path))?[.modificationDate] as? Date }
        guard let made = date(Self.url(folder).lastPathComponent), let mesh = [date("malla.ply"), date("malla_editada.ply")].compactMap({ $0 }).max(), made >= mesh else { return false }
        state = .ready(Self.url(folder))
        return true
    }

    /// `final`: es un escaneo nuevo, y al acabar se puede quedar solo la versión final.
    func start(mesh: ScanMesh, folder: URL, final: Bool = false) {
        if case .running = state { return }
        Self.stopAll()
        Self.live = (folder.path, self)
        let progress = Progress()
        job = progress
        state = .running(0)
        progress.onChange = { [weak self] v in Task { @MainActor in if let self, case .running = self.state { self.state = .running(v) } } }
        work = Task {
            let result = await StepMeter.measure("Poner las fotos", folder) { await Task.detached(priority: .userInitiated) { Self.run(mesh, folder, progress) }.value }
            guard job === progress else { return }
            if Self.live?.texture === self { Self.live = nil }
            // Aquí y no en la pantalla: puede que ya no esté.
            switch result {
            case .success(let made):
                let info = made.texture
                note = String(format: "%d de %d fotos usadas · %.1f mm por píxel · %.0f %% sin foto", info.fotos_usadas, info.fotos, info.mm_por_texel, info.sin_foto * 100)
                state = .ready(Self.url(folder))
                ScanReport.note(folder, "Fotos sobre el modelo: \(note)" + String(format: " · recolocadas %.1f mm y %.2f°", info.correccion_mm, info.correccion_grados))
                if made.edges.miradas > 0 { ScanReport.note(folder, String(format: "Bordes con las fotos: %d de %d caras, %d lados, %.0f mm de media", made.edges.cambiadas, made.edges.miradas, made.edges.lados, made.edges.movido_mm)) }
                if final { FinalVersion.schedule(folder) }
                Task.detached(priority: .utility) { autoreleasepool { _ = Thumbnail.make(folder, mesh: mesh) } }
            case .failure(let e):
                state = e.message.isEmpty ? .idle : .failed(e.message)
                if !e.message.isEmpty { ScanReport.note(folder, "Fotos sobre el modelo: ha fallado (\(e.message))") }
            }
        }
    }

    func cancel() {
        job?.cancelled = true
        job = nil
        if Self.live?.texture === self { Self.live = nil }
        if case .running = state { state = .idle }
    }

    /// Como `cancel`, y espera a que suelte la memoria y las poses de las fotos.
    func stop() async {
        cancel()
        await work?.value
    }

    struct Failure: Error { let message: String }
    struct Made { let texture: EscTexturaInforme, edges: EscBordesInforme }

    /// Avance y cancelación, desde los hilos de Rust.
    final class Progress: @unchecked Sendable {
        var onChange: (Double) -> Void = { _ in }
        var cancelled = false
        /// Qué parte de la barra ocupa el paso en curso.
        var span = 0.0...1.0
        func advance(_ v: Double) -> Bool { report(span.lowerBound + v * (span.upperBound - span.lowerBound)) }
        private let lock = NSLock()
        private var last = 0.0
        /// Antes de otra tarea con la misma barra.
        func restart() { lock.lock(); last = 0; lock.unlock() }
        func report(_ v: Double) -> Bool {
            lock.lock()
            let send = v - last > 0.01
            if send { last = v }
            lock.unlock()
            if send { onChange(v) }
            return !cancelled
        }
    }

    /// Bloqueante.
    nonisolated static func run(_ mesh: ScanMesh, _ folder: URL, _ progress: Progress) -> Result<Made, Failure> {
        var options = EscTexturaOpciones()
        // Un atlas de 8192 aprovecha las fotos de 12 MP, pero puede ocupar 0,9 GB mientras se pinta.
        if os_proc_available_memory() > 3_000_000_000 { (options.max_lado, options.detalle) = (8192, 0.5) }
        // El LiDAR pierde de 1 a 4 cm en el canto de una pantalla o una mesa: las fotos dicen dónde acaba. Antes de aligerar.
        var mesh = mesh, edges = EscBordesInforme(), painted = 0.0
        // Las poses ajustadas al buscar los bordes sirven para pintar: no se calculan dos veces.
        var poses: OpaquePointer?
        defer { esc_poses_fotos_free(poses) }
        if ScanSettings.shared.photoEdges, !ScanFolder(url: folder).isObject, ScanFolder(url: folder).hasVolume {
            let made = withExtendedLifetime((mesh, progress)) {
                folder.appending(path: "dataset").path.withCString {
                    esc_mesh_bordes($0, mesh.handle, { v, user in Unmanaged<Progress>.fromOpaque(user!).takeUnretainedValue().report(Double(v) * 0.3) ? 1 : 0 },
                                    Unmanaged.passUnretained(progress).toOpaque(), &edges, &poses)
                }
            }
            if progress.cancelled { return .failure(Failure(message: "")) }
            if let made { mesh = ScanMesh(handle: made) } else { edges = EscBordesInforme() }
            painted = 0.3
            options.poses = poses
        }
        progress.span = painted...1
        mesh = ScanSettings.shared.lightModels ? mesh.lightened(textured: true, object: ScanFolder(url: folder).isObject, elementsFixed: ScanFolder(url: folder).elementsFixed) ?? mesh : mesh
        var info = EscTexturaInforme(), error = [CChar](repeating: 0, count: 512)
        // Con otro nombre hasta que está entero: si la app se cierra a medias, no queda uno a medio escribir que parezca bueno.
        let fm = FileManager.default, draft = folder.appending(path: "poniendo_fotos-\(UUID().uuidString.prefix(8)).\(CompactModel.fileExtension)")
        defer { try? fm.removeItem(at: draft) }
        let code = withExtendedLifetime((mesh, progress)) {
            folder.appending(path: "dataset").path.withCString { d in draft.path.withCString { g in
                esc_textura_exportar(d, mesh.positions.baseAddress, mesh.colors.baseAddress, UInt64(mesh.vertexCount),
                                     mesh.indices.baseAddress, UInt64(mesh.triangleCount), options, g, nil,
                                     { v, user in Unmanaged<Progress>.fromOpaque(user!).takeUnretainedValue().advance(Double(v)) ? 1 : 0 },
                                     Unmanaged.passUnretained(progress).toOpaque(), &info, &error, error.count)
            } }
        }
        if code == 0 {
            let to = url(folder)
            try? fm.removeItem(at: to)
            guard (try? fm.moveItem(at: draft, to: to)) != nil else { return .failure(Failure(message: "no queda sitio para guardar el modelo")) }
        }
        // Los de versiones anteriores, seis veces más grandes.
        if code == 0 { for ext in ["usdz", "glb"] { try? FileManager.default.removeItem(at: folder.appending(path: "modelo_fotos.\(ext)")) } }
        return code == 0 ? .success(Made(texture: info, edges: edges)) : .failure(Failure(message: code == 1 ? "" : String(cString: error)))
    }
}

/// Modelo con fotos, sin sombreado añadido: se ve como en las fotos.
struct TexturedViewer: UIViewRepresentable {
    let url: URL
    func makeUIView(context: Context) -> SCNView {
        let view = SCNView()
        view.allowsCameraControl = true
        view.backgroundColor = .systemBackground
        view.antialiasingMode = .multisampling4X
        let url = url
        Task {
            // El atlas puede ser de 8192×8192: abrirlo fuera del hilo principal.
            let scene = await Task.detached(priority: .userInitiated) { () -> SCNScene? in
                let scene = CompactModel.open(url)
                scene?.rootNode.enumerateHierarchy { n, _ in
                    n.geometry?.materials.forEach { m in
                        m.lightingModel = .constant
                        m.isDoubleSided = true
                        m.diffuse.mipFilter = .linear
                        m.diffuse.maxAnisotropy = 8
                    }
                }
                return scene
            }.value
            view.scene = scene
        }
        return view
    }
    func updateUIView(_ uiView: SCNView, context: Context) {}
}
