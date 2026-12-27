import SceneKit
import SwiftUI

/// Foto 3D a pantalla completa: la figura en 3D y el fondo detrás. Se gira hasta donde se escaneó, y no más.
struct Photo3DScreen: View {
    let folder: URL
    @State private var motion = true
    @State private var movie: URL?
    @State private var filming = false
    @State private var failed = false
    @State private var maker = PanoramaMaker()
    @State private var remaking = false
    @State private var problem: String?
    @State private var clearing = false
    @State private var broken = false
    /// Cambia al rehacerla o al liberar espacio.
    @State private var version = 0
    @State private var extra: (size: String, any: Bool) = ("", false)

    @State private var chrome = true
    /// Llenar la pantalla o ver la foto entera.
    @State private var whole = false
    private var old: Bool { !LayeredPhotoStage.exists(folder) }

    var body: some View {
        FullScreenViewer(title: ScanFolder(url: folder).name ?? "Foto 3D", dark: true, chrome: $chrome) {
            GeometryReader { g in
                Photo3DSceneView(folder: folder, motion: motion, broken: $broken).id(version)
                    .frame(width: g.size.width, height: whole ? min(g.size.height, g.size.width * 4 / 3) : g.size.height)
                    .frame(width: g.size.width, height: g.size.height)
            }
                .overlay { if broken { Text("No se pudo abrir la foto 3D").font(.headline).foregroundStyle(.white) } }
                .accessibilityLabel("Foto 3D. Arrastra para verla desde otros ángulos.")
        } left: {
            Button { motion.toggle() } label: { SideLabel("Mover", "gyroscope", selected: motion) }.accessibilityHint("Se gira moviendo el iPhone")
            Button { whole.toggle() } label: { SideLabel(whole ? "Llenar" : "Entera", whole ? "arrow.up.left.and.arrow.down.right" : "arrow.down.right.and.arrow.up.left") }
        } right: {
            if !remaking {
                if !old {
                    let name = ScanFolder(url: folder).name ?? "Foto 3D"
                    ShareLink(item: SharedWeb(source: .file(LayeredPhotoStage.file(folder)), title: name), preview: SharePreview(name)) { SideLabel("Compartir", "square.and.arrow.up") }
                        .accessibilityHint("Como página web: se abre en cualquier sitio")
                }
                if let movie {
                    ShareLink(item: movie) { SideLabel("Enviar vídeo", "video.badge.checkmark") }
                } else {
                    Button(action: film) { SideLabel(filming ? "Un momento" : "Vídeo", "video") }.disabled(filming)
                }
                if old, ScanFolder(url: folder).hasDataset {
                    Button { remake() } label: { SideLabel("Rehacer", "arrow.clockwise") }.accessibilityHint("Con el método nuevo, mucho mejor")
                } else if !old, extra.any {
                    Button { clearing = true } label: { SideLabel("Liberar", "internaldrive") }.accessibilityHint("Libera \(extra.size)")
                }
                ShareLink(item: folder) { SideLabel("Archivos", "folder") }
            }
        } bottom: {
            if remaking {
                WorkBar(title: "Rehaciendo la foto 3D…", detail: maker.stage, value: maker.progress) { maker.cancel() }
            } else if let text = problem ?? (failed ? "No se ha podido hacer el vídeo." : nil) {
                Text(text).font(.footnote).foregroundStyle(.red).padding(10).background(.regularMaterial, in: RoundedRectangle(cornerRadius: 14))
            } else if old, chrome, ScanFolder(url: folder).hasDataset {
                Text("Hecha con el método antiguo. Pulsa «Rehacer»: sale mucho mejor.").font(.footnote).multilineTextAlignment(.center).padding(10).background(.regularMaterial, in: RoundedRectangle(cornerRadius: 14))
            }
        }
        .buttonStyle(.plain)
        .confirmationDialog("¿Quedarse solo con la foto 3D?", isPresented: $clearing, titleVisibility: .visible) {
            Button("Borrar las fotos de origen y liberar \(extra.size)", role: .destructive) { clear() }
        } message: { Text("La foto 3D se sigue viendo igual, pero ya no se podrá rehacer con métodos mejores.") }
        .task(id: version) { extra = await Task.detached { [folder] in Self.leftovers(folder) }.value }
        .onDisappear { maker.cancel() }
    }

    private func film() {
        filming = true
        Task {
            movie = await Task.detached(priority: .userInitiated) { [folder] in await Photo3DMovie.make(folder) }.value
            (filming, failed) = (false, movie == nil)
        }
    }

    private func remake() {
        (remaking, problem) = (true, nil)
        Task {
            let mesh = await Task.detached { [folder] in ScanFolder(url: folder).loadMesh() }.value
            if let mesh {
                if await maker.make(.photo, mesh: mesh, folder: folder) { (movie, version) = (nil, version + 1) } else { problem = maker.failure }
            } else { problem = "Falta el escaneo de origen." }
            remaking = false
        }
    }

    /// Lo que sirvió para hacerla: no hace falta para verla.
    private nonisolated static let sources = ["dataset", "tsdf.bin", "malla.ply", "puntos.ply"]
    private nonisolated static func leftovers(_ folder: URL) -> (String, Bool) {
        let found = sources.map { folder.appending(path: $0) }.filter { FileManager.default.fileExists(atPath: $0.path) }
        let bytes = found.reduce(0) { $0 + ScanStorage.size($1) }
        return (ByteCountFormatter.string(fromByteCount: Int64(bytes), countStyle: .file), bytes > 5_000_000)
    }
    private func clear() {
        for f in Self.sources { try? FileManager.default.removeItem(at: folder.appending(path: f)) }
        extra = ("", false)
    }
}

/// Escena de una foto 3D de la 0.13 y la cámara que la mira.
final class Photo3DScene: PhotoStage {
    let scene = SCNScene()
    let camera = SCNNode()
    private let photo: Photo3D
    private let base: (lon: Float, lat: Float, distance: Float)

    /// nil si falta algo. Lee el disco: fuera del hilo principal.
    init?(_ photo: Photo3D, _ folder: URL) {
        self.photo = photo
        let d = photo.eye - photo.subject, r = simd_length(d)
        guard r > 0.05, photo.giro.count == 4, photo.lon.count == 2, photo.lat.count == 2, photo.lon[0] < photo.lon[1], photo.lat[0] < photo.lat[1] else { return nil }
        base = (atan2(d.x, -d.z), asin(d.y / r), r)
        let files = Photo3D.folder(folder)
        guard let wall = Relief.node(image: files.appending(path: "mural.jpg"), depth: files.appending(path: "mural.prof"), lon: photo.lon[0]...photo.lon[1], lat: photo.lat[0]...photo.lat[1]),
              let figure = ScanFolder(url: folder).photoModel.flatMap(CompactModel.open) else { return nil }
        wall.simdPosition = photo.eye
        // El mural va siempre por detrás, pase lo que pase con las distancias.
        wall.renderingOrder = -10
        wall.geometry?.firstMaterial?.writesToDepthBuffer = false
        wall.geometry?.firstMaterial?.readsFromDepthBuffer = false
        scene.rootNode.addChildNode(wall)
        let holder = SCNNode()
        for n in figure.rootNode.childNodes { holder.addChildNode(n) }
        holder.enumerateHierarchy { n, _ in
            n.geometry?.materials.forEach { m in
                m.lightingModel = .constant
                m.isDoubleSided = true
                m.diffuse.mipFilter = .linear
                m.diffuse.maxAnisotropy = 8
            }
        }
        scene.rootNode.addChildNode(holder)
        scene.background.contents = UIColor.black
        camera.camera = SCNCamera()
        camera.camera?.projectionDirection = .vertical
        camera.camera?.fieldOfView = CGFloat(photo.campo * 180 / .pi)
        camera.camera?.zNear = 0.02
        camera.camera?.zFar = 100
        scene.rootNode.addChildNode(camera)
        look(0, 0, 1)
    }

    /// `x`, `y`: de −1 a 1, de un extremo a otro de lo escaneado. `zoom`: 1 = donde se hizo la foto.
    func look(_ x: Float, _ y: Float, _ zoom: Float) {
        let (cx, cy) = (max(-1, min(1, x)), max(-1, min(1, y)))
        // Un poco menos de lo capturado: en el mismo borde ya asoma lo que falta.
        let lon = base.lon + 0.9 * (cx < 0 ? cx * photo.giro[0] : cx * photo.giro[1])
        let lat = base.lat + 0.9 * (cy < 0 ? cy * photo.giro[2] : cy * photo.giro[3])
        camera.simdPosition = photo.subject + Relief.direction(lon, lat) * base.distance * zoom
        camera.simdLook(at: photo.subject, up: SIMD3(0, 1, 0), localFront: SIMD3(0, 0, -1))
    }
}

private struct Photo3DSceneView: UIViewRepresentable {
    let folder: URL
    let motion: Bool
    @Binding var broken: Bool

    func makeCoordinator() -> Coordinator { Coordinator() }

    func makeUIView(context: Context) -> SCNView {
        let view = SCNView()
        view.usesReverseZ = true // las capas van de centímetros a metros
        view.backgroundColor = .black
        view.antialiasingMode = .multisampling4X
        view.isPlaying = true
        context.coordinator.attach(view, folder) { broken = $0 }
        return view
    }

    func updateUIView(_ view: SCNView, context: Context) { context.coordinator.motion = motion }

    static func dismantleUIView(_ view: SCNView, coordinator: Coordinator) { coordinator.stop() }

    @MainActor final class Coordinator: NSObject {
        private var stage: PhotoStage?
        private weak var view: SCNView?
        private let look = MotionLook()
        private var link: CADisplayLink?
        private var start: simd_quatf?
        /// Adónde se mira (−1 a 1): lo que pone el dedo, lo que pone el iPhone y la suma suavizada.
        private var finger = SIMD2<Float>.zero, tilt = SIMD2<Float>.zero, shown = SIMD2<Float>.zero
        private var touching = false
        private var zoom: Float = 1
        var motion = true {
            didSet {
                guard motion != oldValue else { return }
                (start, tilt) = (nil, .zero)
                if motion { look.start() } else { look.stop() }
            }
        }

        func attach(_ view: SCNView, _ folder: URL, _ failed: @escaping (Bool) -> Void) {
            self.view = view
            look.start()
            Task {
                let made = await Task.detached(priority: .userInitiated) { PhotoStages.open(folder) }.value
                failed(made == nil)
                guard let made else { return }
                stage = made
                view.scene = made.scene
                view.pointOfView = made.camera
            }
            view.addGestureRecognizer(UIPanGestureRecognizer(target: self, action: #selector(pan)))
            view.addGestureRecognizer(UIPinchGestureRecognizer(target: self, action: #selector(pinch)))
            let link = CADisplayLink(target: Ticker { [weak self] in self?.tick() }, selector: #selector(Ticker.tick))
            link.add(to: .main, forMode: .common)
            self.link = link
        }

        func stop() {
            link?.invalidate()
            link = nil
            look.stop()
        }

        private func tick() {
            if motion, let q = look.rotation(view?.window?.windowScene?.interfaceOrientation ?? .portrait) {
                let from = start ?? q
                // Hacia dónde ha girado el iPhone desde que se abrió, visto desde la mano.
                let f = from.inverse.act(q.act(SIMD3<Float>(0, 0, -1)))
                start = simd_slerp(from, q, 0.004) // la postura de descanso cambia: se sigue despacio
                tilt = SIMD2(-f.x, -f.y) * 2.2
            }
            let goal = finger + tilt
            shown += (goal - shown) * 0.18
            // Al soltar más allá del tope, vuelve.
            if !touching { finger += (simd_clamp(finger, SIMD2(-1, -1), SIMD2(1, 1)) - finger) * 0.2 }
            stage?.look(shown.x, shown.y, zoom)
        }

        @objc private func pan(_ g: UIPanGestureRecognizer) {
            guard let view else { return }
            touching = g.state == .began || g.state == .changed
            let t = g.translation(in: view)
            g.setTranslation(.zero, in: view)
            // La figura sigue al dedo: la cámara va al lado contrario.
            finger += SIMD2(Float(t.x / max(view.bounds.width, 1)), Float(t.y / max(view.bounds.height, 1))) * 2.4
            finger = simd_clamp(finger, SIMD2(-1.3, -1.3), SIMD2(1.3, 1.3))
        }

        @objc private func pinch(_ g: UIPinchGestureRecognizer) {
            zoom = max(0.65, min(1.05, zoom / Float(g.scale)))
            g.scale = 1
        }
    }
}
