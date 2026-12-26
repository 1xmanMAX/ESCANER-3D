import SceneKit
import SwiftUI

/// Foto 3D enmarcada: la figura en 3D y el fondo detrás. Se gira hasta donde se escaneó, y no más.
struct Photo3DScreen: View {
    let folder: URL
    @State private var photo: Photo3D?
    @State private var loaded = false
    @State private var motion = true
    @State private var movie: URL?
    @State private var filming = false
    @State private var failed = false

    var body: some View {
        VStack(spacing: 18) {
            if let photo {
                Photo3DSceneView(photo: photo, folder: folder, motion: motion)
                    .aspectRatio(3 / 4, contentMode: .fit)
                    .clipShape(RoundedRectangle(cornerRadius: 22))
                    .overlay(RoundedRectangle(cornerRadius: 22).strokeBorder(.white, lineWidth: 10))
                    .shadow(radius: 14, y: 6)
                    .padding(.horizontal)
                    .accessibilityLabel("Foto 3D. Arrastra para verla desde otros ángulos.")
                Text(motion ? "Mueve el iPhone o arrastra la foto" : "Arrastra la foto").font(.callout).foregroundStyle(.secondary)
                HStack(spacing: 12) {
                    Button { motion.toggle() } label: { Label(motion ? "Dejar quieta" : "Seguir al iPhone", systemImage: "gyroscope") }.buttonStyle(.bordered)
                    if let movie {
                        ShareLink(item: movie) { Label("Compartir el vídeo", systemImage: "square.and.arrow.up") }.buttonStyle(.borderedProminent)
                    } else {
                        Button {
                            filming = true
                            Task {
                                movie = await Task.detached(priority: .userInitiated) { [folder] in await Photo3DMovie.make(photo, folder) }.value
                                (filming, failed) = (false, movie == nil)
                            }
                        } label: { if filming { ProgressView() } else { Label("Hacer un vídeo", systemImage: "video") } }
                        .buttonStyle(.borderedProminent)
                        .disabled(filming)
                    }
                }
                if failed { Text("No se ha podido hacer el vídeo.").font(.caption).foregroundStyle(.red) }
            } else if loaded {
                ContentUnavailableView("No se pudo abrir la foto 3D", systemImage: "photo", description: Text("Faltan archivos o están dañados."))
            } else {
                ProgressView()
            }
        }
        .padding(.vertical)
        .navigationTitle(ScanFolder(url: folder).name ?? "Foto 3D")
        .navigationBarTitleDisplayMode(.inline)
        .toolbar { ShareLink(item: folder) { Label("Compartir todos los archivos", systemImage: "folder") } }
        .task {
            photo = await Task.detached { [folder] in Photo3D.load(folder) }.value
            loaded = true
        }
    }
}

/// Escena de una foto 3D y la cámara que la mira.
final class Photo3DScene {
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
    let photo: Photo3D
    let folder: URL
    let motion: Bool

    func makeCoordinator() -> Coordinator { Coordinator() }

    func makeUIView(context: Context) -> SCNView {
        let view = SCNView()
        view.backgroundColor = .black
        view.antialiasingMode = .multisampling4X
        view.isPlaying = true
        context.coordinator.attach(view, photo, folder)
        return view
    }

    func updateUIView(_ view: SCNView, context: Context) { context.coordinator.motion = motion }

    static func dismantleUIView(_ view: SCNView, coordinator: Coordinator) { coordinator.stop() }

    @MainActor final class Coordinator: NSObject {
        private var stage: Photo3DScene?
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

        func attach(_ view: SCNView, _ photo: Photo3D, _ folder: URL) {
            self.view = view
            look.start()
            Task {
                let made = await Task.detached(priority: .userInitiated) { Photo3DScene(photo, folder) }.value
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
