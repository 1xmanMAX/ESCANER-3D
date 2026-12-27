import SceneKit
import SwiftUI

/// Pantalla de un recorrido: mirar arrastrando o moviendo el iPhone, y tocar las flechas para avanzar.
struct TourScreen: View {
    let folder: URL
    @State private var tour: Tour?
    @State private var current = 0
    @State private var motion = false
    @State private var loaded = false

    @State private var chrome = true

    var body: some View {
        FullScreenViewer(title: ScanFolder(url: folder).name ?? "Recorrido 360", dark: true, chrome: $chrome, handlesTaps: true) {
            if let tour {
                TourSceneView(tour: tour, folder: Tour.folder(folder), motion: motion, current: $current) { chrome.toggle() }
            } else if loaded {
                ContentUnavailableView("No se pudo abrir el recorrido", systemImage: "pano", description: Text("Faltan archivos o están dañados."))
            } else {
                ProgressView()
            }
        } left: {
            Button { motion.toggle() } label: { SideLabel("Mover", "gyroscope", selected: motion) }.accessibilityHint("Se mira moviendo el iPhone")
        } right: {
            if let tour, tour.paradas.indices.contains(current) {
                Menu {
                    let name = ScanFolder(url: folder).name ?? "Recorrido 360"
                    ShareLink(item: SharedWeb(source: .file(Tour.folder(folder)), title: name), preview: SharePreview(name)) { Label("Página web: se abre en cualquier sitio", systemImage: "globe") }
                    ShareLink("Compartir esta foto 360", item: Tour.folder(folder).appending(path: tour.paradas[current].archivo + ".jpg"))
                    ShareLink("Compartir todas las fotos 360", items: tour.paradas.map { Tour.folder(folder).appending(path: $0.archivo + ".jpg") })
                    ShareLink("Compartir todos los archivos", item: folder)
                } label: { SideLabel("Compartir", "square.and.arrow.up") }
            }
        } bottom: {
            if let tour, tour.paradas.count > 1, chrome {
                HStack {
                    TourMap(tour: tour, current: current).frame(width: 92, height: 92).background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 16))
                        .accessibilityLabel("Punto \(current + 1) de \(tour.paradas.count)")
                    Spacer()
                }
            }
        }
        .buttonStyle(.plain)
        .task {
            tour = await Task.detached { [folder] in Tour.load(folder) }.value
            loaded = true
        }
    }
}

/// Plano visto desde arriba: el camino y dónde se está.
private struct TourMap: View {
    let tour: Tour
    let current: Int
    var body: some View {
        Canvas { context, size in
            let p = tour.paradas.map { CGPoint(x: CGFloat($0.position.x), y: CGFloat($0.position.z)) }
            let (x0, x1) = (p.map(\.x).min() ?? 0, p.map(\.x).max() ?? 0), (y0, y1) = (p.map(\.y).min() ?? 0, p.map(\.y).max() ?? 0)
            let k = (min(size.width, size.height) - 28) / max(x1 - x0, y1 - y0, 0.5)
            let at = { (q: CGPoint) in CGPoint(x: size.width / 2 + (q.x - (x0 + x1) / 2) * k, y: size.height / 2 + (q.y - (y0 + y1) / 2) * k) }
            for (i, s) in tour.paradas.enumerated() {
                for j in s.enlaces where j > i && j < p.count {
                    var line = Path()
                    line.move(to: at(p[i]))
                    line.addLine(to: at(p[j]))
                    context.stroke(line, with: .color(.secondary), lineWidth: 1.5)
                }
            }
            for (i, q) in p.enumerated() {
                let r: CGFloat = i == current ? 6 : 3, c = at(q)
                context.fill(Path(ellipseIn: CGRect(x: c.x - r, y: c.y - r, width: 2 * r, height: 2 * r)), with: .color(i == current ? .accentColor : .primary))
            }
        }
    }
}

private struct TourSceneView: UIViewRepresentable {
    let tour: Tour
    let folder: URL
    let motion: Bool
    @Binding var current: Int
    /// Se ha tocado donde no hay por dónde avanzar.
    let tapped: () -> Void

    func makeCoordinator() -> Coordinator { Coordinator(tour, folder, moved: { current = $0 }, tapped: tapped) }

    func makeUIView(context: Context) -> SCNView {
        let view = SCNView()
        context.coordinator.attach(view)
        return view
    }

    func updateUIView(_ view: SCNView, context: Context) { context.coordinator.motion = motion }

    static func dismantleUIView(_ view: SCNView, coordinator: Coordinator) { coordinator.stop() }

    @MainActor final class Coordinator: NSObject {
        private let tour: Tour
        private let folder: URL
        private let moved: (Int) -> Void
        private let tapped: () -> Void
        private weak var view: SCNView?
        private let camera = SCNNode()
        private let arrows = SCNNode()
        private var stop_ = 0
        private var node: SCNNode?
        private var loading = false
        /// Guiñada (positiva a la izquierda) y cabeceo de la mirada.
        private var yaw: Float = 0, pitch: Float = 0
        private var speed = SIMD2<Float>.zero
        private let look = MotionLook()
        /// Lo que el dedo añade al giro del iPhone.
        private var offset: Float = 0
        private var link: CADisplayLink?
        var motion = false {
            didSet {
                guard motion != oldValue else { return }
                if motion { look.start(); offset = .nan } else { look.stop() }
            }
        }

        init(_ tour: Tour, _ folder: URL, moved: @escaping (Int) -> Void, tapped: @escaping () -> Void) {
            (self.tour, self.folder, self.moved, self.tapped) = (tour, folder, moved, tapped)
        }

        func attach(_ view: SCNView) {
            self.view = view
            let scene = SCNScene()
            view.scene = scene
            view.backgroundColor = .black
            view.isPlaying = true
            view.antialiasingMode = .none
            camera.camera = SCNCamera()
            camera.camera?.fieldOfView = 75
            camera.camera?.zNear = 0.02
            camera.camera?.zFar = 200
            scene.rootNode.addChildNode(camera)
            scene.rootNode.addChildNode(arrows)
            view.pointOfView = camera
            view.addGestureRecognizer(UIPanGestureRecognizer(target: self, action: #selector(pan)))
            view.addGestureRecognizer(UIPinchGestureRecognizer(target: self, action: #selector(pinch)))
            view.addGestureRecognizer(UITapGestureRecognizer(target: self, action: #selector(tap)))
            yaw = -tour.paradas[0].rumbo
            camera.simdPosition = tour.paradas[0].position
            // El enlace de pantalla retiene a su destino: va a través de un objeto intermedio.
            let link = CADisplayLink(target: Ticker { [weak self] in self?.tick() }, selector: #selector(Ticker.tick))
            link.add(to: .main, forMode: .common)
            self.link = link
            go(0)
        }

        func stop() {
            link?.invalidate()
            link = nil
            look.stop()
        }

        private func tick() {
            if motion, let q = look.rotation(view?.window?.windowScene?.interfaceOrientation ?? .portrait) {
                let f = q.act(SIMD3<Float>(0, 0, -1))
                let heading = atan2(-f.x, -f.z)
                if offset.isNaN { offset = yaw - heading } // seguir mirando adonde se estaba
                camera.simdOrientation = simd_quatf(angle: offset, axis: SIMD3(0, 1, 0)) * q
                (yaw, pitch) = (offset + heading, asin(max(-1, min(1, f.y))))
                return
            }
            // Al soltar, sigue un poco y se para.
            yaw += speed.x
            pitch = max(-1.45, min(1.45, pitch + speed.y))
            speed *= 0.92
            camera.simdOrientation = simd_quatf(angle: yaw, axis: SIMD3(0, 1, 0)) * simd_quatf(angle: pitch, axis: SIMD3(1, 0, 0))
        }

        @objc private func pan(_ g: UIPanGestureRecognizer) {
            guard let view else { return }
            let k = Float((camera.camera?.fieldOfView ?? 75) * .pi / 180 / max(view.bounds.height, 1))
            let t = g.translation(in: view)
            g.setTranslation(.zero, in: view)
            speed = .zero
            if motion { offset += Float(t.x) * k; return }
            yaw += Float(t.x) * k
            pitch += Float(t.y) * k
            if g.state == .ended {
                let v = g.velocity(in: view)
                speed = SIMD2(Float(v.x), Float(v.y)) * k / 60
            }
        }

        @objc private func pinch(_ g: UIPinchGestureRecognizer) {
            guard let c = camera.camera else { return }
            c.fieldOfView = max(35, min(95, c.fieldOfView / g.scale))
            g.scale = 1
        }

        @objc private func tap(_ g: UITapGestureRecognizer) {
            guard let view, !loading else { return }
            let p = g.location(in: view)
            let far = view.unprojectPoint(SCNVector3(Float(p.x), Float(p.y), 1)), from = camera.simdPosition
            let ray = simd_normalize(SIMD3(far.x - from.x, far.y - from.y, far.z - from.z)), aim = simd_normalize(SIMD2(ray.x, ray.z))
            // La parada más de frente a donde se toca.
            let here = tour.paradas[stop_].position
            let best = tour.paradas[stop_].enlaces.filter { tour.paradas.indices.contains($0) }.map { i -> (Int, Float) in
                let d = tour.paradas[i].position - here
                return (i, simd_dot(simd_normalize(SIMD2(d.x, d.z)), aim))
            }.max { $0.1 < $1.1 }
            // Se avanza tocando el suelo, donde están las flechas; en lo demás, se enseñan o se esconden los botones.
            if let best, best.1 > 0.75, ray.y < -0.1 { go(best.0) } else { tapped() }
        }

        private func go(_ i: Int) {
            guard !loading else { return }
            loading = true
            let s = tour.paradas[i], base = folder.appending(path: s.archivo)
            Task {
                let new = await Task.detached(priority: .userInitiated) {
                    Relief.node(image: base.appendingPathExtension("jpg"), depth: base.appendingPathExtension("prof"), lon: -Float.pi...Float.pi, lat: -Float.pi / 2...Float.pi / 2)
                }.value
                guard let new, let view, let root = view.scene?.rootNode else { loading = false; return }
                new.simdPosition = s.position
                let old = node
                arrows.childNodes.forEach { $0.removeFromParentNode() }
                if let old {
                    // La nueva aparece encima mientras se camina hacia ella.
                    new.opacity = 0
                    new.renderingOrder = 1
                    root.addChildNode(new)
                    // Lo que sube a la GPU, antes de empezar a moverse.
                    _ = await view.prepare([new])
                    SCNTransaction.begin()
                    SCNTransaction.animationDuration = 0.9
                    SCNTransaction.animationTimingFunction = CAMediaTimingFunction(name: .easeInEaseOut)
                    camera.simdPosition = s.position
                    new.opacity = 1
                    SCNTransaction.commit()
                    try? await Task.sleep(for: .milliseconds(950))
                    old.removeFromParentNode()
                } else {
                    root.addChildNode(new)
                }
                new.renderingOrder = -1
                // Vista desde su centro, la distancia da igual: que no tape las flechas.
                new.geometry?.firstMaterial?.readsFromDepthBuffer = false
                new.geometry?.firstMaterial?.writesToDepthBuffer = false
                (node, stop_, loading) = (new, i, false)
                point(from: i)
                moved(i)
            }
        }

        /// Una flecha en el suelo hacia cada parada vecina.
        private func point(from i: Int) {
            let here = tour.paradas[i].position
            for j in tour.paradas[i].enlaces where tour.paradas.indices.contains(j) {
                let d = tour.paradas[j].position - here, flat = SIMD3<Float>(d.x, 0, d.z)
                guard simd_length(flat) > 0.05 else { continue }
                let f = simd_normalize(flat)
                let arrow = SCNNode(geometry: Self.chevron)
                arrow.simdPosition = here + f * 1.5 + SIMD3(0, -0.85, 0)
                arrow.simdOrientation = simd_quatf(angle: atan2(-f.x, -f.z), axis: SIMD3(0, 1, 0)) * simd_quatf(angle: -.pi / 2, axis: SIMD3(1, 0, 0))
                arrow.renderingOrder = 10
                arrows.addChildNode(arrow)
            }
        }

        private static let chevron: SCNGeometry = {
            let p = UIBezierPath()
            p.move(to: CGPoint(x: -0.26, y: -0.06))
            for q in [CGPoint(x: 0, y: 0.2), CGPoint(x: 0.26, y: -0.06), CGPoint(x: 0.26, y: -0.2), CGPoint(x: 0, y: 0.06), CGPoint(x: -0.26, y: -0.2)] { p.addLine(to: q) }
            p.close()
            let shape = SCNShape(path: p, extrusionDepth: 0.01)
            let m = SCNMaterial()
            m.lightingModel = .constant
            m.diffuse.contents = UIColor.white.withAlphaComponent(0.92)
            m.readsFromDepthBuffer = false
            m.isDoubleSided = true
            shape.materials = [m]
            return shape
        }()
    }
}

/// Destino de un CADisplayLink que no retiene a quien lo usa.
@MainActor final class Ticker: NSObject {
    private let action: () -> Void
    init(_ action: @escaping () -> Void) { self.action = action }
    @objc func tick() { action() }
}
