import ARKit
import SceneKit
import SwiftUI

/// Reconstrucción en directo: cada poco saca la malla del volumen, cerca de donde se apunta, y la enseña desde el punto de
/// vista de la cámara. Es la malla de verdad, no la de ARKit: lo que se ve mal aquí, saldrá mal.
final class LiveReconstruction {
    let scene = SCNScene()
    let camera = SCNNode()
    /// Color por calidad (rojo = poco visto) o real.
    @MainActor var showQuality = true { didSet { setOptions() } }

    private let mesh = SCNNode()
    // Compartido entre el hilo principal y la cola de fusión.
    private let lock = NSLock()
    private var center: SIMD3<Float>?
    private var quality = true
    private var next = 0.0

    init() {
        camera.camera = SCNCamera()
        camera.camera?.zNear = 0.02
        camera.camera?.zFar = 12
        scene.rootNode.addChildNode(camera)
        scene.rootNode.addChildNode(mesh)
    }

    @MainActor private func setOptions() {
        lock.lock()
        quality = showQuality
        next = 0
        lock.unlock()
    }

    /// En cada fotograma, desde el hilo principal: la miniatura mira lo mismo que la cámara, algo más atrás.
    func follow(_ frame: ARFrame) {
        let pose = frame.camera.viewMatrix(for: .portrait).inverse
        let forward = -SIMD3(pose.columns.2.x, pose.columns.2.y, pose.columns.2.z)
        let eye = SIMD3(pose.columns.3.x, pose.columns.3.y, pose.columns.3.z)
        var behind = pose
        behind.columns.3 = SIMD4(eye - forward * 0.15, 1)
        SCNTransaction.begin()
        SCNTransaction.disableActions = true
        camera.simdTransform = behind
        SCNTransaction.commit()
        let depth = Self.centerDepth(frame) ?? 1
        lock.lock()
        center = eye + forward * depth
        lock.unlock()
    }

    /// En la cola de fusión, tras fundir un fotograma.
    func update(_ scanner: RustScanner) {
        let now = CACurrentMediaTime()
        lock.lock()
        let (c, q, due) = (center, quality, now >= next)
        lock.unlock()
        guard due, let c, let m = scanner.preview(center: c, radius: 2, quality: q) else { return }
        let geometry = MeshViewer.geometry(m)
        geometry.firstMaterial?.lightingModel = .lambert
        // Que nunca ocupe más de una quinta parte del tiempo de la fusión.
        let cost = CACurrentMediaTime() - now
        lock.lock()
        next = now + max(0.7, cost * 5)
        lock.unlock()
        DispatchQueue.main.async { self.mesh.geometry = geometry }
    }

    /// Sin cámara (simulador y pruebas).
    func show(_ scanner: RustScanner, from eye: SIMD3<Float>, to target: SIMD3<Float>) {
        camera.simdPosition = eye
        camera.simdLook(at: target)
        lock.lock()
        center = target
        lock.unlock()
        update(scanner)
    }

    /// Profundidad en el centro de la imagen.
    private static func centerDepth(_ frame: ARFrame) -> Float? {
        guard let map = frame.sceneDepth?.depthMap else { return nil }
        CVPixelBufferLockBaseAddress(map, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(map, .readOnly) }
        guard let base = CVPixelBufferGetBaseAddress(map) else { return nil }
        let offset = CVPixelBufferGetHeight(map) / 2 * CVPixelBufferGetBytesPerRow(map) + CVPixelBufferGetWidth(map) / 2 * 4
        let d = base.load(fromByteOffset: offset, as: Float.self)
        return d > 0.1 && d < 5 ? d : nil
    }
}

/// Miniatura de la reconstrucción. Se toca para ampliarla; el botón cambia entre calidad y color real.
struct LivePreviewView: View {
    let live: LiveReconstruction
    @State private var large = false
    @State private var quality = true

    var body: some View {
        HStack(alignment: .bottom) {
            LiveSceneView(live: live)
                .frame(width: large ? 300 : 130, height: large ? 380 : 165)
                .clipShape(RoundedRectangle(cornerRadius: 14))
                .overlay(RoundedRectangle(cornerRadius: 14).strokeBorder(.white.opacity(0.7), lineWidth: 1.5))
                .overlay(alignment: .topTrailing) {
                    Button { quality.toggle(); live.showQuality = quality } label: {
                        Image(systemName: quality ? "paintpalette" : "checkmark.seal").padding(7).background(.thinMaterial, in: Circle())
                    }
                    .padding(6)
                    .accessibilityLabel(quality ? "Ver con el color real" : "Ver la calidad")
                }
                .overlay(alignment: .bottom) {
                    if quality { Text("rojo: acércate y repasa").font(.caption2).padding(4).background(.thinMaterial, in: Capsule()).padding(4) }
                }
                .onTapGesture { withAnimation { large.toggle() } }
            Spacer()
        }
        .padding(.horizontal)
    }
}

private struct LiveSceneView: UIViewRepresentable {
    let live: LiveReconstruction
    func makeUIView(context: Context) -> SCNView {
        let v = SCNView()
        v.scene = live.scene
        v.pointOfView = live.camera
        v.autoenablesDefaultLighting = true
        v.backgroundColor = UIColor(white: 0.08, alpha: 1)
        v.preferredFramesPerSecond = 20 // comparte la GPU con la cámara
        v.isUserInteractionEnabled = false
        return v
    }
    func updateUIView(_ uiView: SCNView, context: Context) {}
}

#if DEBUG
/// La miniatura con la escena sintética.
struct MiniatureDemo: View {
    @State private var live = LiveReconstruction()
    var body: some View {
        VStack {
            Spacer()
            LivePreviewView(live: live)
        }
        .background(.gray)
        .onAppear {
            let scanner = Demo.scan()
            guard let mesh = scanner.extractMesh() else { return }
            let (lo, hi) = mesh.bounds()
            let c = (lo + hi) / 2
            live.show(scanner, from: c + SIMD3(0.5, 0.6, 0.9), to: c)
        }
    }
}
#endif
