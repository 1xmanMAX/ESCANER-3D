import ARKit
import EscanerCore
import SceneKit
import SwiftUI

/// Reconstrucción en directo: cada poco saca la malla del volumen, cerca de donde se apunta, y la enseña desde el punto de
/// vista de la cámara. Es la malla de verdad, no la de ARKit: lo que se ve mal aquí, saldrá mal.
final class LiveReconstruction {
    let scene = SCNScene()
    let camera = SCNNode()
    /// Color por calidad (rojo = poco visto) o real.
    @MainActor var showQuality = true { didSet { setOptions() } }

    private var nodes: [SIMD3<Int32>: SCNNode] = [:] // hilo principal
    private let preview = esc_preview_new()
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
    }

    deinit { esc_preview_free(preview) }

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

    /// En la cola de fusión, tras fundir un fotograma. Solo rehace los trozos que han cambiado (3–4 ms en un ordenador).
    func update(_ scanner: RustScanner) {
        let now = CACurrentMediaTime()
        lock.lock()
        let (c, q, due) = (center, quality, now >= next)
        if due { next = now + 0.2 }
        lock.unlock()
        guard due, let c else { return }
        var options = EscPreviewOptions(center: (c.x, c.y, c.z), max_triangles: 150_000, max_groups: 32, min_weight: 0.5, quality: q ? 1 : 0)
        var changes = EscPreviewChanges()
        guard esc_preview_update(preview, scanner.pointer, &options, &changes) == 0, changes.updated + changes.removed > 0 else { return }
        var gone: [SIMD3<Int32>] = [], new: [(SIMD3<Int32>, SCNGeometry)] = []
        for i in 0..<changes.removed {
            var k: [Int32] = [0, 0, 0]
            if esc_preview_removed(preview, i, &k) == 0 { gone.append(SIMD3(k[0], k[1], k[2])) }
        }
        for i in 0..<changes.updated {
            var g = EscPreviewGroup()
            guard esc_preview_group(preview, i, &g) == 0 else { continue }
            let key = SIMD3(g.key.0, g.key.1, g.key.2)
            if let geometry = Self.geometry(g) { new.append((key, geometry)) } else { gone.append(key) }
        }
        DispatchQueue.main.async { [self] in
            for k in gone { nodes.removeValue(forKey: k)?.removeFromParentNode() }
            for (k, geometry) in new {
                if let node = nodes[k] { node.geometry = geometry; continue }
                let node = SCNNode(geometry: geometry)
                nodes[k] = node
                scene.rootNode.addChildNode(node)
            }
        }
    }

    private static let material: SCNMaterial = {
        let m = SCNMaterial()
        m.lightingModel = .lambert
        m.isDoubleSided = true
        return m
    }()

    /// Copia el trozo: sus punteros solo valen hasta la siguiente actualización.
    private static func geometry(_ g: EscPreviewGroup) -> SCNGeometry? {
        let n = Int(g.vertices), t = Int(g.triangles)
        guard n > 0, t > 0, let p = g.positions, let nr = g.normals, let c = g.colors, let ix = g.indices else { return nil }
        func source(_ d: UnsafePointer<Float>, _ semantic: SCNGeometrySource.Semantic) -> SCNGeometrySource {
            SCNGeometrySource(data: Data(bytes: d, count: n * 12), semantic: semantic, vectorCount: n, usesFloatComponents: true,
                              componentsPerVector: 3, bytesPerComponent: 4, dataOffset: 0, dataStride: 12)
        }
        // SceneKit espera el color en lineal; con bytes sin convertir sale lavado.
        let linear = (0..<n * 3).map { srgb[Int(c[$0])] }
        let colors = linear.withUnsafeBufferPointer { source($0.baseAddress!, .color) }
        let element = SCNGeometryElement(data: Data(bytes: ix, count: t * 12), primitiveType: .triangles, primitiveCount: t, bytesPerIndex: 4)
        let geometry = SCNGeometry(sources: [source(p, .vertex), source(nr, .normal), colors], elements: [element])
        geometry.materials = [material]
        return geometry
    }

    private static let srgb: [Float] = (0..<256).map { let v = Float($0) / 255; return v <= 0.04045 ? v / 12.92 : pow((v + 0.055) / 1.055, 2.4) }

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
