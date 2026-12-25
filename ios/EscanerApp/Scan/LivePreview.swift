import ARKit
import EscanerCore
import SceneKit
import SwiftUI

/// Qué parte falta y hacia dónde moverse, para enseñarlo.
@Observable final class MissingHint {
    fileprivate(set) var text = ""
    /// Parte del objeto ya escaneada (0–1), orientativa; nil si no se distingue un objeto.
    fileprivate(set) var covered: Float?
}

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
    private var pose = matrix_identity_float4x4 // cámara en vertical → mundo
    /// Buscar huecos (solo en objetos: en habitaciones no está medido). Antes de empezar a escanear.
    var findMissing = false
    let hint = MissingHint()
    private let missing = esc_missing_new()
    private var nextMissing = 0.0 // cola de fusión
    private var marks: [SCNNode] = [] // hilo principal

    init() {
        camera.camera = SCNCamera()
        camera.camera?.zNear = 0.02
        camera.camera?.zFar = 12
        scene.rootNode.addChildNode(camera)
    }

    deinit {
        esc_preview_free(preview)
        esc_missing_free(missing)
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
        self.pose = pose
        lock.unlock()
    }

    /// En la cola de fusión, una vez por segundo: huecos de más de unos 4 cm, señalados en la miniatura.
    private func updateMissing(_ scanner: RustScanner, _ c: SIMD3<Float>, _ pose: simd_float4x4, _ now: Double) {
        guard findMissing, now >= nextMissing else { return }
        nextMissing = now + 1
        var options = EscMissingOptions(center: (c.x, c.y, c.z), radius: 1, min_weight: 0.5, max_blocks: 1000)
        var out = EscMissingResult()
        guard esc_missing_update(missing, scanner.pointer, nil, &options, &out) == 0, out.pending == 0 else { return }
        let all = [out.zones.0, out.zones.1, out.zones.2, out.zones.3, out.zones.4].prefix(Int(out.count))
        // Los otros motivos (pocas medidas, lejos, refilón) no se han medido todavía: solo lo que falta.
        let zones = all.filter { $0.reason == 1 }
        let camera = SIMD3(pose.columns.3.x, pose.columns.3.y, pose.columns.3.z)
        func at(_ z: EscMissingZone) -> SIMD3<Float> { SIMD3(z.center.0, z.center.1, z.center.2) }
        let text = zones.min { simd_distance(at($0), camera) < simd_distance(at($1), camera) }.map { z -> String in
            let normal = SIMD3(z.normal.0, z.normal.1, z.normal.2)
            if simd_dot(normal, simd_normalize(camera - at(z))) > 0.35 { return "Falta una parte de este lado: apunta a la marca roja" }
            if normal.y > 0.6 { return "Falta una parte: míralo desde arriba" }
            let side = pose.inverse * SIMD4(z.eye.0, z.eye.1, z.eye.2, 1)
            return side.x > 0 ? "Falta una parte: rodéalo por la derecha" : "Falta una parte: rodéalo por la izquierda"
        } ?? ""
        let covered: Float? = out.covered >= 0 ? out.covered : nil
        let spots = zones.map { (at($0), max(0.012, min($0.size / 4, 0.04))) }
        DispatchQueue.main.async { [self] in
            if hint.text != text { hint.text = text }
            hint.covered = covered
            marks.forEach { $0.removeFromParentNode() }
            marks = spots.map { p, r in
                let ball = SCNSphere(radius: CGFloat(r))
                ball.firstMaterial?.lightingModel = .constant
                ball.firstMaterial?.diffuse.contents = UIColor.systemRed
                ball.firstMaterial?.readsFromDepthBuffer = false // que se vea aunque quede detrás
                let node = SCNNode(geometry: ball)
                node.renderingOrder = 10
                node.simdPosition = p
                scene.rootNode.addChildNode(node)
                return node
            }
        }
    }

    /// En la cola de fusión, tras fundir un fotograma. Solo rehace los trozos que han cambiado (3–4 ms en un ordenador).
    func update(_ scanner: RustScanner) {
        let now = CACurrentMediaTime()
        lock.lock()
        let (c, q, due, pose) = (center, quality, now >= next, self.pose)
        if due { next = now + 0.2 }
        lock.unlock()
        guard due, let c else { return }
        updateMissing(scanner, c, pose, now)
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
            VStack(alignment: .leading, spacing: 6) {
                if !live.hint.text.isEmpty {
                    Text(live.hint.text).font(.callout.bold()).padding(8).background(.red.opacity(0.85), in: RoundedRectangle(cornerRadius: 10)).foregroundStyle(.white)
                }
                if let c = live.hint.covered {
                    Text("Cubierto: \(Int(c * 100)) % aprox.").font(.caption).padding(6).background(.thinMaterial, in: Capsule())
                }
            }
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
    @State private var live: LiveReconstruction = {
        let l = LiveReconstruction()
        l.findMissing = true
        return l
    }()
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
