import EscanerCore
import MetalKit
import SwiftUI
import simd

/// Punto de vista del visor. Se conserva al cambiar de archivo mientras el splat mejora.
final class SplatCamera {
    var yaw: Float = 0, pitch: Float = 0.3
    var distance: Float?, target: SIMD3<Float>?
    /// Dirección desde la que se grabó y cuánto se puede girar a cada lado; nil = vuelta entera.
    var limit: (yaw: Float, range: Float)?

    init() {}

    /// Mirando a un punto desde otro.
    init(lookingAt t: SIMD3<Float>, from eye: SIMD3<Float>) {
        let back = eye - t, d = max(simd_length(back), 0.05)
        (target, distance) = (t, d)
        yaw = atan2(back.x, back.z)
        pitch = asin(max(-1, min(1, back.y / d)))
    }

    /// Desde donde se hicieron las fotos, mirando a donde más coinciden sus ejes.
    init?(dataset: URL) {
        let cams = SplatWalk.cameras(dataset)
        guard cams.count >= 3 else { return nil }
        let eye = cams.map(\.eye).reduce(.zero, +) / Float(cams.count)
        let dir = simd_normalize(cams.map(\.dir).reduce(.zero, +))
        // Punto más cercano a todos los ejes: Σ(I − d dᵀ)(x − c) = 0.
        var a = simd_float3x3(0), b = SIMD3<Float>.zero
        for c in cams {
            let m = matrix_identity_float3x3 - simd_float3x3(columns: (c.dir * c.dir.x, c.dir * c.dir.y, c.dir * c.dir.z))
            a += m
            b += m * c.eye
        }
        var t = eye + dir * 0.6
        if abs(a.determinant) > 1e-4 {
            let x = a.inverse * b
            if simd_dot(x - eye, dir) > 0.15, simd_distance(x, eye) < 4 { t = x }
        }
        let back = eye - t, d = simd_length(back)
        guard d > 0.01 else { return nil }
        (target, distance) = (t, d)
        yaw = atan2(back.x, back.z)
        pitch = asin(max(-1, min(1, back.y / d)))
        let angles = cams.map { c -> Float in
            let a = atan2(c.eye.x - t.x, c.eye.z - t.z) - yaw
            return abs(atan2(sin(a), cos(a)))
        }
        let spread = angles.max() ?? 0
        if spread < 2.2 { limit = (yaw, spread + 0.25) } // un poco más allá de lo grabado
    }
}

/// Renderizador Metal de Gaussian Splats. El orden de profundidad se calcula en Rust (radix sort)
/// en segundo plano y se sube a la GPU cuando la cámara cambia.
final class SplatRenderer: NSObject, MTKViewDelegate {
    struct Uniforms {
        var view: simd_float4x4
        var proj: simd_float4x4
        var viewport: SIMD2<Float>
        var focal: SIMD2<Float>
    }

    let count: Int
    let center: SIMD3<Float>
    let radius: Float
    // Cámara orbital (y arriba, como el mundo de ARKit).
    var yaw: Float = 0
    var pitch: Float = 0.3
    var distance: Float
    var target: SIMD3<Float>
    private var camera: SplatCamera?

    /// Coloca la vista en `c` y la mantiene al día con los gestos.
    func follow(_ c: SplatCamera) {
        (yaw, pitch) = (c.yaw, c.pitch)
        distance = c.distance ?? distance
        target = c.target ?? target
        camera = c
    }

    /// Paseo por el recorrido, o nil para girar alrededor.
    private(set) var walk: SplatWalk?
    private var place: Float = 0
    private var look = SIMD2<Float>.zero

    func stroll(_ w: SplatWalk?, at t: Float) {
        guard let w else {
            if walk != nil, let camera { follow(camera) }
            return walk = nil
        }
        if walk == nil { look = .zero }
        (walk, place) = (w, t)
        stand()
    }

    func lookAround(_ d: SIMD2<Float>) {
        look = simd_clamp(look + d, -SplatWalk.look, SplatWalk.look)
        stand()
    }

    /// De pie en el recorrido: el centro de giro, justo delante.
    private func stand() {
        guard let walk else { return }
        let (e, f) = walk.at(place)
        yaw = atan2(-f.x, -f.z) + look.x
        pitch = max(-1.4, min(1.4, asin(max(-1, min(1, -f.y))) + look.y))
        distance = radius * 0.4
        target = e - SIMD3(cos(pitch) * sin(yaw), sin(pitch), cos(pitch) * cos(yaw)) * distance
    }

    func gestureEnded() {
        guard let camera else { return }
        if let l = camera.limit { yaw = min(l.yaw + l.range, max(l.yaw - l.range, yaw)) }
        (camera.yaw, camera.pitch, camera.distance, camera.target) = (yaw, pitch, distance, target)
    }

    private let scene: OpaquePointer
    private let device: MTLDevice
    private let queue: MTLCommandQueue
    private let pipeline: MTLRenderPipelineState
    private let positions, colors, covs: MTLBuffer
    private var orderBuffers: [MTLBuffer]
    private var current = 0
    private var sorting = false
    private var sortedFor: (eye: SIMD3<Float>, forward: SIMD3<Float>)?
    private let sortQueue = DispatchQueue(label: "escaner.splat.sort", qos: .userInteractive)

    init?(url: URL, device: MTLDevice) {
        guard let s = url.path.withCString({ esc_splat_scene_load($0) }) else { return nil }
        let n = Int(esc_splat_scene_count(s))
        var p: UnsafePointer<Float>?, c: UnsafePointer<Float>?, v: UnsafePointer<Float>?
        esc_splat_scene_data(s, &p, &c, &v)
        guard n > 0, let p, let c, let v,
              let q = device.makeCommandQueue(), let lib = device.makeDefaultLibrary(),
              let pb = device.makeBuffer(bytes: p, length: n * 12, options: .storageModeShared),
              let cb = device.makeBuffer(bytes: c, length: n * 16, options: .storageModeShared),
              let vb = device.makeBuffer(bytes: v, length: n * 24, options: .storageModeShared),
              let o0 = device.makeBuffer(length: n * 4, options: .storageModeShared),
              let o1 = device.makeBuffer(length: n * 4, options: .storageModeShared)
        else { esc_splat_scene_free(s); return nil }

        let desc = MTLRenderPipelineDescriptor()
        desc.vertexFunction = lib.makeFunction(name: "splat_vertex")
        desc.fragmentFunction = lib.makeFunction(name: "splat_fragment")
        let att = desc.colorAttachments[0]!
        att.pixelFormat = .bgra8Unorm
        att.isBlendingEnabled = true
        att.rgbBlendOperation = .add
        att.alphaBlendOperation = .add
        att.sourceRGBBlendFactor = .one
        att.sourceAlphaBlendFactor = .one
        att.destinationRGBBlendFactor = .oneMinusSourceAlpha
        att.destinationAlphaBlendFactor = .oneMinusSourceAlpha
        guard let pso = try? device.makeRenderPipelineState(descriptor: desc) else { esc_splat_scene_free(s); return nil }

        // Centro robusto: mediana por eje (ignora floaters lejanos).
        let pts = UnsafeBufferPointer(start: p, count: n * 3)
        func median(_ axis: Int) -> Float {
            var a = stride(from: axis, to: n * 3, by: max(3, (n / 20_000) * 3)).map { pts[$0] }
            a.sort()
            return a[a.count / 2]
        }
        let ctr = SIMD3<Float>(median(0), median(1), median(2))
        var dists = stride(from: 0, to: n, by: max(1, n / 20_000)).map {
            simd_distance(SIMD3(pts[$0 * 3], pts[$0 * 3 + 1], pts[$0 * 3 + 2]), ctr)
        }
        dists.sort()
        let r = max(dists[Int(Double(dists.count) * 0.9)], 0.05)

        scene = s; self.device = device; queue = q; pipeline = pso
        positions = pb; colors = cb; covs = vb; orderBuffers = [o0, o1]
        count = n; center = ctr; radius = r; distance = r * 2.5; target = ctr
        super.init()
        let identity = (0..<UInt32(n)).map { $0 }
        identity.withUnsafeBytes { o0.contents().copyMemory(from: $0.baseAddress!, byteCount: n * 4) }
    }

    // La ordenación en curso retiene `self`, así que la escena no se libera a mitad de un sort.
    deinit { esc_splat_scene_free(scene) }

    var eye: SIMD3<Float> {
        target + SIMD3(cos(pitch) * sin(yaw), sin(pitch), cos(pitch) * cos(yaw)) * distance
    }

    private func requestSort(eye: SIMD3<Float>, forward: SIMD3<Float>) {
        if let last = sortedFor, simd_distance(last.eye, eye) < radius * 0.02, simd_dot(last.forward, forward) > 0.9995 { return }
        guard !sorting else { return }
        sorting = true
        let back = 1 - current
        let buf = orderBuffers[back]
        let n = count
        sortQueue.async { [weak self] in
            guard let self else { return }
            let e = eye, f = forward
            let idx = withUnsafePointer(to: e) { ep in withUnsafePointer(to: f) { fp in
                esc_splat_scene_sort(self.scene, UnsafeRawPointer(ep).assumingMemoryBound(to: Float.self),
                                     UnsafeRawPointer(fp).assumingMemoryBound(to: Float.self))
            } }
            if let idx { buf.contents().copyMemory(from: idx, byteCount: n * 4) }
            DispatchQueue.main.async {
                self.current = back
                self.sortedFor = (eye, forward)
                self.sorting = false
            }
        }
    }

    func mtkView(_ view: MTKView, drawableSizeWillChange size: CGSize) {}

    func draw(in view: MTKView) {
        guard let rpd = view.currentRenderPassDescriptor, let drawable = view.currentDrawable,
              let cmd = queue.makeCommandBuffer(), let enc = cmd.makeRenderCommandEncoder(descriptor: rpd) else { return }
        let size = view.drawableSize
        let aspect = Float(size.width / max(size.height, 1))
        // De pie dentro de un sitio y con el iPhone en vertical, 50° dejan ver una franja muy estrecha. Más de 68° se saldría de lo que abarca una foto.
        let fovY: Float = (walk != nil && aspect < 1 ? 68 : 50) * .pi / 180
        let e = eye
        let forward = simd_normalize(target - e)
        let viewM = Self.lookAt(eye: e, target: target, up: SIMD3(0, 1, 0))
        let near = max(distance * 0.01, 0.005)
        let proj = Self.perspective(fovY: fovY, aspect: aspect, near: near, far: distance + radius * 20)
        let fy = Float(size.height) / 2 / tan(fovY / 2)
        var u = Uniforms(view: viewM, proj: proj, viewport: SIMD2(Float(size.width), Float(size.height)),
                         focal: SIMD2(fy, fy))
        requestSort(eye: e, forward: forward)

        enc.setRenderPipelineState(pipeline)
        enc.setVertexBuffer(positions, offset: 0, index: 0)
        enc.setVertexBuffer(colors, offset: 0, index: 1)
        enc.setVertexBuffer(covs, offset: 0, index: 2)
        enc.setVertexBuffer(orderBuffers[current], offset: 0, index: 3)
        enc.setVertexBytes(&u, length: MemoryLayout<Uniforms>.stride, index: 4)
        enc.drawPrimitives(type: .triangleStrip, vertexStart: 0, vertexCount: 4, instanceCount: count)
        enc.endEncoding()
        cmd.present(drawable)
        cmd.commit()
    }

    static func lookAt(eye: SIMD3<Float>, target: SIMD3<Float>, up: SIMD3<Float>) -> simd_float4x4 {
        let z = simd_normalize(eye - target)
        let x = simd_normalize(simd_cross(up, z))
        let y = simd_cross(z, x)
        return simd_float4x4(rows: [
            SIMD4(x, -simd_dot(x, eye)), SIMD4(y, -simd_dot(y, eye)), SIMD4(z, -simd_dot(z, eye)), SIMD4(0, 0, 0, 1),
        ])
    }

    /// Perspectiva con profundidad en [0, 1] (convención Metal).
    static func perspective(fovY: Float, aspect: Float, near: Float, far: Float) -> simd_float4x4 {
        let ys = 1 / tan(fovY / 2), xs = ys / aspect, zs = far / (near - far)
        return simd_float4x4(columns: (
            SIMD4(xs, 0, 0, 0), SIMD4(0, ys, 0, 0), SIMD4(0, 0, zs, -1), SIMD4(0, 0, zs * near, 0)))
    }
}

struct SplatMetalView: UIViewRepresentable {
    let url: URL
    @Binding var error: String?
    var camera: SplatCamera?
    /// Menos fotogramas mientras se entrena: comparten la GPU.
    var fps = 60
    /// Paseo por el recorrido, y en qué parte (0–1). nil = girar alrededor.
    var walk: SplatWalk?
    var place: Float = 0

    func makeCoordinator() -> Coordinator { Coordinator() }

    func makeUIView(context: Context) -> MTKView {
        let view = MTKView()
        view.device = MTLCreateSystemDefaultDevice()
        view.colorPixelFormat = .bgra8Unorm
        view.clearColor = MTLClearColor(red: 0.08, green: 0.08, blue: 0.1, alpha: 1)
        view.preferredFramesPerSecond = fps
        let pan = UIPanGestureRecognizer(target: context.coordinator, action: #selector(Coordinator.pan(_:)))
        let pinch = UIPinchGestureRecognizer(target: context.coordinator, action: #selector(Coordinator.pinch(_:)))
        let twoFinger = UIPanGestureRecognizer(target: context.coordinator, action: #selector(Coordinator.move(_:)))
        twoFinger.minimumNumberOfTouches = 2
        pan.maximumNumberOfTouches = 1
        [pan, pinch, twoFinger].forEach(view.addGestureRecognizer)
        return view
    }

    func updateUIView(_ view: MTKView, context: Context) {
        view.preferredFramesPerSecond = fps
        let c = context.coordinator
        c.stroll = (walk, place)
        c.renderer?.stroll(walk, at: place)
        guard c.url != url else { return }
        c.url = url
        // Leer el archivo (cientos de miles de gaussianas) fuera del hilo principal; mientras, se ve el anterior.
        Task {
            let (url, device) = (url, view.device)
            let r = await Task.detached(priority: .userInitiated) { device.flatMap { SplatRenderer(url: url, device: $0) } }.value
            guard c.url == url else { return }
            guard let r else { return error = "No se ha podido abrir la escena" }
            if let camera { r.follow(camera) }
            r.stroll(c.stroll.walk, at: c.stroll.place)
            c.renderer = r
            view.delegate = r
        }
    }

    final class Coordinator: NSObject {
        var url: URL?
        var renderer: SplatRenderer?
        var stroll: (walk: SplatWalk?, place: Float) = (nil, 0)
        private var startDistance: Float = 1

        @objc func pan(_ g: UIPanGestureRecognizer) {
            guard let r = renderer, let v = g.view else { return }
            let t = g.translation(in: v)
            if r.walk != nil {
                // Lo que se ve va con el dedo.
                r.lookAround(SIMD2(Float(t.x), -Float(t.y)) * 0.0018)
                return g.setTranslation(.zero, in: v)
            }
            r.yaw -= Float(t.x) * 0.008
            r.pitch = min(1.5, max(-1.5, r.pitch + Float(t.y) * 0.008))
            r.gestureEnded()
            g.setTranslation(.zero, in: v)
        }

        @objc func pinch(_ g: UIPinchGestureRecognizer) {
            guard let r = renderer, r.walk == nil else { return }
            if g.state == .began { startDistance = r.distance }
            r.distance = max(r.radius * 0.05, startDistance / Float(g.scale))
            r.gestureEnded()
        }

        @objc func move(_ g: UIPanGestureRecognizer) {
            guard let r = renderer, r.walk == nil, let v = g.view else { return }
            let t = g.translation(in: v)
            let f = simd_normalize(r.target - r.eye)
            let right = simd_normalize(simd_cross(f, SIMD3(0, 1, 0)))
            let up = simd_cross(right, f)
            let k = r.distance * 0.0015
            r.target += (-right * Float(t.x) + up * Float(t.y)) * k
            r.gestureEnded()
            g.setTranslation(.zero, in: v)
        }
    }
}

struct SplatViewerScreen: View {
    let url: URL
    /// Desde dónde empezar; nil = desde donde se hicieron las fotos.
    var start: SplatCamera?
    @State private var error: String?
    @State private var camera: SplatCamera?
    @State private var ready = false
    @State private var walk: SplatWalk?
    @State private var walking = false
    @State private var place = 0.0
    private var title: String { ScanFolder(url: url.deletingLastPathComponent()).name ?? "Escena 3D" }
    @State private var chrome = true
    var body: some View {
        FullScreenViewer(title: "Escena con calidad de foto", dark: true, chrome: $chrome) {
            ZStack { if ready { SplatMetalView(url: url, error: $error, camera: camera, walk: walking ? walk : nil, place: Float(place)) } }
                .overlay { if let error { Text(error).padding().background(.thinMaterial, in: Capsule()) } }
        } left: {
            if walk != nil {
                Button { walking = true } label: { SideLabel("Pasear", "figure.walk", selected: walking) }
                Button { walking = false } label: { SideLabel("Girar", "rotate.3d", selected: !walking) }
            }
        } right: {
            if walk != nil {
                ShareLink(item: SharedWeb(source: .file(url), title: title), preview: SharePreview(title)) { SideLabel("Compartir", "square.and.arrow.up") }
            }
            ShareLink(item: url) { SideLabel("Archivo PLY", "doc") }
        } bottom: {
            if walking, chrome {
                HStack(spacing: 12) {
                    Image(systemName: "figure.walk")
                    Slider(value: $place).accessibilityLabel("Avanzar por el recorrido")
                }
                .padding(.horizontal, 16).padding(.vertical, 8).background(.ultraThinMaterial, in: Capsule())
            }
        }
        .buttonStyle(.plain)
        .onAppear {
            guard !ready else { return }
            let folder = url.deletingLastPathComponent(), dataset = folder.appending(path: "dataset")
            camera = start ?? SplatCamera(dataset: dataset)
            walk = SplatWalk(dataset: dataset)
            // Un sitio se recorre; un objeto se rodea.
            walking = start == nil && walk?.long == true && !ScanFolder(url: folder).isObject
            ready = true
        }
    }
}
