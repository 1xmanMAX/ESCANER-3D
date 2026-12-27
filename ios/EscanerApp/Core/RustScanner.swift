import ARKit
import EscanerCore
import simd

/// Envoltorio Swift del núcleo Rust (fusión TSDF + malla). Úsalo desde una única cola serie.
final class RustScanner {
    private let handle: OpaquePointer
    let voxelSize: Float

    static func params(voxelSize: Float, maxDepth: Float = 4.0) -> EscTsdfParams {
        EscTsdfParams(
            voxel_size: voxelSize,
            truncation: max(4 * voxelSize, 0.015), // ruido LiDAR ~1 cm: no truncar por debajo
            min_depth: 0.15,
            max_depth: maxDepth,
            max_weight: 128
        )
    }

    init?(voxelSize: Float, maxDepth: Float = 4.0) {
        let params = Self.params(voxelSize: voxelSize, maxDepth: maxDepth)
        guard let h = esc_scanner_new(params) else { return nil }
        handle = h
        self.voxelSize = voxelSize
    }

    private init(handle: OpaquePointer, voxelSize: Float) {
        self.handle = handle
        self.voxelSize = voxelSize
    }

    deinit {
        esc_scanner_free(handle)
        esc_refiner_free(refiner)
        esc_cierre_free(closer)
    }

    /// Corrige la pose de cada fotograma contra lo ya escaneado (nil = se funde con la de ARKit).
    private var refiner: OpaquePointer?
    /// Pose en el modelo = `correction` · pose de ARKit. Todo lo que use poses junto a la malla (fotos, marcadores) la necesita.
    private(set) var correction = matrix_identity_float4x4

    func refinePoses() { if refiner == nil, closer == nil { refiner = esc_refiner_new() } }

    /// Coloca cada fotograma contra lo que se vio antes de esa zona y, en segundo plano, corrige todo el recorrido y rehace lo que se haya movido: así, al volver, no sale una
    /// segunda capa. En lugar de `refinePoses`.
    private var closer: OpaquePointer?
    private(set) var closing = EscCierreInforme()
    var closesLoops: Bool { closer != nil }
    func closeLoops() { if closer == nil { closer = esc_cierre_new() } }

    /// Dónde está ahora en el modelo una pose de ARKit de esa hora. Las correcciones mueven también lo ya hecho.
    func place(_ arkit: simd_float4x4, at time: TimeInterval) -> simd_float4x4? {
        guard let closer else { return nil }
        let from = Pose.arkitToOpenCV(arkit).columnMajor
        var to = [Float](repeating: 0, count: 16)
        guard esc_cierre_pose(closer, time, from, &to) == 0 else { return nil }
        return simd_float4x4(SIMD4(to[0...3]), SIMD4(to[4...7]), SIMD4(to[8...11]), SIMD4(to[12...15]))
    }

    /// Último ajuste con todo, antes de sacar la malla. Bloqueante, unos segundos.
    func finishClosing() { if let closer { _ = esc_cierre_terminar(closer, handle, nil, nil, &closing) } }

    /// Por cuánto hay que multiplicarlo todo para que mida lo que dice ARKit: el LiDAR suele medir de más. Tras `finishClosing`; 1 si no está claro.
    var realScale: Float { closer != nil && closing.escala > 0.94 && closing.escala < 1.06 ? closing.escala : 1 }
    /// El volumen sin multiplicar, para seguir fundiendo en él.
    static func rawVolume(_ folder: URL) -> URL { folder.appending(path: "tsdf_crudo.bin") }

    /// Lo que recuerda del recorrido, para seguir otro día sobre el mismo escaneo: sin ello, lo nuevo saldría en otra capa.
    static func closingFile(_ folder: URL) -> URL { folder.appending(path: "cierre.bin") }
    func saveClosing(_ folder: URL) { if let closer { _ = Self.closingFile(folder).path.withCString { esc_cierre_guarda(closer, $0) } } }
    /// true si había algo guardado.
    func loadClosing(_ folder: URL) -> Bool {
        guard closer == nil, let c = Self.closingFile(folder).path.withCString({ esc_cierre_carga($0) }) else { return false }
        closer = c
        return true
    }

    private func fuse(lidar: UnsafePointer<EscDepthFrame>, enhanced: UnsafePointer<EscDepthFrame>?, time: TimeInterval) -> Int64 {
        if let closer {
            var c = [Float](repeating: 0, count: 16)
            let n = esc_cierre_integrate(closer, handle, lidar, enhanced, time, Float(ScanSettings.shared.lidarOffset), &c, &closing)
            if n >= 0 { correction = simd_float4x4(SIMD4(c[0...3]), SIMD4(c[4...7]), SIMD4(c[8...11]), SIMD4(c[12...15])) }
            return Int64(n)
        }
        guard let refiner else { return esc_scanner_integrate(handle, enhanced ?? lidar) }
        var c = [Float](repeating: 0, count: 16)
        let n = esc_refiner_integrate(refiner, handle, lidar, enhanced, Float(ScanSettings.shared.lidarOffset), &c, nil)
        if n >= 0 { correction = simd_float4x4(SIMD4(c[0...3]), SIMD4(c[4...7]), SIMD4(c[8...11]), SIMD4(c[12...15])) }
        return n
    }

    /// Guarda el TSDF (persistencia de secciones).
    /// `scale`: como si todo midiera tantas veces más, para que case con la malla entregada.
    func save(to url: URL, scale: Float = 1) throws {
        if url.path.withCString({ esc_scanner_save_scaled(handle, $0, scale) }) != 0 { throw CocoaError(.fileWriteUnknown) }
    }

    static func load(_ url: URL, voxelSize: Float) -> RustScanner? {
        guard let h = url.path.withCString({ esc_scanner_load($0) }) else { return nil }
        return RustScanner(handle: h, voxelSize: voxelSize)
    }

    /// Para otras funciones del núcleo que solo leen el volumen.
    var pointer: OpaquePointer { handle }

    /// Objeto rodeado de cerca, o espacio (por defecto). Antes de empezar a fundir.
    func setObjectMode(_ on: Bool) {
        esc_scanner_set_object_mode(handle, on ? 1 : 0)
        // Experimental: las dos caras de una pared fina, por separado.
        esc_scanner_set_split_sides(handle, on && ScanSettings.shared.splitSides ? 1 : 0)
    }

    func reset() {
        esc_scanner_reset(handle)
        if let closer { esc_cierre_reset(closer) }
        correction = matrix_identity_float4x4
        if let refiner { esc_refiner_reset(refiner) }
    }
    /// ARKit ha cambiado de marco (relocalización).
    func forgetCorrection() {
        guard closer == nil else { return } // se da cuenta sola
        if let refiner { esc_refiner_reset(refiner) }
        correction = matrix_identity_float4x4
    }
    var blockCount: UInt64 { esc_scanner_block_count(handle) }
    var memoryBytes: UInt64 { esc_scanner_memory_bytes(handle) }

    /// Integra una profundidad ya mejorada (PromptDA, 1008x756) con el color del frame.
    @discardableResult
    func integrate(_ frame: ARFrame, enhanced: DepthEnhancer.Output) -> Int64 {
        let image = frame.capturedImage
        CVPixelBufferLockBaseAddress(image, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(image, .readOnly) }
        let iw = CVPixelBufferGetWidth(image), ih = CVPixelBufferGetHeight(image)
        return enhanced.depth.withUnsafeBufferPointer { buf in
            var f = EscDepthFrame()
            f.depth = buf.baseAddress
            f.width = UInt32(enhanced.width)
            f.height = UInt32(enhanced.height)
            f.depth_stride = UInt32(enhanced.width * 4)
            f.intrinsics = frame.camera.intrinsics.scaled(sx: Float(enhanced.width) / Float(iw),
                                                         sy: Float(enhanced.height) / Float(ih))
            Pose.setCamToWorld(&f, Pose.arkitToOpenCV(frame.camera.transform))
            setColor(&f, image)
            esc_scanner_set_depth_offset(handle, ScanSettings.shared.aiFollowsLidar ? 0 : Float(ScanSettings.shared.aiOffset))
            // La pose se corrige con el LiDAR; se funde la profundidad de la red.
            guard let conf = enhanced.confidence else {
                return withLidar(frame, .medium) { [f] lidar in withUnsafePointer(to: f) { fuse(lidar: lidar, enhanced: $0, time: frame.timestamp) } } ?? esc_scanner_integrate(handle, &f)
            }
            return conf.withUnsafeBufferPointer { c in
                f.confidence = c.baseAddress
                f.confidence_stride = UInt32(enhanced.width)
                f.min_confidence = 1
                return withLidar(frame, .medium) { [f] lidar in withUnsafePointer(to: f) { fuse(lidar: lidar, enhanced: $0, time: frame.timestamp) } } ?? esc_scanner_integrate(handle, &f)
            }
        }
    }

    private func setColor(_ f: inout EscDepthFrame, _ image: CVPixelBuffer) {
        guard CVPixelBufferGetPlaneCount(image) >= 2 else { return }
        f.color.format = UInt32(ESC_COLOR_YCBCR420)
        f.color.width = UInt32(CVPixelBufferGetWidth(image))
        f.color.height = UInt32(CVPixelBufferGetHeight(image))
        f.color.plane0 = CVPixelBufferGetBaseAddressOfPlane(image, 0).map { UnsafePointer($0.assumingMemoryBound(to: UInt8.self)) }
        f.color.plane0_stride = UInt32(CVPixelBufferGetBytesPerRowOfPlane(image, 0))
        f.color.plane1 = CVPixelBufferGetBaseAddressOfPlane(image, 1).map { UnsafePointer($0.assumingMemoryBound(to: UInt8.self)) }
        f.color.plane1_stride = UInt32(CVPixelBufferGetBytesPerRowOfPlane(image, 1))
    }

    /// Integra un ARFrame con profundidad LiDAR. Devuelve bloques actualizados.
    @discardableResult
    func integrate(_ frame: ARFrame, minConfidence: ARConfidenceLevel = .medium) -> Int64 {
        esc_scanner_set_depth_offset(handle, Float(ScanSettings.shared.lidarOffset))
        return withLidar(frame, minConfidence) { fuse(lidar: $0, enhanced: nil, time: frame.timestamp) } ?? 0
    }

    private func withLidar(_ frame: ARFrame, _ minConfidence: ARConfidenceLevel, _ body: (UnsafePointer<EscDepthFrame>) -> Int64) -> Int64? {
        guard let depthData = frame.sceneDepth ?? frame.smoothedSceneDepth else { return nil }
        let depth = depthData.depthMap
        let image = frame.capturedImage
        let conf = depthData.confidenceMap

        CVPixelBufferLockBaseAddress(depth, .readOnly)
        CVPixelBufferLockBaseAddress(image, .readOnly)
        if let conf { CVPixelBufferLockBaseAddress(conf, .readOnly) }
        defer {
            CVPixelBufferUnlockBaseAddress(depth, .readOnly)
            CVPixelBufferUnlockBaseAddress(image, .readOnly)
            if let conf { CVPixelBufferUnlockBaseAddress(conf, .readOnly) }
        }

        let dw = CVPixelBufferGetWidth(depth), dh = CVPixelBufferGetHeight(depth)
        let iw = CVPixelBufferGetWidth(image), ih = CVPixelBufferGetHeight(image)
        let k = frame.camera.intrinsics.scaled(sx: Float(dw) / Float(iw), sy: Float(dh) / Float(ih))

        var f = EscDepthFrame()
        f.depth = CVPixelBufferGetBaseAddress(depth).map { UnsafePointer($0.assumingMemoryBound(to: Float.self)) }
        f.width = UInt32(dw)
        f.height = UInt32(dh)
        f.depth_stride = UInt32(CVPixelBufferGetBytesPerRow(depth))
        if let conf {
            f.confidence = CVPixelBufferGetBaseAddress(conf).map { UnsafePointer($0.assumingMemoryBound(to: UInt8.self)) }
            f.confidence_stride = UInt32(CVPixelBufferGetBytesPerRow(conf))
        }
        f.min_confidence = UInt8(minConfidence.rawValue)
        f.intrinsics = k
        Pose.setCamToWorld(&f, Pose.arkitToOpenCV(frame.camera.transform))

        setColor(&f, image)
        return withUnsafePointer(to: f, body)
    }

    /// Segundos por fotograma de 1008×756 al fusionar una pared a 1,5 m con vóxel de 5 mm. Bloqueante.
    static func benchmark(frames: Int = 5) -> Double? {
        guard let scanner = RustScanner(voxelSize: 0.005) else { return nil }
        let (w, h) = (1008, 756)
        return [Float](repeating: 1.5, count: w * h).withUnsafeBufferPointer { depth in
            var f = EscDepthFrame()
            f.depth = depth.baseAddress
            (f.width, f.height, f.depth_stride) = (UInt32(w), UInt32(h), UInt32(w * 4))
            f.intrinsics = EscIntrinsics(fx: 761, fy: 761, cx: 504, cy: 378)
            Pose.setCamToWorld(&f, matrix_identity_float4x4)
            esc_scanner_integrate(scanner.pointer, &f) // la primera reserva los bloques
            let t0 = CFAbsoluteTimeGetCurrent()
            for _ in 0..<frames { esc_scanner_integrate(scanner.pointer, &f) }
            return (CFAbsoluteTimeGetCurrent() - t0) / Double(frames)
        }
    }

    /// Lo escaneado hasta ahora cerca de `center`. Llamar en la cola de fusión.
    func preview(center: SIMD3<Float>, radius: Float, quality: Bool) -> ScanMesh? {
        esc_scanner_preview(handle, [center.x, center.y, center.z], radius, quality ? 1 : 0, 6000).map { ScanMesh(handle: $0) }
    }

    func extractMesh(minWeight: Float = 0.5, smoothIterations: UInt32 = 3) -> ScanMesh? {
        guard let raw = esc_scanner_extract_mesh(handle, minWeight, smoothIterations) else { return nil }
        // Motas sueltas de errores de borde. No subir el peso mínimo para esto: a 3 m cada foto pesa 9 veces
        // menos que a 1 m y desaparecerían las paredes.
        guard let clean = esc_mesh_remove_loose(raw, 0, 150, nil) else { return ScanMesh(handle: raw) }
        esc_mesh_free(raw)
        return ScanMesh(handle: clean)
    }
}

/// Malla devuelta por Rust. Los buffers viven mientras viva el objeto.
final class ScanMesh {
    let handle: OpaquePointer
    init(handle: OpaquePointer) { self.handle = handle }
    deinit { esc_mesh_free(handle) }

    var vertexCount: Int { Int(esc_mesh_vertex_count(handle)) }
    var triangleCount: Int { Int(esc_mesh_triangle_count(handle)) }
    var positions: UnsafeBufferPointer<Float> { .init(start: esc_mesh_positions(handle), count: vertexCount * 3) }
    var normals: UnsafeBufferPointer<Float> { .init(start: esc_mesh_normals(handle), count: vertexCount * 3) }
    var colors: UnsafeBufferPointer<UInt8> { .init(start: esc_mesh_colors(handle), count: vertexCount * 3) }
    var indices: UnsafeBufferPointer<UInt32> { .init(start: esc_mesh_indices(handle), count: triangleCount * 3) }

    enum Format: UInt32 {
        case meshPLY = 0, meshOBJ = 1, pointsPLY = 2, gaussianPLY = 3
        var ext: String { self == .meshOBJ ? "obj" : "ply" }
        var label: String {
            switch self {
            case .meshPLY: "Malla PLY"
            case .meshOBJ: "Malla OBJ"
            case .pointsPLY: "Nube de puntos PLY"
            case .gaussianPLY: "Gaussian Splat inicial (3DGS PLY)"
            }
        }
    }

    /// Caja envolvente tras aplicar `t` (para saber qué secciones pueden solapar).
    func bounds(_ t: simd_float4x4 = matrix_identity_float4x4) -> (SIMD3<Float>, SIMD3<Float>) {
        var lo = SIMD3<Float>(repeating: .infinity), hi = SIMD3<Float>(repeating: -.infinity)
        let p = positions
        for i in 0..<vertexCount {
            let q = t * SIMD4<Float>(p[3 * i], p[3 * i + 1], p[3 * i + 2], 1)
            lo = simd_min(lo, SIMD3(q.x, q.y, q.z))
            hi = simd_max(hi, SIMD3(q.x, q.y, q.z))
        }
        return (lo, hi)
    }

    func scaled(by k: Float) -> ScanMesh? {
        let p = positions.map { $0 * k }
        return esc_mesh_new(p, Array(colors), UInt32(vertexCount), Array(indices), UInt32(triangleCount)).map { ScanMesh(handle: $0) }
    }

    func distance(to q: SIMD3<Float>) -> Float {
        var best = Float.infinity
        let p = positions
        for i in 0..<vertexCount { best = min(best, simd_distance_squared(q, SIMD3(p[3 * i], p[3 * i + 1], p[3 * i + 2]))) }
        return best.squareRoot()
    }

    static func load(_ url: URL) -> ScanMesh? {
        url.path.withCString { esc_mesh_load($0) }.map { ScanMesh(handle: $0) }
    }

    /// Recorte con una caja girada `yaw` radianes en torno a la vertical.
    func cropped(center: SIMD3<Float>, half: SIMD3<Float>, yaw: Float, keepInside: Bool) -> ScanMesh? {
        esc_mesh_crop(handle, [center.x, center.y, center.z], [half.x, half.y, half.z], yaw, keepInside ? 1 : 0).map { ScanMesh(handle: $0) }
    }

    /// Sin los trozos sueltos menores que `fraction` del mayor, y cuántos se han quitado.
    func withoutLooseParts(fraction: Float) -> (ScanMesh, Int)? {
        var n: UInt32 = 0
        return esc_mesh_remove_loose(handle, fraction, 0, &n).map { (ScanMesh(handle: $0), Int(n)) }
    }

    /// Con esas caras planas en lugar de lo que hubiera ahí. nil si está vacía. Bloqueante.
    func placing(_ faces: [EscCara]) -> ScanMesh? {
        esc_caras_poner(handle, faces, UInt32(faces.count)).map { ScanMesh(handle: $0) }
    }

    /// Copia ligera: lo plano, plano, y con menos triángulos (entre 5 y 9 veces menos con el mismo error en
    /// pruebas/escaneo_virtual). `textured`: no conservar detalle por el color, que lo pondrán las fotos. Bloqueante.
    /// `elementsFixed`: ya se han corregido los objetos uno a uno; aplanar después no mejora y borra relieves recuperados.
    func lightened(textured: Bool, object: Bool, elementsFixed: Bool = false) -> ScanMesh? {
        // Con la profundidad IA el ruido es menor: tolerancia automática. Un relieve menor que ella se pierde.
        let planes = EscPlanosParams(tolerancia: ScanSettings.shared.aiDepth || object ? 0 : 0.006, angulo: 0, lado_minimo: 0)
        // En objetos, la versión que respeta lo curvo: la otra dejaba un balde con caras.
        // El borde de lo escaneado, sin flecos ni dientes. En objetos se comería algo de lo fino, y en mallas enormes tarda demasiado.
        let trimmed = object || triangleCount > 4_000_000 ? nil : esc_mesh_repasa_borde(handle, 0)
        defer { esc_mesh_free(trimmed) }
        let base = trimmed ?? handle
        let flat = elementsFixed ? nil : object ? esc_mesh_aplanar_objeto(base, planes, nil) : esc_mesh_aplanar(base, planes, nil)
        defer { esc_mesh_free(flat) }
        let options = EscLigeraParams(error_max: 0.001, color_max: textured ? -1 : 0, triangulos: 0, angulo_canto: textured ? 0 : 40)
        return esc_mesh_aligerar(flat ?? base, options).map { ScanMesh(handle: $0) }
    }

    /// Altura del suelo o de la base: la más repetida en la mitad baja de la malla, no el punto más bajo,
    /// que suele ser ruido.
    var baseHeight: Float {
        let (lo, hi) = bounds(), p = positions, bin: Float = 0.01
        guard vertexCount > 0 else { return 0 }
        var sum = [Float](repeating: 0, count: Int(max(hi.y - lo.y, 0) / 2 / bin) + 1), n = [Int](repeating: 0, count: sum.count)
        for i in 0..<vertexCount {
            let y = p[i * 3 + 1], k = Int((y - lo.y) / bin)
            if k < n.count { n[k] += 1; sum[k] += y }
        }
        let k = n.indices.max { n[$0] < n[$1] }!
        return n[k] > 0 ? sum[k] / Float(n[k]) : lo.y
    }

    /// Volumen entre la malla y el plano horizontal a la altura `base`.
    func volume(base: Float) -> EscVolume {
        var v = EscVolume()
        esc_mesh_volume(handle, base, &v)
        return v
    }

    /// Une mallas aplicando a cada una su transformación.
    static func merge(_ parts: [(ScanMesh, simd_float4x4)]) -> ScanMesh? {
        guard !parts.isEmpty else { return nil }
        let handles: [OpaquePointer?] = parts.map { $0.0.handle }
        var flat: [Float] = []
        for (_, t) in parts { withUnsafeBytes(of: t) { flat += $0.bindMemory(to: Float.self) } } // column-major
        let merged: OpaquePointer? = handles.withUnsafeBufferPointer { esc_mesh_merge($0.baseAddress, flat, UInt32(parts.count)) }
        guard let merged else { return nil }
        return ScanMesh(handle: merged)
    }

    func export(to url: URL, format: Format) throws {
        let r = url.path.withCString { esc_mesh_export(handle, $0, format.rawValue) }
        if r != 0 { throw CocoaError(.fileWriteUnknown) }
    }
}

enum Pose {
    /// ARKit: cámara con y arriba y z hacia atrás. OpenCV: y abajo, z hacia delante.
    static func arkitToOpenCV(_ t: simd_float4x4) -> simd_float4x4 {
        t * simd_float4x4(diagonal: SIMD4<Float>(1, -1, -1, 1))
    }

    static func setCamToWorld(_ f: inout EscDepthFrame, _ m: simd_float4x4) {
        withUnsafeMutableBytes(of: &f.cam_to_world) { dst in
            withUnsafeBytes(of: m) { src in dst.copyMemory(from: src) } // simd es column-major
        }
    }
}

extension simd_float3x3 {
    /// Intrínsecos de ARKit (columna 2 = cx, cy) reescalados.
    func scaled(sx: Float, sy: Float) -> EscIntrinsics {
        EscIntrinsics(fx: columns.0.x * sx, fy: columns.1.y * sy, cx: columns.2.x * sx, cy: columns.2.y * sy)
    }
}


/// ICP robusto del núcleo Rust (T · source ≈ target).
struct ICPResult {
    let transform: simd_float4x4
    let fitness: Float
    let rmse: Float
    let degenerate: Bool
    let information: [Double]   // 6x6 fila a fila, para el futuro grafo de poses

    static func align(source: ScanMesh, target: ScanMesh, initial: simd_float4x4, voxel: Float) -> ICPResult? {
        let opts = EscIcpOptions(voxel_size: max(voxel, 0.01), initial_max_distance: 0.3, max_iterations: 30, levels: 3)
        var out = EscIcpResult()
        var ini = initial
        let rc = withUnsafePointer(to: &ini) { ip in
            ip.withMemoryRebound(to: Float.self, capacity: 16) { ini16 in
                esc_icp_align(source.positions.baseAddress, UInt64(source.vertexCount),
                              target.positions.baseAddress, UInt64(target.vertexCount), ini16, opts, &out)
            }
        }
        guard rc == 0 else { return nil }
        var t = matrix_identity_float4x4
        withUnsafeMutableBytes(of: &t) { dst in withUnsafeBytes(of: out.transform) { dst.copyMemory(from: $0) } }
        let info = withUnsafeBytes(of: out.information) { Array($0.bindMemory(to: Double.self)) }
        return ICPResult(transform: t, fitness: out.fitness, rmse: out.rmse, degenerate: out.degenerate != 0, information: info)
    }
}
