import ARKit
import CoreImage
import CoreML
import EscanerCore

/// Profundidad métrica a 1008x756 a partir de foto + LiDAR 256x192, en el Neural Engine.
///
/// Usa EscDepth (ml/escdepth), nuestro modelo, si está incluido en la app; si no, PromptDA (CVPR 2025,
/// ml/promptda; fp16 frente a fp32: 0,21 mm de error medio). EscDepth aún no está entrenado.
final class DepthEnhancer {
    struct Output {
        let depth: [Float]       // metros, fila a fila
        let width: Int, height: Int
        /// 0 baja, 1 media, 2 alta por píxel.
        var confidence: [UInt8]?
    }

    enum Kind: String, CaseIterable {
        case escDepth = "EscDepth_756x1008"
        case promptDA = "PromptDA_S_756x1008"
        case promptDAObjects = "PromptDA_Objetos_756x1008"
        var url: URL? { Bundle.main.url(forResource: rawValue, withExtension: "mlmodelc") }
        var title: String {
            switch self {
            case .escDepth: "EscDepth"
            case .promptDA: "PromptDA (espacios)"
            case .promptDAObjects: "PromptDA (objetos)"
            }
        }
    }

    let kind: Kind
    let width = 1008, height = 756
    private let model: MLModel
    private let ci = CIContext(options: [.cacheIntermediates: false])
    private var pool: CVPixelBufferPool?
    private let prompt: MLMultiArray
    /// El modelo se comparte entre pantallas y solo tiene un búfer de entrada.
    private let lock = NSLock()
    /// Segundos que tardó en cargarse y en la última foto (para enseñarlos).
    let loadSeconds: Double
    private(set) var lastSeconds = 0.0
    /// Predicciones hechas; se apuntan las primeras.
    private var count = 0

    /// Qué modelo toca para ese detalle, según el ajuste; nil si no hay ninguno en la app.
    static func kind(voxelSize: Float) -> Kind? {
        let pda: [Kind] = ScanSettings.shared.aiModel.isForObjects(voxelSize: voxelSize) ? [.promptDAObjects, .promptDA] : [.promptDA, .promptDAObjects]
        return ([.escDepth] + pda).first { $0.url != nil }
    }

    @MainActor private static var loading: (key: String, task: Task<DepthEnhancer?, Never>)?

    /// Carga el modelo una sola vez y fuera del hilo principal. La primera vez Core ML lo prepara para el chip y puede
    /// tardar bastante: nunca esperar por él para abrir la cámara.
    @MainActor static func shared(voxelSize: Float) -> Task<DepthEnhancer?, Never>? {
        guard let kind = kind(voxelSize: voxelSize) else { return nil }
        let units = ScanSettings.shared.aiUnits, key = "\(kind.rawValue)-\(units.rawValue)"
        if let loading, loading.key == key { return loading.task }
        let task = Task.detached(priority: .userInitiated) { DepthEnhancer(kind: kind, units: units.coreML) }
        loading = (key, task)
        return task
    }

    /// Bloqueante (carga el modelo): no llamar desde el hilo principal; usar `shared`.
    init?(kind: Kind, units: MLComputeUnits) {
        let t0 = CFAbsoluteTimeGetCurrent()
        guard let url = kind.url else { return nil }
        Diagnostics.aiRunning(true)
        defer { Diagnostics.aiRunning(false) }
        Diagnostics.note("cargando \(kind.rawValue), procesador \(units.rawValue)")
        let cfg = MLModelConfiguration()
        cfg.computeUnits = units
        guard let m = try? MLModel(contentsOf: url, configuration: cfg),
              let p = try? MLMultiArray(shape: [1, kind == .escDepth ? 5 : 1, 192, 256], dataType: .float32) else { return nil }
        loadSeconds = CFAbsoluteTimeGetCurrent() - t0
        self.kind = kind
        model = m
        prompt = p
        let attrs: [String: Any] = [
            kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_32BGRA,
            kCVPixelBufferWidthKey as String: width, kCVPixelBufferHeightKey as String: height,
            kCVPixelBufferIOSurfacePropertiesKey as String: [:],
        ]
        CVPixelBufferPoolCreate(nil, nil, attrs as CFDictionary, &pool)
        Diagnostics.note("cargada")
    }

    /// `aligned`: false da la profundidad tal cual sale de la red, para comprobarla.
    /// `scene`: el escaneo hasta ahora; EscDepth lo usa como guía. Llamar desde la cola de fusión.
    func enhance(_ frame: ARFrame, scene: RustScanner? = nil, aligned: Bool = true) -> Output? {
        lock.lock()
        defer { lock.unlock() }
        let t0 = CFAbsoluteTimeGetCurrent()
        Diagnostics.aiRunning(true)
        count += 1
        let noted = count <= 5 || count % 100 == 0
        if noted { Diagnostics.note("foto \(count): empieza") }
        defer {
            lastSeconds = CFAbsoluteTimeGetCurrent() - t0
            Diagnostics.aiRunning(false)
            if noted { Diagnostics.note(String(format: "foto %d: hecha en %.0f ms", count, lastSeconds * 1000)) }
        }
        guard let depthData = frame.sceneDepth ?? frame.smoothedSceneDepth, let rgb = photo(frame) else { return nil }
        let depth = depthData.depthMap
        guard CVPixelBufferGetWidth(depth) == 256, CVPixelBufferGetHeight(depth) == 192 else { return nil }

        // 1) Entrada LiDAR (Rust).
        var lo: Float = 0, hi: Float = 0
        CVPixelBufferLockBaseAddress(depth, .readOnly)
        let conf = depthData.confidenceMap
        if let conf { CVPixelBufferLockBaseAddress(conf, .readOnly) }
        let depthPointer = CVPixelBufferGetBaseAddress(depth)?.assumingMemoryBound(to: Float.self)
        let confPointer = conf.flatMap { CVPixelBufferGetBaseAddress($0)?.assumingMemoryBound(to: UInt8.self) }
        let depthRow = UInt32(CVPixelBufferGetBytesPerRow(depth))
        let confRow = conf.map { UInt32(CVPixelBufferGetBytesPerRow($0)) } ?? 0
        let input = prompt.dataPointer.assumingMemoryBound(to: Float.self)
        let ok: Int32
        switch kind {
        case .promptDA, .promptDAObjects:
            ok = esc_prompt_prepare(depthPointer, 256, 192, depthRow, confPointer, confRow, 1, input, &lo, &hi)
        case .escDepth:
            let size = frame.camera.imageResolution
            let k = frame.camera.intrinsics.scaled(sx: 256 / Float(size.width), sy: 192 / Float(size.height))
            let pose = Pose.arkitToOpenCV((scene?.correction ?? matrix_identity_float4x4) * frame.camera.transform).columnMajor
            ok = esc_escdepth_prepare(depthPointer, 256, 192, depthRow, confPointer, confRow, scene?.pointer, k, pose, input, &lo)
        }
        if let conf { CVPixelBufferUnlockBaseAddress(conf, .readOnly) }
        CVPixelBufferUnlockBaseAddress(depth, .readOnly)
        guard ok == 0 else { return nil }

        // 2) Inferencia y paso a metros.
        guard let features = try? MLDictionaryFeatureProvider(dictionary: [
            "image": MLFeatureValue(pixelBuffer: rgb), "prompt": MLFeatureValue(multiArray: prompt),
        ]), let result = try? model.prediction(from: features) else { return nil }
        switch kind {
        case .promptDA, .promptDAObjects:
            guard var d = plane(result, "depth") else { return nil }
            let scale = hi - lo
            for i in d.indices { d[i] = d[i] * scale + lo }
            // La red contesta siempre: quitar lo que el LiDAR no respalda (cielo, fondo fuera de alcance).
            CVPixelBufferLockBaseAddress(depth, .readOnly)
            if let conf { CVPixelBufferLockBaseAddress(conf, .readOnly) }
            _ = esc_depth_reject_unsupported(&d, UInt32(width), UInt32(height), depthPointer, 256, 192, depthRow, confPointer, confRow, 1, 1)
            if aligned, ScanSettings.shared.aiFollowsLidar {
                _ = esc_depth_align(&d, UInt32(width), UInt32(height), depthPointer, 256, 192, depthRow, confPointer, confRow,
                                    Float(ScanSettings.shared.lidarOffset))
            }
            // La confianza del LiDAR, ampliada: donde el sensor mide mal, la red también acierta menos.
            var sure: [UInt8]?
            if let confPointer {
                var big = [UInt8](repeating: 0, count: width * height)
                for y in 0..<height {
                    let row = confPointer + y * 192 / height * Int(confRow)
                    for x in 0..<width { big[y * width + x] = row[x * 256 / width] }
                }
                sure = big
            }
            if let conf { CVPixelBufferUnlockBaseAddress(conf, .readOnly) }
            CVPixelBufferUnlockBaseAddress(depth, .readOnly)
            return Output(depth: d, width: width, height: height, confidence: sure)
        case .escDepth:
            guard var d = plane(result, "log_depth"), let c = plane(result, "confidence") else { return nil }
            for i in d.indices { d[i] = exp(d[i] + lo) }
            // La confianza es exp(−50 · error relativo): 0,6 ≈ 1 % de error; 0,2 ≈ 3 %.
            return Output(depth: d, width: width, height: height, confidence: c.map { $0 > 0.6 ? 2 : $0 > 0.2 ? 1 : 0 })
        }
    }

    /// La red sobre una foto ya guardada, con la entrada y la salida normalizadas (relieve.h). Bloqueante, sin la cámara en marcha.
    func complete(photo url: URL, prompt input: UnsafePointer<Float>, into out: UnsafeMutablePointer<Float>) -> Bool {
        guard kind != .escDepth else { return false }
        lock.lock()
        defer { lock.unlock() }
        Diagnostics.aiRunning(true)
        count += 1
        if count <= 5 || count % 20 == 0 { Diagnostics.note("foto guardada \(count)") }
        defer { Diagnostics.aiRunning(false) }
        return autoreleasepool {
            guard let image = CIImage(contentsOf: url), let rgb = scaled(image) else { return false }
            memcpy(prompt.dataPointer, input, 256 * 192 * MemoryLayout<Float>.size)
            guard let features = try? MLDictionaryFeatureProvider(dictionary: [
                "image": MLFeatureValue(pixelBuffer: rgb), "prompt": MLFeatureValue(multiArray: prompt),
            ]), let result = try? model.prediction(from: features), let d = plane(result, "depth") else { return false }
            d.withUnsafeBufferPointer { out.update(from: $0.baseAddress!, count: width * height) }
            return true
        }
    }

    /// Segundos de una inferencia con entradas vacías, ya en caliente (prueba de velocidad). Bloqueante.
    func benchmark(runs: Int = 5) -> Double? {
        lock.lock()
        defer { lock.unlock() }
        guard let pool else { return nil }
        Diagnostics.aiRunning(true)
        Diagnostics.note("prueba de velocidad: empieza")
        defer {
            Diagnostics.aiRunning(false)
            Diagnostics.note("prueba de velocidad: hecha")
        }
        var out: CVPixelBuffer?
        CVPixelBufferPoolCreatePixelBuffer(nil, pool, &out)
        guard let rgb = out, let features = try? MLDictionaryFeatureProvider(dictionary: [
            "image": MLFeatureValue(pixelBuffer: rgb), "prompt": MLFeatureValue(multiArray: prompt),
        ]), (try? model.prediction(from: features)) != nil else { return nil }
        let t0 = CFAbsoluteTimeGetCurrent()
        for _ in 0..<runs { _ = try? model.prediction(from: features) }
        return (CFAbsoluteTimeGetCurrent() - t0) / Double(runs)
    }

    /// Foto a 1008x756 BGRA, con la misma orientación del sensor que la profundidad.
    private func photo(_ frame: ARFrame) -> CVPixelBuffer? { scaled(CIImage(cvPixelBuffer: frame.capturedImage)) }

    private func scaled(_ src: CIImage) -> CVPixelBuffer? {
        guard let pool else { return nil }
        var out: CVPixelBuffer?
        CVPixelBufferPoolCreatePixelBuffer(nil, pool, &out)
        guard let rgb = out else { return nil }
        let sx = CGFloat(width) / src.extent.width, sy = CGFloat(height) / src.extent.height
        ci.render(src.transformed(by: CGAffineTransform(scaleX: sx, y: sy)), to: rgb)
        return rgb
    }

    /// Salida (1, 1, alto, ancho). El Neural Engine puede devolver filas con relleno: respetar los strides.
    private func plane(_ result: MLFeatureProvider, _ name: String) -> [Float]? {
        guard let arr = result.featureValue(for: name)?.multiArrayValue else { return nil }
        var out = [Float](repeating: 0, count: width * height)
        let row = arr.strides[2].intValue, w = width, h = height
        switch arr.dataType {
        case .float16:
            arr.withUnsafeBufferPointer(ofType: Float16.self) { b in
                for y in 0..<h { for x in 0..<w { out[y * w + x] = Float(b[y * row + x]) } }
            }
        default:
            arr.withUnsafeBufferPointer(ofType: Float.self) { b in
                for y in 0..<h { for x in 0..<w { out[y * w + x] = b[y * row + x] } }
            }
        }
        return out
    }
}
