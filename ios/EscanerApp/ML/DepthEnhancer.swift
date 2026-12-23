import ARKit
import CoreImage
import CoreML
import EscanerCore

/// PromptDA (Prompt Depth Anything, CVPR 2025) en el Neural Engine: foto + LiDAR 256x192 →
/// profundidad métrica a 1008x756. Modelo convertido y verificado con ml/promptda/convert_coreml.py
/// (fp16 vs fp32: 0,21 mm de error medio).
final class DepthEnhancer {
    struct Output {
        let depth: [Float]       // metros, fila a fila
        let width: Int, height: Int
    }

    static let modelName = "PromptDA_S_756x1008"
    let width = 1008, height = 756
    private let model: MLModel
    private let ci = CIContext(options: [.cacheIntermediates: false])
    private var pool: CVPixelBufferPool?
    private let prompt: MLMultiArray

    init?() {
        guard let url = Bundle.main.url(forResource: Self.modelName, withExtension: "mlmodelc") else { return nil }
        let cfg = MLModelConfiguration()
        cfg.computeUnits = .cpuAndNeuralEngine
        guard let m = try? MLModel(contentsOf: url, configuration: cfg),
              let p = try? MLMultiArray(shape: [1, 1, 192, 256], dataType: .float32) else { return nil }
        model = m
        prompt = p
        let attrs: [String: Any] = [
            kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_32BGRA,
            kCVPixelBufferWidthKey as String: width, kCVPixelBufferHeightKey as String: height,
            kCVPixelBufferIOSurfacePropertiesKey as String: [:],
        ]
        CVPixelBufferPoolCreate(nil, nil, attrs as CFDictionary, &pool)
    }

    func enhance(_ frame: ARFrame) -> Output? {
        guard let depthData = frame.sceneDepth ?? frame.smoothedSceneDepth, let pool else { return nil }
        let depth = depthData.depthMap
        guard CVPixelBufferGetWidth(depth) == 256, CVPixelBufferGetHeight(depth) == 192 else { return nil }

        // 1) Prompt: relleno de huecos + min/max de píxeles válidos (Rust).
        var lo: Float = 0, hi: Float = 0
        CVPixelBufferLockBaseAddress(depth, .readOnly)
        let conf = depthData.confidenceMap
        if let conf { CVPixelBufferLockBaseAddress(conf, .readOnly) }
        let ok = esc_prompt_prepare(
            CVPixelBufferGetBaseAddress(depth)?.assumingMemoryBound(to: Float.self), 256, 192,
            UInt32(CVPixelBufferGetBytesPerRow(depth)),
            conf.flatMap { CVPixelBufferGetBaseAddress($0)?.assumingMemoryBound(to: UInt8.self) },
            conf.map { UInt32(CVPixelBufferGetBytesPerRow($0)) } ?? 0, 1,
            prompt.dataPointer.assumingMemoryBound(to: Float.self), &lo, &hi)
        if let conf { CVPixelBufferUnlockBaseAddress(conf, .readOnly) }
        CVPixelBufferUnlockBaseAddress(depth, .readOnly)
        guard ok == 0 else { return nil }

        // 2) Foto a 1008x756 BGRA (misma orientación del sensor que la profundidad).
        var out: CVPixelBuffer?
        CVPixelBufferPoolCreatePixelBuffer(nil, pool, &out)
        guard let rgb = out else { return nil }
        let src = CIImage(cvPixelBuffer: frame.capturedImage)
        let sx = CGFloat(width) / src.extent.width, sy = CGFloat(height) / src.extent.height
        ci.render(src.transformed(by: CGAffineTransform(scaleX: sx, y: sy)), to: rgb)

        // 3) Inferencia y desnormalización.
        guard let input = try? MLDictionaryFeatureProvider(dictionary: [
            "image": MLFeatureValue(pixelBuffer: rgb), "prompt": MLFeatureValue(multiArray: prompt),
        ]), let result = try? model.prediction(from: input),
              let arr = result.featureValue(for: "depth")?.multiArrayValue else { return nil }
        var meters = [Float](repeating: 0, count: width * height)
        let scale = hi - lo
        // El Neural Engine puede devolver filas con relleno: respetar los strides reales.
        let rowStride = arr.strides[2].intValue
        let w = width, h = height
        switch arr.dataType {
        case .float16:
            arr.withUnsafeBufferPointer(ofType: Float16.self) { b in
                for y in 0..<h { for x in 0..<w { meters[y * w + x] = Float(b[y * rowStride + x]) * scale + lo } }
            }
        default:
            arr.withUnsafeBufferPointer(ofType: Float.self) { b in
                for y in 0..<h { for x in 0..<w { meters[y * w + x] = b[y * rowStride + x] * scale + lo } }
            }
        }
        return Output(depth: meters, width: width, height: height)
    }
}
