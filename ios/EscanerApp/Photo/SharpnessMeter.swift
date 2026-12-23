import CoreVideo
import Metal

/// Mide la nitidez (varianza del Laplaciano) de un fotograma en GPU con Metal.
final class SharpnessMeter {
    private let device: MTLDevice
    private let queue: MTLCommandQueue
    private let pipeline: MTLComputePipelineState
    private var cache: CVMetalTextureCache?
    private let sums: MTLBuffer

    init?() {
        guard let d = MTLCreateSystemDefaultDevice(), let q = d.makeCommandQueue(),
              let lib = d.makeDefaultLibrary(), let fn = lib.makeFunction(name: "laplacian_variance"),
              let p = try? d.makeComputePipelineState(function: fn),
              let b = d.makeBuffer(length: 8, options: .storageModeShared) else { return nil }
        device = d; queue = q; pipeline = p; sums = b
        CVMetalTextureCacheCreate(nil, nil, d, nil, &cache)
    }

    /// `pixelBuffer` en formato YCbCr bi-planar (se usa el plano de luminancia) u 8 bits mono.
    func score(_ pixelBuffer: CVPixelBuffer) -> Double {
        guard let cache else { return 0 }
        let w = CVPixelBufferGetWidthOfPlane(pixelBuffer, 0), h = CVPixelBufferGetHeightOfPlane(pixelBuffer, 0)
        var cvTex: CVMetalTexture?
        CVMetalTextureCacheCreateTextureFromImage(nil, cache, pixelBuffer, nil, .r8Unorm, w, h, 0, &cvTex)
        guard let cvTex, let tex = CVMetalTextureGetTexture(cvTex),
              let cmd = queue.makeCommandBuffer(), let enc = cmd.makeComputeCommandEncoder() else { return 0 }
        memset(sums.contents(), 0, 8)
        enc.setComputePipelineState(pipeline)
        enc.setTexture(tex, index: 0)
        enc.setBuffer(sums, offset: 0, index: 0)
        let tg = MTLSize(width: 16, height: 16, depth: 1)
        // Rejilla uniforme (grupos completos de 256) para que la reducción en árbol sea correcta.
        enc.dispatchThreadgroups(MTLSize(width: (w + 15) / 16, height: (h + 15) / 16, depth: 1), threadsPerThreadgroup: tg)
        enc.endEncoding()
        cmd.commit()
        cmd.waitUntilCompleted()
        let p = sums.contents().bindMemory(to: Float.self, capacity: 2)
        let n = Double((w - 2) * (h - 2))
        let mean = Double(p[0]) / n
        let meanSq = Double(p[1]) / n
        return meanSq - mean * mean
    }
}
