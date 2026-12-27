import AVFoundation
import CoreImage

/// Extrae del vídeo los fotogramas más nítidos (uno por ventana temporal) para fotogrametría / splatting.
enum VideoFrameExtractor {
    struct Options {
        var framesPerSecond: Double = 3     // fotos objetivo por segundo de vídeo
        var candidatesPerWindow = 5         // se elige el más nítido de cada ventana
        var maxFrames = 240                // con más, un tramo entero puede quedar corrido sin que se note
    }

    static func extract(video: URL, to folder: URL, options: Options = .init(),
                        progress: @escaping (Double) -> Void) async throws -> Int {
        let asset = AVURLAsset(url: video)
        let duration = try await asset.load(.duration).seconds
        guard let track = try await asset.loadTracks(withMediaType: .video).first else { return 0 }
        let reader = try AVAssetReader(asset: asset)
        let output = AVAssetReaderTrackOutput(track: track, outputSettings: [
            kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange,
            kCVPixelBufferMetalCompatibilityKey as String: true,
        ])
        output.alwaysCopiesSampleData = false
        reader.add(output)
        reader.startReading()

        let transform = try await track.load(.preferredTransform)
        let meter = SharpnessMeter()
        let ci = CIContext()
        // Un vídeo largo, con las fotos algo más separadas antes que perder el final.
        let window = max(1.0 / options.framesPerSecond, duration / Double(options.maxFrames))
        let nominalFPS = Double(try await track.load(.nominalFrameRate))
        let stride = max(1, Int(nominalFPS * window) / options.candidatesPerWindow)

        var saved = 0, frameIndex = 0
        var windowStart = 0.0
        var best: (score: Double, buffer: CVPixelBuffer)?

        func flush() throws {
            guard let b = best else { return }
            var image = CIImage(cvPixelBuffer: b.buffer).transformed(by: transform)
            image = image.transformed(by: CGAffineTransform(translationX: -image.extent.minX, y: -image.extent.minY))
            let url = folder.appending(path: String(format: "%05d.jpg", saved))
            try ci.writeJPEGRepresentation(of: image, to: url, colorSpace: CGColorSpace(name: CGColorSpace.sRGB)!,
                options: [kCGImageDestinationLossyCompressionQuality as CIImageRepresentationOption: 0.92])
            saved += 1
            best = nil
        }

        while let sample = output.copyNextSampleBuffer(), saved < options.maxFrames {
            defer { frameIndex += 1 }
            let t = sample.presentationTimeStamp.seconds
            if t - windowStart >= window {
                try flush()
                windowStart = t
                progress(min(1, t / max(duration, 0.001)))
            }
            guard frameIndex % stride == 0, let pb = sample.imageBuffer else { continue }
            let s = meter?.score(pb) ?? 1
            if s > (best?.score ?? -1) { best = (s, pb) }
        }
        try flush()
        reader.cancelReading()
        progress(1)
        return saved
    }
}
