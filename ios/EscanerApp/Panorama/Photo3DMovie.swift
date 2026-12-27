import AVFoundation
import SceneKit

/// Vídeo de una foto 3D balanceándose, para enviarla a quien no tenga la app.
enum Photo3DMovie {
    static func make(_ folder: URL) async -> URL? {
        guard let device = MTLCreateSystemDefaultDevice(), let stage = PhotoStages.open(folder) else { return nil }
        let size = CGSize(width: 1080, height: 1440), fps: Int32 = 30, frames = 150
        let url = folder.appending(path: "foto3d.mp4")
        try? FileManager.default.removeItem(at: url)
        let renderer = SCNRenderer(device: device, options: nil)
        renderer.usesReverseZ = true
        renderer.scene = stage.scene
        renderer.pointOfView = stage.camera
        guard let writer = try? AVAssetWriter(outputURL: url, fileType: .mp4) else { return nil }
        let input = AVAssetWriterInput(mediaType: .video, outputSettings: [AVVideoCodecKey: AVVideoCodecType.h264, AVVideoWidthKey: Int(size.width), AVVideoHeightKey: Int(size.height)])
        let attributes: [String: Any] = [kCVPixelBufferPixelFormatTypeKey as String: Int(kCVPixelFormatType_32BGRA), kCVPixelBufferWidthKey as String: Int(size.width),
                                         kCVPixelBufferHeightKey as String: Int(size.height)]
        let adaptor = AVAssetWriterInputPixelBufferAdaptor(assetWriterInput: input, sourcePixelBufferAttributes: attributes)
        writer.add(input)
        guard writer.startWriting() else { return nil }
        writer.startSession(atSourceTime: .zero)
        for i in 0..<frames {
            while !input.isReadyForMoreMediaData {
                if writer.status != .writing { return nil }
                try? await Task.sleep(for: .milliseconds(5))
            }
            // Un ocho tumbado: empieza y acaba en el centro, y se puede repetir sin salto.
            let t = Float(i) / Float(frames) * 2 * .pi
            stage.look(0.95 * sin(t), 0.45 * sin(2 * t), 1 - 0.06 * (1 - cos(t)))
            let ok = autoreleasepool { () -> Bool in
                let image = renderer.snapshot(atTime: 0, with: size, antialiasingMode: .multisampling4X)
                guard let cg = image.cgImage, let pool = adaptor.pixelBufferPool else { return false }
                var buffer: CVPixelBuffer?
                CVPixelBufferPoolCreatePixelBuffer(nil, pool, &buffer)
                guard let buffer else { return false }
                CVPixelBufferLockBaseAddress(buffer, [])
                defer { CVPixelBufferUnlockBaseAddress(buffer, []) }
                guard let context = CGContext(data: CVPixelBufferGetBaseAddress(buffer), width: Int(size.width), height: Int(size.height), bitsPerComponent: 8,
                                              bytesPerRow: CVPixelBufferGetBytesPerRow(buffer), space: CGColorSpaceCreateDeviceRGB(),
                                              bitmapInfo: CGImageAlphaInfo.premultipliedFirst.rawValue | CGBitmapInfo.byteOrder32Little.rawValue) else { return false }
                context.draw(cg, in: CGRect(origin: .zero, size: size))
                return adaptor.append(buffer, withPresentationTime: CMTime(value: CMTimeValue(i), timescale: fps))
            }
            if !ok { writer.cancelWriting(); return nil }
        }
        input.markAsFinished()
        await writer.finishWriting()
        return writer.status == .completed ? url : nil
    }
}
