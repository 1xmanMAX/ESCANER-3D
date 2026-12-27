import CoreImage
import CoreML
import ImageIO
import simd
import UIKit
import UniformTypeIdentifiers
import Vision

/// Recorte fino de la foto principal de una foto 3D, con BiRefNet_lite (MIT; conversión a Core ML de miracle2k, MIT). Deja la mitad de borde mal que Vision, y
/// mejor el pelo. Tarda unos segundos y gasta más de 1 GB: por eso, solo una foto.
enum FineCutout {
    private static let side = 1024
    private static var modelURL: URL? { Bundle.main.url(forResource: "Recorte", withExtension: "mlmodelc") }

    /// La foto del centro del arco, de las que tienen la figura recortada (o de todas, si no hay ninguna), y su número. Cambia su máscara por otra más fina si puede.
    /// Bloqueante. nil = que elija el núcleo.
    static func refine(dataset: URL) -> Int32? {
        guard let photos = KeyframeRecorder.read(dataset) else { return nil }
        let masks = dataset.appending(path: "masks")
        func mask(_ i: Int) -> URL { masks.appending(path: (photos[i].name as NSString).deletingPathExtension + ".png") }
        let cut = photos.indices.filter { FileManager.default.fileExists(atPath: mask($0).path) }
        // Sin recorte de Vision hacen falta todas las máscaras: las saca el núcleo por la distancia.
        guard !cut.isEmpty else { return nil }
        let place = { (i: Int) in SIMD3(photos[i].camToWorld.columns.3.x, photos[i].camToWorld.columns.3.y, photos[i].camToWorld.columns.3.z) }
        let middle = cut.map(place).reduce(.zero, +) / Float(cut.count)
        guard let best = cut.min(by: { simd_distance(place($0), middle) < simd_distance(place($1), middle) }) else { return nil }
        // El modelo pide 1,4 GB. Si no caben, vale el recorte de Vision.
        if let url = modelURL, os_proc_available_memory() > 2_200_000_000 {
            autoreleasepool {
                guard let new = try? alpha(url, dataset.appending(path: "images/" + photos[best].name), photos[best].camToWorld), let a = shape(new), let b = shape(mask(best)) else { return }
                // Si recorta otra cosa (algo que destaca más), se queda el de Vision.
                let both = zip(a, b).filter { $0 && $1 }.count, any = zip(a, b).filter { $0 || $1 }.count
                if both * 2 > any { write(new, mask(best)) }
            }
        }
        return Int32(best)
    }

    /// ¿Hay una persona? Se mira en la foto del medio. Bloqueante.
    static func isPerson(dataset: URL, photo: Int32?) -> Bool {
        guard let photos = KeyframeRecorder.read(dataset) else { return false }
        let k = photos[min(photos.count - 1, max(0, Int(photo ?? Int32(photos.count / 2))))]
        let request = VNDetectHumanRectanglesRequest()
        request.upperBodyOnly = true
        try? VNImageRequestHandler(url: dataset.appending(path: "images/" + k.name), orientation: turn(k.camToWorld)).perform([request])
        return (request.results ?? []).contains { $0.confidence > 0.5 && $0.boundingBox.width * $0.boundingBox.height > 0.03 }
    }

    /// Cómo hay que girar la foto del sensor, que sale tumbada, para ver la escena de pie.
    private static func turn(_ pose: simd_float4x4) -> CGImagePropertyOrientation {
        let right = pose.columns.0.y, down = pose.columns.1.y
        return abs(right) > abs(down) ? (right < 0 ? .right : .left) : (down < 0 ? .up : .down)
    }

    /// Transparencia de la foto entera, en un cuadrado y con los ejes de la foto guardada.
    private static func alpha(_ model: URL, _ file: URL, _ pose: simd_float4x4) throws -> [UInt8] {
        let turn = Self.turn(pose)
        guard let raw = CIImage(contentsOf: file) else { throw CocoaError(.fileReadCorruptFile) }
        let photo = raw.oriented(turn), n = side
        var buffer: CVPixelBuffer?
        CVPixelBufferCreate(nil, n, n, kCVPixelFormatType_32BGRA, [kCVPixelBufferIOSurfacePropertiesKey: [:]] as CFDictionary, &buffer)
        guard let buffer else { throw CocoaError(.featureUnsupported) }
        let fit = photo.transformed(by: CGAffineTransform(translationX: -photo.extent.minX, y: -photo.extent.minY)).transformed(by: CGAffineTransform(scaleX: CGFloat(n) / photo.extent.width, y: CGFloat(n) / photo.extent.height))
        CIContext(options: [.cacheIntermediates: false]).render(fit, to: buffer, bounds: CGRect(x: 0, y: 0, width: n, height: n), colorSpace: CGColorSpace(name: CGColorSpace.sRGB))
        let config = MLModelConfiguration()
        config.computeUnits = .cpuOnly // la GPU y el Neural Engine están sin medir, y a otros les cerraba la app por memoria
        let net = try MLModel(contentsOf: model, configuration: config)
        let out = try net.prediction(from: MLDictionaryFeatureProvider(dictionary: ["image": MLFeatureValue(pixelBuffer: buffer)]))
        guard let a = out.featureValue(for: "alpha")?.multiArrayValue, a.count == n * n, a.dataType == .float32 else { throw CocoaError(.coderInvalidValue) }
        let row = a.strides[a.strides.count - 2].intValue, step = a.strides[a.strides.count - 1].intValue
        var mask = [UInt8](repeating: 0, count: n * n)
        a.withUnsafeBufferPointer(ofType: Float.self) { p in
            for y in 0..<n {
                for x in 0..<n {
                    let (u, v) = switch turn { case .right: (n - 1 - y, x); case .left: (y, n - 1 - x); case .down: (n - 1 - x, n - 1 - y); default: (x, y) }
                    mask[y * n + x] = UInt8(max(0, min(255, p[v * row + u * step] * 255 + 0.5)))
                }
            }
        }
        return mask
    }

    private static func picture(_ m: [UInt8]) -> CGImage? {
        guard let data = CGDataProvider(data: Data(m) as CFData) else { return nil }
        return CGImage(width: side, height: side, bitsPerComponent: 8, bitsPerPixel: 8, bytesPerRow: side, space: CGColorSpaceCreateDeviceGray(), bitmapInfo: [], provider: data, decode: nil, shouldInterpolate: true, intent: .defaultIntent)
    }

    /// En 128×128, dónde hay figura.
    private static func shape(_ image: CGImage?) -> [Bool]? {
        guard let image, let c = CGContext(data: nil, width: 128, height: 128, bitsPerComponent: 8, bytesPerRow: 128, space: CGColorSpaceCreateDeviceGray(), bitmapInfo: 0) else { return nil }
        c.draw(image, in: CGRect(x: 0, y: 0, width: 128, height: 128))
        guard let p = c.data?.assumingMemoryBound(to: UInt8.self) else { return nil }
        return (0..<128 * 128).map { p[$0] > 127 }
    }
    private static func shape(_ m: [UInt8]) -> [Bool]? { shape(picture(m)) }
    private static func shape(_ url: URL) -> [Bool]? { shape(UIImage(contentsOfFile: url.path)?.cgImage) }

    private static func write(_ m: [UInt8], _ url: URL) {
        guard let image = picture(m), let out = CGImageDestinationCreateWithURL(url as CFURL, UTType.png.identifier as CFString, 1, nil) else { return }
        CGImageDestinationAddImage(out, image, nil)
        CGImageDestinationFinalize(out)
    }
}
