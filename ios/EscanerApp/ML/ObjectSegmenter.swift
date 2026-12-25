import CoreGraphics
import CoreImage
import CoreML
import EscanerCore
import Foundation
import ImageIO
import simd
import UniformTypeIdentifiers

/// Aísla un objeto elegido con un toque: Rust lo separa de su apoyo en 3D y lo proyecta en cada foto;
/// MobileSAM (Neural Engine) recorta su silueta exacta. Las máscaras van a `dataset/masks/`.
/// Modelo: ml/mobilesam/convert_coreml.py (IoU 0,998 con el original).
enum ObjectSegmenter {
    static let modelName = "MobileSAM_PuntoCaja"
    static var isAvailable: Bool { Bundle.main.url(forResource: modelName, withExtension: "mlmodelc") != nil }
    private static let size = 1024

    enum Failure: LocalizedError {
        case noModel, noScan, notAnObject, noPhotos
        var errorDescription: String? {
            switch self {
            case .noModel: "El modelo MobileSAM no está incluido en esta compilación (ml/build_models.sh)."
            case .noScan: "No se encuentra el volumen del escaneo (tsdf.bin)."
            case .notAnObject: "Ese punto no pertenece a un objeto suelto. Toca la parte superior del objeto."
            case .noPhotos: "El objeto no se ve en ninguna foto."
            }
        }
    }

    /// Submalla del objeto tocado (para previsualizarlo antes de recortar).
    static func object(in mesh: ScanMesh, tap: SIMD3<Double>, voxel: Float) throws -> ScanMesh {
        let t = [Float(tap.x), Float(tap.y), Float(tap.z)]
        guard let h = esc_object_segment(mesh.handle, t, voxel, 1.5) else { throw Failure.notAnObject }
        return ScanMesh(handle: h)
    }

    /// El objeto tocado, bien separado de lo que toca: MobileSAM lo recorta en las fotos y ellas votan sobre la malla.
    ///
    /// Dos pasadas. En la primera solo se le da el punto tocado: con una caja que abarca dos objetos juntos devuelve los dos (en un balde
    /// pegado a una caja, el 98 % de la caja). Con lo votado ya hay una caja justa para la segunda, que acierta en las fotos
    /// simuladas el 98 %. `exclude`: toques en «esto no». Bloqueante.
    static func voted(in mesh: ScanMesh, tap: SIMD3<Float>, exclude: [SIMD3<Float>], scan: RustScanner, dataset: URL,
                      progress: @escaping (Double) -> Void) throws -> ScanMesh {
        guard let url = Bundle.main.url(forResource: modelName, withExtension: "mlmodelc") else { throw Failure.noModel }
        let config = MLModelConfiguration()
        config.computeUnits = .cpuAndNeuralEngine
        let model = try MLModel(contentsOf: url, configuration: config)
        let ci = CIContext(options: [.cacheIntermediates: false])
        /// Dónde cae en cada foto un trozo de malla.
        func prompts(_ m: ScanMesh) -> [EscPhotoPrompt] {
            var out = [EscPhotoPrompt](repeating: EscPhotoPrompt(), count: 2000)
            let n = dataset.path.withCString { esc_object_prompts(m.handle, scan.pointer, $0, &out, UInt32(out.count)) }
            return Array(out.prefix(max(0, min(Int(n), out.count))))
        }
        func patch(_ p: SIMD3<Float>) -> ScanMesh? { mesh.cropped(center: p, half: SIMD3(repeating: 0.03), yaw: 0, keepInside: true) }
        /// Por foto, el punto de cada «esto no» que se ve; MobileSAM admite uno.
        let no = exclude.compactMap(patch).map(prompts)

        func pass(_ list: [EscPhotoPrompt], box: Bool, from start: Double) throws -> ScanMesh? {
            let masks = FileManager.default.temporaryDirectory.appending(path: "recorte-\(UUID().uuidString)", directoryHint: .isDirectory)
            try FileManager.default.createDirectory(at: masks, withIntermediateDirectories: true)
            defer { try? FileManager.default.removeItem(at: masks) }
            // Bastan unas cuantas, repartidas por todo el recorrido.
            let seen = list.indices.filter { list[$0].visible != 0 }
            let step = max(1, Double(seen.count) / 32)
            let chosen = stride(from: 0, to: Double(seen.count), by: step).map { seen[Int($0)] }
            for (k, i) in chosen.enumerated() {
                try autoreleasepool {
                    let p = list[i]
                    let name = withUnsafeBytes(of: p.name) { String(cString: $0.bindMemory(to: CChar.self).baseAddress!) }
                    let s = Float(size) / Float(max(p.width, p.height))
                    let not = no.lazy.compactMap { $0.indices.contains(i) && $0[i].visible != 0 ? $0[i].point : nil }.first
                    if let logits = try predict(model, ci, dataset.appending(path: "images/\(name)"), p, s, box: box, not: not) {
                        // La máscara sale a 256×256 con relleno: solo la parte de la foto.
                        let (w, h) = (max(1, Int(Float(p.width) * s) / 4), max(1, Int(Float(p.height) * s) / 4))
                        var mask = [UInt8](repeating: 0, count: w * h)
                        for y in 0..<h { for x in 0..<w where logits[y * 256 + x] > 0 { mask[y * w + x] = 255 } }
                        try write(mask, w, h, to: masks.appending(path: (name as NSString).deletingPathExtension + ".png"))
                    }
                }
                progress(start + 0.5 * Double(k + 1) / Double(chosen.count))
            }
            let not = exclude.flatMap { [$0.x, $0.y, $0.z] }
            return dataset.path.withCString { d in masks.path.withCString { m in
                esc_object_cut(mesh.handle, scan.pointer, [tap.x, tap.y, tap.z], d, m, not, UInt32(exclude.count), nil, nil, nil)
            } }.map { ScanMesh(handle: $0) }
        }
        guard let seed = patch(tap) else { throw Failure.notAnObject }
        guard let first = try pass(prompts(seed), box: false, from: 0) else { throw Failure.noPhotos }
        return try pass(prompts(first), box: true, from: 0.5) ?? first
    }

    /// Sin fotos: por la forma. Si está pegado a una pared, el recorte por planos.
    static func byShape(in mesh: ScanMesh, tap: SIMD3<Float>, voxel: Float) -> ScanMesh? {
        if let m = try? object(in: mesh, tap: SIMD3<Double>(tap), voxel: voxel) { return m }
        guard let r = esc_recorte_new(mesh.handle) else { return nil }
        defer { esc_recorte_free(r) }
        return esc_recorte_aproximado(r, [tap.x, tap.y, tap.z]).map { ScanMesh(handle: $0) }
    }

    /// Bloqueante: llamar fuera del hilo principal. Devuelve en cuántas fotos se ve el objeto.
    static func generateMasks(object: ScanMesh, scan: RustScanner, dataset: URL, progress: (Double) -> Void) throws -> Int {
        guard let url = Bundle.main.url(forResource: modelName, withExtension: "mlmodelc") else { throw Failure.noModel }
        let config = MLModelConfiguration()
        config.computeUnits = .cpuAndNeuralEngine
        let model = try MLModel(contentsOf: url, configuration: config)
        var prompts = [EscPhotoPrompt](repeating: EscPhotoPrompt(), count: 2000)
        let total = dataset.path.withCString { esc_object_prompts(object.handle, scan.pointer, $0, &prompts, UInt32(prompts.count)) }
        guard total > 0 else { throw Failure.noPhotos }
        prompts = Array(prompts.prefix(Int(total)))
        let masks = dataset.appending(path: "masks", directoryHint: .isDirectory)
        try? FileManager.default.removeItem(at: masks)
        try FileManager.default.createDirectory(at: masks, withIntermediateDirectories: true)
        let ci = CIContext(options: [.cacheIntermediates: false])
        var made = 0
        for (i, p) in prompts.enumerated() {
            try autoreleasepool {
                let name = withUnsafeBytes(of: p.name) { String(cString: $0.bindMemory(to: CChar.self).baseAddress!) }
                let s = Float(size) / Float(max(p.width, p.height))
                let (w, h) = (Int((Float(p.width) * s).rounded()), Int((Float(p.height) * s).rounded()))
                // Sin objeto a la vista: máscara negra, la foto no cuenta en el entrenamiento.
                var mask = [UInt8](repeating: 0, count: w * h)
                if p.visible != 0, let logits = try predict(model, ci, dataset.appending(path: "images/\(name)"), p, s) {
                    upsample(logits, to: &mask, w, h)
                    made += 1
                }
                let file = (name as NSString).deletingPathExtension + ".png"
                try write(mask, w, h, to: masks.appending(path: file))
            }
            progress(Double(i + 1) / Double(prompts.count))
        }
        guard made > 0 else { throw Failure.noPhotos }
        return made
    }

    /// La foto donde mejor se ve el objeto, con el fondo transparente (para el servidor 3D).
    static func bestCutout(object: ScanMesh, scan: RustScanner, dataset: URL) throws -> Data {
        guard let url = Bundle.main.url(forResource: modelName, withExtension: "mlmodelc") else { throw Failure.noModel }
        let model = try MLModel(contentsOf: url)
        var prompts = [EscPhotoPrompt](repeating: EscPhotoPrompt(), count: 2000)
        let total = dataset.path.withCString { esc_object_prompts(object.handle, scan.pointer, $0, &prompts, UInt32(prompts.count)) }
        // Grande en la imagen y sin tocar los bordes (objeto entero).
        func score(_ p: EscPhotoPrompt) -> Float {
            guard p.visible != 0 else { return -1 }
            let whole = p.min.0 > 5 && p.min.1 > 5 && p.max.0 < Float(p.width) - 6 && p.max.1 < Float(p.height) - 6
            return (p.max.0 - p.min.0) * (p.max.1 - p.min.1) * (whole ? 1 : 0.2)
        }
        guard total > 0, let p = prompts.prefix(Int(total)).max(by: { score($0) < score($1) }), p.visible != 0 else { throw Failure.noPhotos }
        let name = withUnsafeBytes(of: p.name) { String(cString: $0.bindMemory(to: CChar.self).baseAddress!) }
        let file = dataset.appending(path: "images/\(name)")
        let ci = CIContext()
        let s = Float(size) / Float(max(p.width, p.height))
        let (w, h) = (Int((Float(p.width) * s).rounded()), Int((Float(p.height) * s).rounded()))
        guard let logits = try predict(model, ci, file, p, s), let photo = CIImage(contentsOf: file) else { throw Failure.noPhotos }
        var mask = [UInt8](repeating: 0, count: w * h)
        upsample(logits, to: &mask, w, h)
        let tmp = FileManager.default.temporaryDirectory.appending(path: "mascara-\(UUID().uuidString).png")
        defer { try? FileManager.default.removeItem(at: tmp) }
        try write(mask, w, h, to: tmp)
        guard let m = CIImage(contentsOf: tmp) else { throw Failure.noPhotos }
        let small = photo.transformed(by: CGAffineTransform(scaleX: CGFloat(w) / photo.extent.width, y: CGFloat(h) / photo.extent.height))
        let cut = small.applyingFilter("CIBlendWithMask", parameters: [kCIInputMaskImageKey: m])
        guard let png = ci.pngRepresentation(of: cut.cropped(to: m.extent), format: .RGBA8, colorSpace: CGColorSpace(name: CGColorSpace.sRGB)!)
        else { throw CocoaError(.fileWriteUnknown) }
        return png
    }

    private static func predict(_ model: MLModel, _ ci: CIContext, _ url: URL, _ p: EscPhotoPrompt, _ s: Float,
                                box: Bool = true, not: (Float, Float)? = nil) throws -> [Float]? {
        guard let photo = CIImage(contentsOf: url) else { return nil }
        var buffer: CVPixelBuffer?
        CVPixelBufferCreate(nil, size, size, kCVPixelFormatType_32BGRA, [kCVPixelBufferIOSurfacePropertiesKey: [:]] as CFDictionary, &buffer)
        guard let buffer else { return nil }
        // Foto arriba a la izquierda y relleno negro (Core Image tiene el origen abajo).
        let scale = CGFloat(size) / max(photo.extent.width, photo.extent.height)
        let fitted = photo.transformed(by: CGAffineTransform(scaleX: scale, y: scale))
        let placed = fitted.transformed(by: CGAffineTransform(translationX: 0, y: CGFloat(size) - fitted.extent.height))
        let canvas = CGRect(x: 0, y: 0, width: size, height: size)
        ci.render(placed.composited(over: CIImage(color: .black).cropped(to: canvas)), to: buffer, bounds: canvas,
                  colorSpace: CGColorSpace(name: CGColorSpace.sRGB))
        // Punto del objeto, esquinas de su caja y punto que no es del objeto; `use` dice cuáles cuentan.
        let coords = try MLMultiArray(shape: [1, 4, 2], dataType: .float32)
        let (nx, ny): (Float, Float) = not ?? (0, 0)
        let values: [Float] = [p.point.0, p.point.1, p.min.0, p.min.1, p.max.0, p.max.1, nx, ny]
        for (k, v) in values.enumerated() { coords[k] = NSNumber(value: v * s) }
        let use = try MLMultiArray(shape: [1, 4], dataType: .float32)
        let active: [Float] = [1, box ? 1 : 0, box ? 1 : 0, not == nil ? 0 : 1]
        for (k, v) in active.enumerated() { use[k] = NSNumber(value: v) }
        let input = try MLDictionaryFeatureProvider(dictionary: [
            "image": MLFeatureValue(pixelBuffer: buffer), "coords": MLFeatureValue(multiArray: coords), "use": MLFeatureValue(multiArray: use),
        ])
        let out = try model.prediction(from: input)
        guard let m = out.featureValue(for: "mask")?.multiArrayValue, let q = out.featureValue(for: "quality")?.multiArrayValue,
              q[0].floatValue > 0.5 else { return nil }
        let row = m.strides[2].intValue
        var flat = [Float](repeating: 0, count: 256 * 256)
        if m.dataType == .float16 {
            m.withUnsafeBufferPointer(ofType: Float16.self) { b in
                for y in 0..<256 { for x in 0..<256 { flat[y * 256 + x] = Float(b[y * row + x]) } }
            }
        } else {
            m.withUnsafeBufferPointer(ofType: Float.self) { b in
                for y in 0..<256 { for x in 0..<256 { flat[y * 256 + x] = b[y * row + x] } }
            }
        }
        return flat
    }

    /// Bilineal sobre los logits y umbral en 0: borde más fino que ampliar la máscara binaria.
    private static func upsample(_ l: [Float], to mask: inout [UInt8], _ w: Int, _ h: Int) {
        let r = 256 / Float(size)
        l.withUnsafeBufferPointer { l in
            for y in 0..<h {
                let fy = max(0, (Float(y) + 0.5) * r - 0.5), y0 = min(Int(fy), 254), ty = min(fy - Float(y0), 1)
                for x in 0..<w {
                    let fx = max(0, (Float(x) + 0.5) * r - 0.5), x0 = min(Int(fx), 254), tx = min(fx - Float(x0), 1)
                    let k = y0 * 256 + x0
                    let a = l[k] * (1 - tx) + l[k + 1] * tx, b = l[k + 256] * (1 - tx) + l[k + 257] * tx
                    if a * (1 - ty) + b * ty > 0 { mask[y * w + x] = 255 }
                }
            }
        }
    }

    private static func write(_ mask: [UInt8], _ w: Int, _ h: Int, to url: URL) throws {
        guard let provider = CGDataProvider(data: Data(mask) as CFData),
              let image = CGImage(width: w, height: h, bitsPerComponent: 8, bitsPerPixel: 8, bytesPerRow: w,
                                  space: CGColorSpaceCreateDeviceGray(), bitmapInfo: [], provider: provider, decode: nil,
                                  shouldInterpolate: false, intent: .defaultIntent),
              let dst = CGImageDestinationCreateWithURL(url as CFURL, UTType.png.identifier as CFString, 1, nil)
        else { throw CocoaError(.fileWriteUnknown) }
        CGImageDestinationAddImage(dst, image, nil)
        if !CGImageDestinationFinalize(dst) { throw CocoaError(.fileWriteUnknown) }
    }
}
