import CoreImage
import CoreML
import EscanerCore
import Foundation
import os

/// Depth Anything 3 en Core ML: mira varias fotos a la vez y da su profundidad (ml/da3, core/src/multivista.rs). Con la cámara cerrada.
///
/// Son tres modelos. «Fotos» se pasa una vez por foto y sirve para todos los grupos; «Vistas8» relaciona 8 fotos con sus posiciones; «Cabeza» saca
/// la profundidad de cada una.
final class MultiviewNetwork {
    enum Size: String, CaseIterable {
        case large = "DA3-LARGE", base = "DA3-BASE"
        fileprivate func url(_ part: String) -> URL? { Bundle.main.url(forResource: "\(rawValue)_\(part)_8b", withExtension: "mlmodelc") }
        var isAvailable: Bool {
            guard #available(iOS 18, *) else { return false }
            return ["Fotos", "Vistas8", "Cabeza"].allSatisfy { url($0) != nil }
        }
    }

    static let window = 8, width = 504, height = 378

    /// La mayor que esté en la app y quepa ahora mismo.
    static func best() -> Size? {
        let free = os_proc_available_memory()
        return Size.allCases.first { $0.isAvailable && ($0 == .base || free > 3_500_000_000) }
    }

    let size: Size
    /// Los tres modelos en una de sus dos formas: la foto tiene que llegar derecha a la red, y con el iPhone en vertical es más alta que ancha.
    private struct Shape {
        let photos, views, head: MLModel
        let width, height: Int
        let buffer: CVPixelBuffer
    }

    private var shapes: [Bool: Shape] = [:]
    private let ci = CIContext(options: [.cacheIntermediates: false])
    /// Vectores de cada foto, por su número.
    private var known: [UInt32: MLMultiArray] = [:]

    /// La elegida en los ajustes si cabe; si no, la mayor que quepa. Bloqueante.
    static func load() -> MultiviewNetwork? {
        guard let size = ScanSettings.shared.multiviewBase && Size.base.isAvailable ? .base : best() else { return nil }
        Diagnostics.aiRunning(true)
        defer { Diagnostics.aiRunning(false) }
        Diagnostics.note("cargando \(size.rawValue)")
        return MultiviewNetwork(size) ?? (size == .large ? MultiviewNetwork(.base) : nil)
    }

    /// Bloqueante: la primera vez Core ML los prepara para el chip.
    init?(_ size: Size) {
        self.size = size
        guard shape(upright: true) != nil else { return nil } // lo más habitual; la apaisada, si hace falta
    }

    private func shape(upright: Bool) -> Shape? {
        if let s = shapes[upright] { return s }
        guard #available(iOS 18, *) else { return nil }
        shapes = [:] // nunca las dos a la vez en memoria
        let config = MLModelConfiguration()
        config.computeUnits = .cpuAndGPU
        config.functionName = upright ? "vertical" : "apaisada"
        let (w, h) = upright ? (Self.height, Self.width) : (Self.width, Self.height)
        var buffer: CVPixelBuffer?
        CVPixelBufferCreate(nil, w, h, kCVPixelFormatType_32BGRA, [kCVPixelBufferIOSurfacePropertiesKey: [:] as CFDictionary] as CFDictionary, &buffer)
        guard let a = size.url("Fotos"), let b = size.url("Vistas8"), let c = size.url("Cabeza"), let buffer,
              let photos = try? MLModel(contentsOf: a, configuration: config), let views = try? MLModel(contentsOf: b, configuration: config),
              let head = try? MLModel(contentsOf: c, configuration: config) else { return nil }
        let s = Shape(photos: photos, views: views, head: head, width: w, height: h, buffer: buffer)
        shapes[upright] = s
        return s
    }

    private final class Run {
        let network: MultiviewNetwork
        let progress: (Double) -> Bool
        init(_ n: MultiviewNetwork, _ p: @escaping (Double) -> Bool) { (network, progress) = (n, p) }
    }

    /// Malla nueva desde las fotos de `dataset`, con las poses ya alineadas. `guide`: malla del escaneo, para las medidas; nil = solo fotos. Bloqueante.
    /// Sin malla: el mensaje dice por qué, o va vacío si se ha cancelado.
    func reconstruct(dataset: String, guide: ScanMesh?, progress: @escaping (Double) -> Bool) -> (ScanMesh?, String) {
        Diagnostics.aiRunning(true)
        defer {
            Diagnostics.aiRunning(false)
            known = [:]
        }
        let run = Run(self, progress)
        var out: OpaquePointer?, info = EscMvInforme(), error = [CChar](repeating: 0, count: 512)
        let code = withExtendedLifetime((run, guide)) {
            dataset.withCString {
                esc_multivista($0, guide?.handle, 0, UInt32(Self.window), { files, ids, n, turn, poses, depth, confidence, cameras, user in
                    let r = Unmanaged<Run>.fromOpaque(user!).takeUnretainedValue()
                    guard let files, let ids, let poses, let depth, let confidence, let cameras else { return 0 }
                    let urls = (0..<Int(n)).compactMap { files[$0].map { URL(fileURLWithPath: String(cString: $0)) } }
                    return r.network.run(urls, ids: Array(UnsafeBufferPointer(start: ids, count: Int(n))), turn: Int(turn), poses: poses, depth: depth, confidence: confidence, cameras: cameras) ? 1 : 0
                }, { v, user in Unmanaged<Run>.fromOpaque(user!).takeUnretainedValue().progress(Double(v)) ? 1 : 0 },
                Unmanaged.passUnretained(run).toOpaque(), &out, &info, &error, error.count)
            }
        }
        if code == 1 { return (nil, "") }
        guard code == 0, let out else { return (nil, "No se ha podido: \(String(cString: error))") }
        let agree = String(format: "%.1f → %.1f mm por metro", info.desacuerdo_antes * 1000, info.desacuerdo_despues * 1000)
        return (ScanMesh(handle: out), "IA \(size == .large ? "grande" : "mediana"): \(info.fotos) fotos en \(info.ventanas) grupos, desacuerdo \(agree),")
    }

    /// Un grupo. `turn`: cuartos de vuelta en sentido horario para ver las fotos derechas. `poses`: 8×9. Salidas seguidas, foto a foto, con la foto ya
    /// girada: 8×alto×ancho y `cameras` 8×9.
    func run(_ files: [URL], ids: [UInt32], turn: Int, poses: UnsafePointer<Float>, depth: UnsafeMutablePointer<Float>, confidence: UnsafeMutablePointer<Float>,
             cameras: UnsafeMutablePointer<Float>) -> Bool {
        guard files.count == Self.window, ids.count == Self.window, let net = shape(upright: turn % 2 == 1) else { return false }
        do {
            for (file, id) in zip(files, ids) where known[id] == nil { known[id] = try autoreleasepool { try vectors(file, turn, net) } }
            let features = try autoreleasepool { () throws -> MLFeatureProvider in
                guard let first = known[ids[0]] else { throw CocoaError(.featureUnsupported) }
                let (t, c) = (first.shape[1].intValue, first.shape[2].intValue)
                let all = try MLMultiArray(shape: [Self.window as NSNumber, t as NSNumber, c as NSNumber], dataType: .float16)
                all.withUnsafeMutableBytes { out, strides in
                    for (i, id) in ids.enumerated() {
                        guard let one = known[id] else { continue }
                        one.withUnsafeBytes { src in
                            for y in 0..<t {
                                memcpy(out.baseAddress! + (i * strides[0] + y * strides[1]) * 2, src.baseAddress! + y * one.strides[1].intValue * 2, c * 2)
                            }
                        }
                    }
                }
                let p = try MLMultiArray(shape: [Self.window as NSNumber, 9], dataType: .float16)
                for i in 0..<Self.window * 9 { p[[i / 9, i % 9] as [NSNumber]] = NSNumber(value: poses[i]) }
                return try net.views.prediction(from: MLDictionaryFeatureProvider(dictionary: ["vectores": all, "poses": p]))
            }
            guard let cams = features.featureValue(for: "camaras")?.multiArrayValue else { return false }
            Self.copy(cams, rows: Self.window, columns: 9, slice: nil, to: cameras)
            let n = net.width * net.height
            for i in 0..<Self.window {
                let ok = try autoreleasepool { () throws -> Bool in
                    var input: [String: MLMultiArray] = [:]
                    for k in 0..<4 {
                        guard let f = features.featureValue(for: "rasgos\(k)")?.multiArrayValue else { return false }
                        input["rasgos\(k)"] = try Self.part(f, i)
                    }
                    let out = try net.head.prediction(from: MLDictionaryFeatureProvider(dictionary: input))
                    guard let d = out.featureValue(for: "profundidad")?.multiArrayValue, let c = out.featureValue(for: "confianza")?.multiArrayValue else { return false }
                    Self.copy(d, rows: net.height, columns: net.width, slice: 0, to: depth + i * n)
                    Self.copy(c, rows: net.height, columns: net.width, slice: 0, to: confidence + i * n)
                    return true
                }
                if !ok { return false }
            }
            return true
        } catch {
            Diagnostics.note("red multivista: \(error.localizedDescription)")
            return false
        }
    }

    private func vectors(_ file: URL, _ turn: Int, _ net: Shape) throws -> MLMultiArray {
        guard let raw = CIImage(contentsOf: file) else { throw CocoaError(.fileReadCorruptFile) }
        let turned = raw.oriented([.up, .right, .down, .left][turn % 4])
        let image = turned.transformed(by: CGAffineTransform(translationX: -turned.extent.minX, y: -turned.extent.minY))
        ci.render(image.transformed(by: CGAffineTransform(scaleX: CGFloat(net.width) / image.extent.width, y: CGFloat(net.height) / image.extent.height)), to: net.buffer)
        guard let v = try net.photos.prediction(from: MLDictionaryFeatureProvider(dictionary: ["foto": MLFeatureValue(pixelBuffer: net.buffer)])).featureValue(for: "vectores")?.multiArrayValue,
              v.dataType == .float16, v.shape.count == 3 else { throw CocoaError(.featureUnsupported) }
        return v
    }

    /// Foto `i` de un resultado N×filas×columnas, como 1×filas×columnas.
    private static func part(_ a: MLMultiArray, _ i: Int) throws -> MLMultiArray {
        let (t, c) = (a.shape[1].intValue, a.shape[2].intValue), out = try MLMultiArray(shape: [1, a.shape[1], a.shape[2]], dataType: .float16)
        let (s0, s1) = (a.strides[0].intValue, a.strides[1].intValue)
        a.withUnsafeBytes { src in
            out.withUnsafeMutableBytes { dst, strides in
                for y in 0..<t { memcpy(dst.baseAddress! + y * strides[1] * 2, src.baseAddress! + (i * s0 + y * s1) * 2, c * 2) }
            }
        }
        return out
    }

    /// A Float, respetando el relleno de filas que pueda poner Core ML. `slice`: hay una primera dimensión delante.
    private static func copy(_ a: MLMultiArray, rows: Int, columns: Int, slice: Int?, to out: UnsafeMutablePointer<Float>) {
        let s = a.strides.map(\.intValue), base = slice.map { $0 * s[0] } ?? 0, row = s[s.count - 2]
        if a.dataType == .float16 {
            a.withUnsafeBufferPointer(ofType: Float16.self) { b in for y in 0..<rows { for x in 0..<columns { out[y * columns + x] = Float(b[base + y * row + x]) } } }
        } else {
            a.withUnsafeBufferPointer(ofType: Float.self) { b in for y in 0..<rows { for x in 0..<columns { out[y * columns + x] = b[base + y * row + x] } } }
        }
    }
}
