import CoreImage
import CoreML
import EscanerCore
import Foundation
import simd

/// Reconoce qué hay en las fotos (pantalla, portátil, libro, taza…), reparte la malla entre esos objetos y corrige cada uno según la forma
/// que suele tener, solo donde las medidas lo apoyan. Modelo: ml/elementos (RF-DETR-Seg); núcleo: core/src/elementos.rs.
@MainActor @Observable final class ElementCorrector {
    nonisolated static let modelName = "Elementos"
    nonisolated static var modelURL: URL? { Bundle.main.url(forResource: modelName, withExtension: "mlmodelc") }

    struct Found: Identifiable, Sendable {
        let id: Int
        let name: String
        let state: UInt32
        let moved: Float
        /// Superficie deducida, no medida (cm²).
        let filled: Float
        var text: String {
            switch Int(state) {
            case ESC_ELEMENTO_CORREGIDO: String(format: "corregido, %.1f mm de media", moved) + (filled > 1 ? String(format: "; completados %.0f cm² sin medir", filled) : "")
            case ESC_ELEMENTO_OTRA_FORMA: "sin tocar: las medidas dicen que tiene otra forma"
            case ESC_ELEMENTO_POCOS_DATOS: "sin tocar: faltan medidas"
            case ESC_ELEMENTO_DUDOSO: "sin tocar: no está claro qué es"
            default: "sin tocar"
            }
        }
    }

    private(set) var progress: Double?
    private(set) var note = ""
    private(set) var found: [Found] = []
    /// Pantallas y tapas que han quedado planas, para ponerlas en la malla hecha con las fotos.
    @ObservationIgnored private(set) var faces: [EscCara] = []
    private var stop: Stop?

    private final class Stop: @unchecked Sendable { var now = false }

    func cancel() { stop?.now = true }

    /// nil si no ha corregido nada. No cambia nada en disco.
    func correct(_ mesh: ScanMesh, folder: URL) async -> ScanMesh? {
        guard progress == nil else { return nil }
        let stop = Stop()
        self.stop = stop
        (progress, note, found, faces) = (0, "", [], [])
        let report: @Sendable (Double) -> Void = { v in Task { @MainActor [weak self] in if self?.progress != nil { self?.progress = v } } }
        let (fixed, list, message, flat) = await Task.detached(priority: .userInitiated) { Self.run(mesh, folder.appending(path: "dataset"), stop, report) }.value
        (progress, note, found, faces) = (nil, message, list, flat)
        // Medido con cinco monitores reales: desde lejos el LiDAR falla sobre la pantalla y ni reconociéndola sale plana.
        if !message.isEmpty, !ScanFolder(url: folder).isObject, list.contains(where: { $0.name == "Pantalla" || $0.name == "Portátil" }) {
            note += " Para que una pantalla salga plana, escanéala aparte con «Escanear un objeto», a menos de 1,5 m."
        }
        return fixed
    }

    private nonisolated static func run(_ mesh: ScanMesh, _ dataset: URL, _ stop: Stop, _ report: (Double) -> Void) -> (ScanMesh?, [Found], String, [EscCara]) {
        guard let url = modelURL else { return (nil, [], "El modelo no está incluido en esta compilación.", []) }
        Diagnostics.aiRunning(true)
        Diagnostics.note("reconocer objetos: cargando")
        defer { Diagnostics.aiRunning(false) }
        let config = MLModelConfiguration()
        config.computeUnits = .cpuAndGPU
        guard let model = try? MLModel(contentsOf: url, configuration: config),
              let side = model.modelDescription.inputDescriptionsByName["image"]?.imageConstraint?.pixelsWide,
              let elements = esc_elementos_new(mesh.handle) else { return (nil, [], "No se ha podido cargar el modelo.", []) }
        defer { esc_elementos_free(elements) }
        let all = ((try? FileManager.default.contentsOfDirectory(at: dataset.appending(path: "images"), includingPropertiesForKeys: nil)) ?? [])
            .filter { $0.pathExtension == "jpg" }.sorted { $0.lastPathComponent < $1.lastPathComponent }
        // Repartidas por todo el recorrido: con más no se decide mejor.
        let step = max(1, Double(all.count) / 48)
        let photos = stride(from: 0, to: Double(all.count), by: step).map { all[Int($0)] }
        let ci = CIContext(options: [.cacheIntermediates: false])
        var buffer: CVPixelBuffer?
        let attributes = [kCVPixelBufferIOSurfacePropertiesKey: [:] as CFDictionary] as CFDictionary
        guard CVPixelBufferCreate(nil, side, side, kCVPixelFormatType_32BGRA, attributes, &buffer) == kCVReturnSuccess, let buffer else { return (nil, [], "Falta memoria.", []) }
        let turns = Dictionary((KeyframeRecorder.read(dataset) ?? []).map { ($0.name, turn($0.camToWorld)) }, uniquingKeysWith: { a, _ in a })
        for (k, photo) in photos.enumerated() {
            if stop.now { return (nil, [], "", []) }
            autoreleasepool { look(at: photo, turns[photo.lastPathComponent] ?? 0, model, ci, buffer, side, elements, dataset) }
            report(Double(k + 1) / Double(photos.count) * 0.9)
        }
        let n = esc_elementos_resolver(elements)
        let out = esc_elementos_corregir(elements)
        let list = (0..<n).compactMap { i -> Found? in
            var info = EscElementoInfo()
            guard esc_elementos_info(elements, i, &info) == 0 else { return nil }
            return Found(id: Int(i), name: names[info.clase] ?? "Objeto", state: info.estado, moved: info.movido_mm, filled: info.relleno_cm2)
        }
        guard let out else { return (nil, list, "No se ha podido corregir.", []) }
        let fixed = ScanMesh(handle: out)
        let done = list.filter { $0.state == UInt32(ESC_ELEMENTO_CORREGIDO) }.count
        if done == 0 { return (nil, list, n == 0 ? "No he reconocido ningún objeto en las fotos." : "He reconocido \(n) objetos, pero no he corregido ninguno.", []) }
        var faces = [EscCara](repeating: EscCara(), count: 32)
        let m = Int(esc_elementos_caras(elements, &faces, UInt32(faces.count)))
        return (fixed, list, "Corregidos \(done) de \(n) objetos.", Array(faces.prefix(max(0, min(m, faces.count)))))
    }

    /// Cuartos de vuelta en sentido horario que hay que dar a la foto para verla derecha: con el iPhone en vertical, la del sensor sale tumbada.
    nonisolated static func turn(_ camToWorld: simd_float4x4) -> Int {
        let up = camToWorld.inverse * SIMD4<Float>(0, 1, 0, 0) // en la cámara de OpenCV, y va hacia abajo
        guard simd_length(SIMD2(up.x, up.y)) > 0.3 else { return 0 } // mirando casi recto hacia abajo no hay «arriba»
        if abs(up.x) <= abs(up.y) { return up.y <= 0 ? 0 : 2 }
        return up.x < 0 ? 1 : 3
    }

    private nonisolated static func look(at photo: URL, _ turn: Int, _ model: MLModel, _ ci: CIContext, _ buffer: CVPixelBuffer, _ side: Int, _ elements: OpaquePointer, _ dataset: URL) {
        guard let raw = CIImage(contentsOf: photo) else { return }
        let turned = raw.oriented([.up, .right, .down, .left][turn])
        let image = turned.transformed(by: CGAffineTransform(translationX: -turned.extent.minX, y: -turned.extent.minY))
        // La foto entera, estirada a un cuadrado: así se entrenó.
        ci.render(image.transformed(by: CGAffineTransform(scaleX: CGFloat(side) / image.extent.width, y: CGFloat(side) / image.extent.height)), to: buffer)
        guard let input = try? MLDictionaryFeatureProvider(dictionary: ["image": MLFeatureValue(pixelBuffer: buffer)]), let r = try? model.prediction(from: input),
              let scores = r.featureValue(for: "scores")?.multiArrayValue, let labels = r.featureValue(for: "labels")?.multiArrayValue,
              let masks = r.featureValue(for: "masks")?.multiArrayValue, masks.shape.count == 3 else { return }
        let (h, w) = (masks.shape[1].intValue, masks.shape[2].intValue)
        var logits = [Float](repeating: 0, count: w * h)
        for i in 0..<scores.count {
            let score = scores[i].floatValue
            guard score > 0.3 else { continue }
            // El Neural Engine puede devolver filas con relleno: respetar los strides.
            let (s0, s1, s2) = (masks.strides[0].intValue, masks.strides[1].intValue, masks.strides[2].intValue)
            if masks.dataType == .float16 {
                masks.withUnsafeBufferPointer(ofType: Float16.self) { b in for y in 0..<h { for x in 0..<w { logits[y * w + x] = Float(b[i * s0 + y * s1 + x * s2]) } } }
            } else {
                masks.withUnsafeBufferPointer(ofType: Float.self) { b in for y in 0..<h { for x in 0..<w { logits[y * w + x] = b[i * s0 + y * s1 + x * s2] } } }
            }
            let mask = straighten(logits, w, h, turn)
            _ = dataset.path.withCString { d in photo.lastPathComponent.withCString { esc_elementos_mascara(elements, d, $0, labels[i].uint32Value, score, mask, UInt32(w), UInt32(h)) } }
        }
    }

    /// La máscara de la foto girada, de vuelta a la foto original (las dos ocupan la foto entera, estirada).
    private nonisolated static func straighten(_ m: [Float], _ w: Int, _ h: Int, _ turn: Int) -> [Float] {
        guard turn != 0 else { return m }
        var out = m
        for y in 0..<h {
            for x in 0..<w {
                let (u, v) = ((Float(x) + 0.5) / Float(w), (Float(y) + 0.5) / Float(h))
                let (a, b) = turn == 1 ? (1 - v, u) : turn == 2 ? (1 - u, 1 - v) : (v, 1 - u)
                out[y * w + x] = m[min(h - 1, Int(b * Float(h))) * w + min(w - 1, Int(a * Float(w)))]
            }
        }
        return out
    }

    /// Clases de COCO que salen en una casa.
    private nonisolated static let names: [UInt32: String] = [
        1: "Persona", 17: "Gato", 18: "Perro", 27: "Mochila", 28: "Paraguas", 31: "Bolso", 33: "Maleta", 37: "Pelota", 44: "Botella", 46: "Copa", 47: "Taza",
        48: "Tenedor", 49: "Cuchillo", 50: "Cuchara", 51: "Cuenco", 52: "Plátano", 53: "Manzana", 55: "Naranja", 62: "Silla", 63: "Sofá", 64: "Planta", 65: "Cama",
        67: "Mesa", 70: "Inodoro", 72: "Pantalla", 73: "Portátil", 74: "Ratón", 75: "Mando", 76: "Teclado", 77: "Móvil", 78: "Microondas", 79: "Horno", 81: "Fregadero",
        82: "Nevera", 84: "Libro", 85: "Reloj", 86: "Jarrón", 87: "Tijeras", 88: "Peluche",
    ]
}
