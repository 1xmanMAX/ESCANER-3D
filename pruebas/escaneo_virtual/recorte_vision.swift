// Pasa los recortes de Vision por unas fotos:  swiftc -O recorte_vision.swift -o rv && ./rv entrada/ salida/
// Escribe salida/<foto>_{persona,instancias,objeto}.pgm y con el tamaño que da Vision; imprime los milisegundos.
import AppKit
import Vision

let ent = URL(fileURLWithPath: CommandLine.arguments[1]), sal = URL(fileURLWithPath: CommandLine.arguments[2])
/// Los valores tal como salen de Vision (8 bits o Float32), en PGM: sin pasar por Core Image, que puede cambiar la escala de grises.
func guarda(_ b: CVPixelBuffer, _ n: String) throws {
    CVPixelBufferLockBaseAddress(b, .readOnly); defer { CVPixelBufferUnlockBaseAddress(b, .readOnly) }
    let w = CVPixelBufferGetWidth(b), h = CVPixelBufferGetHeight(b), paso = CVPixelBufferGetBytesPerRow(b), p = CVPixelBufferGetBaseAddress(b)!, f = CVPixelBufferGetPixelFormatType(b)
    var o = Data("P5\n\(w) \(h)\n255\n".utf8)
    for y in 0..<h {
        if f == kCVPixelFormatType_OneComponent8 { o.append(Data(bytes: p + y * paso, count: w)) }
        else if f == kCVPixelFormatType_OneComponent32Float { let q = (p + y * paso).assumingMemoryBound(to: Float.self); o.append(contentsOf: (0..<w).map { UInt8(max(0, min(1, q[$0])) * 255 + 0.5) }) }
        else { throw NSError(domain: "formato \(f)", code: 1) }
    }
    try o.write(to: sal.appendingPathComponent(n))
}
var ms: [String: [Double]] = [:]
for f in try FileManager.default.contentsOfDirectory(at: ent, includingPropertiesForKeys: nil).filter({ $0.pathExtension == "png" }).sorted(by: { $0.path < $1.path }) {
    let n = f.deletingPathExtension().lastPathComponent
    func corre(_ que: String, _ g: () throws -> CVPixelBuffer?) {
        let t = Date()
        do { if let b = try g() { ms[que, default: []].append(-t.timeIntervalSinceNow * 1000); try guarda(b, "\(n)_\(que).pgm") } } catch { print("\(n) \(que): \(error)") }
    }
    corre("persona") {
        let r = VNGeneratePersonSegmentationRequest(); r.qualityLevel = .accurate; r.outputPixelFormat = kCVPixelFormatType_OneComponent8
        try VNImageRequestHandler(url: f).perform([r]); return r.results?.first?.pixelBuffer
    }
    corre("instancias") {
        let r = VNGeneratePersonInstanceMaskRequest(), h = VNImageRequestHandler(url: f); try h.perform([r])
        guard let o = r.results?.first else { return nil }; return try o.generateScaledMaskForImage(forInstances: o.allInstances, from: h)
    }
    corre("objeto") {
        let r = VNGenerateForegroundInstanceMaskRequest(), h = VNImageRequestHandler(url: f); try h.perform([r])
        guard let o = r.results?.first else { return nil }; return try o.generateScaledMaskForImage(forInstances: o.allInstances, from: h)
    }
}
for (k, v) in ms.sorted(by: { $0.key < $1.key }) { print("\(k): \(v.count) fotos, \(Int(v.sorted()[v.count / 2])) ms de mediana") }
