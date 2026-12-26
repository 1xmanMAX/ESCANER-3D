// Pasa los recortes de Vision por unas fotos:  swiftc -O recorte_vision.swift -o rv && ./rv entrada/ salida/
// Escribe salida/<foto>_{persona,instancias,objeto}.png, en gris y con el tamaño que da Vision; imprime los milisegundos.
import AppKit
import CoreImage
import Vision

let ctx = CIContext(), ent = URL(fileURLWithPath: CommandLine.arguments[1]), sal = URL(fileURLWithPath: CommandLine.arguments[2])
func guarda(_ b: CVPixelBuffer, _ n: String) throws {
    try ctx.writePNGRepresentation(of: CIImage(cvPixelBuffer: b), to: sal.appendingPathComponent(n), format: .L8, colorSpace: CGColorSpace(name: CGColorSpace.linearGray)!)
}
var ms: [String: [Double]] = [:]
for f in try FileManager.default.contentsOfDirectory(at: ent, includingPropertiesForKeys: nil).filter({ $0.pathExtension == "png" }).sorted(by: { $0.path < $1.path }) {
    let n = f.deletingPathExtension().lastPathComponent
    func corre(_ que: String, _ g: () throws -> CVPixelBuffer?) {
        let t = Date()
        do { if let b = try g() { ms[que, default: []].append(-t.timeIntervalSinceNow * 1000); try guarda(b, "\(n)_\(que).png") } } catch { print("\(n) \(que): \(error)") }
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
