import CoreImage
import Foundation
import Vision

/// Vision (iOS 17+): máscara del objeto principal de cada foto (`VNGenerateForegroundInstanceMaskRequest`,
/// se ejecuta en el Neural Engine). Se guardan en `dataset/masks/<nombre>.png` (blanco = objeto):
/// Brush ignora los píxeles negros al entrenar, así el splat no gasta gaussianas en el fondo.
enum ObjectMasker {
    static func generateMasks(images: URL, masks: URL, progress: @escaping (Double) -> Void) async throws -> Int {
        try FileManager.default.createDirectory(at: masks, withIntermediateDirectories: true)
        let files = try FileManager.default.contentsOfDirectory(at: images, includingPropertiesForKeys: nil)
            .filter { ["jpg", "jpeg", "png", "heic"].contains($0.pathExtension.lowercased()) }
            .sorted { $0.lastPathComponent < $1.lastPathComponent }
        let ci = CIContext()
        var made = 0
        for (i, file) in files.enumerated() {
            try Task.checkCancellation()
            let handler = VNImageRequestHandler(url: file)
            let request = VNGenerateForegroundInstanceMaskRequest()
            try handler.perform([request])
            if let obs = request.results?.first {
                // Todas las instancias detectadas, a la resolución de la imagen original.
                let buffer = try obs.generateScaledMaskForImage(forInstances: obs.allInstances, from: handler)
                let mask = CIImage(cvPixelBuffer: buffer)
                let url = masks.appending(path: file.deletingPathExtension().lastPathComponent + ".png")
                if let gray = CGColorSpace(name: CGColorSpace.linearGray) {
                    try ci.writePNGRepresentation(of: mask, to: url, format: .L8, colorSpace: gray)
                    made += 1
                }
            }
            progress(Double(i + 1) / Double(max(files.count, 1)))
        }
        return made
    }
}
