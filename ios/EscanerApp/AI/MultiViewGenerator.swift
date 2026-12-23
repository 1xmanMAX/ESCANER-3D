import Foundation
import simd

/// Genera vistas del objeto desde ángulos conocidos con Gemini (Nano Banana) a partir de una foto.
///
/// Para maximizar la coherencia entre vistas:
/// 1. Se pasa siempre la foto original + las 2 vistas generadas más cercanas como referencia.
/// 2. El prompt fija ángulo, distancia, focal, fondo neutro e iluminación constantes.
/// 3. Se guarda la pose orbital teórica de cada vista (dataset COLMAP), útil como *prior* de cámara
///    para reconstrucción feed-forward (WorldMirror 3 acepta intrínsecos/extrínsecos) o para
///    Gaussian Splatting con optimización de poses.
/// Las vistas generadas por IA no son geométricamente exactas: la reconstrucción debe tolerar
/// inconsistencias (no usar fotogrametría clásica estricta).
struct MultiViewGenerator {
    struct GeneratedView { let azimuth: Float; let elevation: Float; let file: URL }

    let client: GeminiClient
    var azimuths: [Float] = stride(from: 0, to: 360, by: 45).map { Float($0) }
    var elevations: [Float] = [15, 45]
    var radius: Float = 1.5
    var fovDegrees: Float = 40
    var imageSize = 1024

    func generate(from photo: Data, objectHint: String, into folder: URL,
                  progress: @escaping (Int, Int) -> Void) async throws -> [GeneratedView] {
        let images = folder.appending(path: "images", directoryHint: .isDirectory)
        try FileManager.default.createDirectory(at: images, withIntermediateDirectories: true)
        let source = GeminiClient.InlineImage(mimeType: "image/jpeg", data: photo)

        let plan = elevations.flatMap { el in azimuths.map { (az: $0, el: el) } }
        var views: [GeneratedView] = []
        var generated: [(az: Float, el: Float, img: GeminiClient.InlineImage)] = []
        for (i, v) in plan.enumerated() {
            progress(i, plan.count)
            let nearest = generated
                .sorted { angDist($0.az, v.az) + abs($0.el - v.el) < angDist($1.az, v.az) + abs($1.el - v.el) }
                .prefix(2).map(\.img)
            let prompt = """
            Product-turntable render of exactly the same \(objectHint.isEmpty ? "object" : objectHint) shown in the \
            first reference image. Keep identical shape, proportions, materials, colors, text and every detail. \
            Camera: orbiting the object, azimuth \(Int(v.az))° (0° = front view of the first image, increasing \
            counter-clockwise seen from above), elevation \(Int(v.el))° above the horizon, camera distance constant, \
            \(Int(fovDegrees))° field of view, object centered and fully visible, same scale in every view. \
            Plain uniform light-gray seamless background, soft even studio lighting without hard shadows, \
            no reflections, no extra objects, no text overlays. Photorealistic.
            """
            let img = try await client.generateImage(prompt: prompt, references: [source] + nearest)
            let ext = img.mimeType.contains("png") ? "png" : "jpg"
            let url = images.appending(path: String(format: "%03d_az%03d_el%02d.%@", i, Int(v.az), Int(v.el), ext))
            try img.data.write(to: url)
            generated.append((v.az, v.el, img))
            views.append(GeneratedView(azimuth: v.az, elevation: v.el, file: url))
        }
        progress(plan.count, plan.count)
        try writeColmap(views: views, folder: folder)
        return views
    }

    private func angDist(_ a: Float, _ b: Float) -> Float {
        let d = abs(a - b).truncatingRemainder(dividingBy: 360)
        return min(d, 360 - d)
    }

    /// Poses orbitales teóricas (cámara mirando al origen, y del mundo hacia arriba) en formato COLMAP.
    private func writeColmap(views: [GeneratedView], folder: URL) throws {
        let sparse = folder.appending(path: "sparse/0", directoryHint: .isDirectory)
        try FileManager.default.createDirectory(at: sparse, withIntermediateDirectories: true)
        let f = Float(imageSize) / 2 / tan(fovDegrees * .pi / 360)
        let c = Float(imageSize) / 2
        let cams = "1 PINHOLE \(imageSize) \(imageSize) \(f) \(f) \(c) \(c)\n"
        var imgs = ""
        for (i, v) in views.enumerated() {
            let az = v.azimuth * .pi / 180, el = v.elevation * .pi / 180
            let pos = SIMD3<Float>(sin(az) * cos(el), sin(el), cos(az) * cos(el)) * radius
            let z = simd_normalize(-pos)                       // OpenCV: z hacia el objeto
            let x = simd_normalize(simd_cross(SIMD3<Float>(0, -1, 0), z)) // y de cámara ≈ abajo
            let y = simd_cross(z, x)
            let rw2c = simd_float3x3(x, y, z).transpose        // filas = ejes de cámara
            let t = -(rw2c * pos)
            let q = simd_quatf(rw2c)
            imgs += "\(i + 1) \(q.real) \(q.imag.x) \(q.imag.y) \(q.imag.z) \(t.x) \(t.y) \(t.z) 1 \(v.file.lastPathComponent)\n\n"
        }
        try cams.write(to: sparse.appending(path: "cameras.txt"), atomically: true, encoding: .utf8)
        try imgs.write(to: sparse.appending(path: "images.txt"), atomically: true, encoding: .utf8)
        try "".write(to: sparse.appending(path: "points3D.txt"), atomically: true, encoding: .utf8)
    }
}
