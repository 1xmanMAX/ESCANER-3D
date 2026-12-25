import ARKit
import EscanerCore

/// Marcador AprilTag situado durante el escaneo, en el marco ARKit de su sección.
struct FoundMarker: Codable, Hashable {
    let id: Int
    let position: SIMD3<Double>
    let sigma: Double
    let views: Int

    static func url(_ folder: URL) -> URL { folder.appending(path: "marcadores.json") }
    static func load(_ folder: URL) -> [FoundMarker] {
        (try? JSONDecoder().decode([FoundMarker].self, from: Data(contentsOf: url(folder)))) ?? []
    }

    /// Número de marcador en un nombre de punto: "7", "TAG7", "Tag 07"… nil si es otro nombre.
    static func id(fromName name: String) -> Int? {
        let digits = name.uppercased().replacingOccurrences(of: "TAG", with: "").trimmingCharacters(in: CharacterSet(charactersIn: " -_"))
        return Int(digits)
    }
}

/// Busca marcadores en la imagen de la cámara y los sitúa por triangulación de varias vistas (Rust).
/// Usar siempre desde la misma cola serie.
final class MarkerTracker {
    private let handle = esc_markers_new()!
    private var last: TimeInterval = 0
    deinit { esc_markers_free(handle) }

    func reset() { esc_markers_clear(handle) }

    /// Procesa como mucho 4 imágenes por segundo. Devuelve cuántos marcadores hay a la vista.
    @discardableResult
    func observe(_ frame: ARFrame, correction: simd_float4x4 = matrix_identity_float4x4) -> Int? {
        guard frame.timestamp - last > 0.25 else { return nil }
        last = frame.timestamp
        let image = frame.capturedImage
        CVPixelBufferLockBaseAddress(image, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(image, .readOnly) }
        guard let luma = CVPixelBufferGetBaseAddressOfPlane(image, 0) else { return nil }
        let pose = Pose.arkitToOpenCV(correction * frame.camera.transform).columnMajor
        return Int(esc_markers_observe(handle, luma.assumingMemoryBound(to: UInt8.self),
                                       UInt32(CVPixelBufferGetWidthOfPlane(image, 0)), UInt32(CVPixelBufferGetHeightOfPlane(image, 0)),
                                       UInt32(CVPixelBufferGetBytesPerRowOfPlane(image, 0)),
                                       frame.camera.intrinsics.scaled(sx: 1, sy: 1), pose))
    }

    func solve() -> [FoundMarker] {
        var out = [EscMarker](repeating: EscMarker(), count: 256)
        let n = min(Int(esc_markers_solve(handle, &out, UInt32(out.count))), out.count)
        return out.prefix(n).map {
            FoundMarker(id: Int($0.id), position: SIMD3($0.position.0, $0.position.1, $0.position.2), sigma: $0.sigma, views: Int($0.views))
        }
    }
}
