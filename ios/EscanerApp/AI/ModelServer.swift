import EscanerCore
import Foundation
import simd

/// Cliente del servidor propio de generación 3D (ml/servidor_3d). El iPhone no puede ejecutar esos
/// modelos; aquí se envía la foto recortada y se recibe la malla, que luego se ajusta al LiDAR.
struct ModelServer {
    let url: URL
    let token: String

    /// Servidor configurado en Ajustes de IA, o nil.
    static var configured: ModelServer? {
        guard let s = UserDefaults.standard.string(forKey: "modelServerURL"), let u = URL(string: s), u.host() != nil else { return nil }
        return ModelServer(url: u, token: Keychain.get(account: "modelServerToken") ?? "")
    }

    enum Failure: LocalizedError {
        case server(Int, String), badResponse
        var errorDescription: String? {
            switch self {
            case .server(let code, let text): "El servidor respondió \(code): \(text.prefix(200))"
            case .badResponse: "Respuesta del servidor no válida."
            }
        }
    }

    func generate(photo: Data, type: String) async throws -> ScanMesh {
        let boundary = "escaner-\(UUID().uuidString)"
        var body = Data("--\(boundary)\r\nContent-Disposition: form-data; name=\"foto\"; filename=\"foto\"\r\nContent-Type: \(type)\r\n\r\n".utf8)
        body.append(photo)
        body.append(Data("\r\n--\(boundary)--\r\n".utf8))
        var request = URLRequest(url: url.appending(path: "generar"), timeoutInterval: 600)
        request.httpMethod = "POST"
        request.setValue("multipart/form-data; boundary=\(boundary)", forHTTPHeaderField: "Content-Type")
        if !token.isEmpty { request.setValue("Bearer \(token)", forHTTPHeaderField: "Authorization") }
        let (data, response) = try await URLSession.shared.upload(for: request, from: body)
        let code = (response as? HTTPURLResponse)?.statusCode ?? 0
        guard code == 200 else { throw Failure.server(code, String(decoding: data, as: UTF8.self)) }
        return try Self.decode(data)
    }

    /// "ESCM", u32 vértices, u32 triángulos, posiciones f32, colores u8, índices u32.
    static func decode(_ data: Data) throws -> ScanMesh {
        guard data.count > 12, data.prefix(4) == Data("ESCM".utf8) else { throw Failure.badResponse }
        let count = { (at: Int) in Int(data.dropFirst(at).prefix(4).reversed().reduce(UInt32(0)) { $0 << 8 | UInt32($1) }) }
        let (v, t) = (count(4), count(8))
        guard v > 0, t > 0, data.count == 12 + v * 15 + t * 12 else { throw Failure.badResponse }
        var positions = [Float](repeating: 0, count: v * 3), indices = [UInt32](repeating: 0, count: t * 3)
        let base = data.startIndex + 12
        _ = positions.withUnsafeMutableBytes { data.copyBytes(to: $0, from: base..<base + v * 12) }
        let colors = [UInt8](data[base + v * 12..<base + v * 15])
        _ = indices.withUnsafeMutableBytes { data.copyBytes(to: $0, from: base + v * 15..<base + v * 15 + t * 12) }
        guard let h = esc_mesh_new(positions, colors, UInt32(v), indices, UInt32(t)) else { throw Failure.badResponse }
        return ScanMesh(handle: h)
    }

    struct Fitted {
        let mesh: ScanMesh
        let errorMM: Float
        let ambiguous: Bool
    }

    /// Pone el modelo en su sitio y a su tamaño real con el objeto escaneado.
    static func fit(_ model: ScanMesh, to object: ScanMesh) -> Fitted? {
        var f = EscModelFit()
        guard esc_model_fit(model.handle, object.handle, &f) == 0 else { return nil }
        let t = simd_float4x4(columnMajor: withUnsafeBytes(of: f.transform) { Array($0.bindMemory(to: Float.self)) })
        guard let placed = ScanMesh.merge([(model, t)]) else { return nil }
        return Fitted(mesh: placed, errorMM: f.error * 1000, ambiguous: f.second_error < 1.2 * f.error)
    }
}
