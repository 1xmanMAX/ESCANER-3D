import Foundation

/// Cliente REST mínimo de la API de Gemini (generateContent) con entrada y salida de imágenes.
/// Documentación: https://ai.google.dev/gemini-api/docs/image-generation
struct GeminiClient {
    var apiKey: String
    /// ID del modelo de imagen ("Nano Banana"). Configurable en Ajustes porque Google cambia los IDs
    /// entre versiones preview; por defecto el modelo de imagen de Gemini 3 Pro.
    var imageModel: String
    var session: URLSession = .shared

    struct InlineImage { let mimeType: String; let data: Data }

    enum Failure: LocalizedError {
        case http(Int, String), noImage(String)
        var errorDescription: String? {
            switch self {
            case .http(let c, let m): "Gemini HTTP \(c): \(m)"
            case .noImage(let t): "Gemini no devolvió imagen. \(t)"
            }
        }
    }

    /// Envía texto + imágenes de referencia y devuelve la primera imagen generada.
    func generateImage(prompt: String, references: [InlineImage], aspectRatio: String = "1:1") async throws -> InlineImage {
        var parts: [[String: Any]] = references.map {
            ["inline_data": ["mime_type": $0.mimeType, "data": $0.data.base64EncodedString()]]
        }
        parts.append(["text": prompt])
        let body: [String: Any] = [
            "contents": [["role": "user", "parts": parts]],
            "generationConfig": [
                "responseModalities": ["IMAGE"],
                "imageConfig": ["aspectRatio": aspectRatio],
            ],
        ]
        let url = URL(string: "https://generativelanguage.googleapis.com/v1beta/models/\(imageModel):generateContent")!
        var req = URLRequest(url: url, timeoutInterval: 180)
        req.httpMethod = "POST"
        req.setValue("application/json", forHTTPHeaderField: "Content-Type")
        req.setValue(apiKey, forHTTPHeaderField: "x-goog-api-key")
        req.httpBody = try JSONSerialization.data(withJSONObject: body)

        let (data, resp) = try await session.data(for: req)
        let code = (resp as? HTTPURLResponse)?.statusCode ?? 0
        guard code == 200 else { throw Failure.http(code, String(data: data, encoding: .utf8) ?? "") }

        let json = try JSONSerialization.jsonObject(with: data) as? [String: Any]
        let candidates = json?["candidates"] as? [[String: Any]] ?? []
        var text = ""
        for c in candidates {
            for p in ((c["content"] as? [String: Any])?["parts"] as? [[String: Any]]) ?? [] {
                let inline = (p["inlineData"] ?? p["inline_data"]) as? [String: Any]
                if let inline, let b64 = inline["data"] as? String, let d = Data(base64Encoded: b64) {
                    return InlineImage(mimeType: (inline["mimeType"] ?? inline["mime_type"]) as? String ?? "image/png", data: d)
                }
                if let t = p["text"] as? String { text += t }
            }
        }
        throw Failure.noImage(text)
    }
}
