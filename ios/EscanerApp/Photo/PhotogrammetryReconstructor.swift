import Foundation
import RealityKit

/// Fotogrametría en el dispositivo con Object Capture de Apple (RealityKit, iOS 17+, requiere LiDAR).
/// Es la base de referencia de calidad; el pipeline propio (Gaussian Splatting con poses ARKit)
/// se alimenta del dataset COLMAP que genera `KeyframeRecorder`.
enum PhotogrammetryReconstructor {
    enum Failure: LocalizedError {
        case unsupported, failed(String)
        var errorDescription: String? {
            switch self {
            case .unsupported: "Este dispositivo no admite fotogrametría local (requiere chip A14+ con LiDAR)."
            case .failed(let m): m
            }
        }
    }

    static func reconstruct(images: URL, output: URL, checkpoint: URL? = nil,
                            progress: @escaping (Double) -> Void) async throws -> URL {
        guard PhotogrammetrySession.isSupported else { throw Failure.unsupported }
        var config = PhotogrammetrySession.Configuration()
        config.sampleOrdering = .sequential       // fotos de vídeo / escaneo continuo
        config.featureSensitivity = .high          // más puntos en superficies con poca textura
        config.isObjectMaskingEnabled = checkpoint != nil  // Object Capture guarda máscaras útiles
        if let checkpoint { config.checkpointDirectory = checkpoint }  // reutiliza cálculos de la captura
        let session = try PhotogrammetrySession(input: images, configuration: config)
        let modelURL = output.appending(path: "modelo.usdz")
        try session.process(requests: [.modelFile(url: modelURL, detail: .reduced)])
        for try await out in session.outputs {
            switch out {
            case .requestProgress(_, let f): progress(f)
            case .requestError(_, let e): throw Failure.failed(e.localizedDescription)
            case .processingComplete: return modelURL
            default: break
            }
        }
        throw Failure.failed("La sesión terminó sin resultado")
    }
}
