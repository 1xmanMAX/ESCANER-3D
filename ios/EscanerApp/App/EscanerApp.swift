import SwiftUI

@main
struct EscanerApp: App {
    var body: some Scene {
        WindowGroup { ContentView() }
    }
}

/// Modos de escaneo disponibles.
enum ScanMode: String, CaseIterable, Identifiable {
    case lidar, photo, hybrid, ai
    var id: String { rawValue }

    var title: String {
        switch self {
        case .lidar: "LiDAR"
        case .photo: "Fotos / Vídeo"
        case .hybrid: "LiDAR + Fotos"
        case .ai: "Generar con IA"
        }
    }

    var subtitle: String {
        switch self {
        case .lidar: "Fusión TSDF en tiempo real (Rust). Rápido, geometría métrica."
        case .photo: "Fotogrametría en el dispositivo a partir de fotos o un vídeo."
        case .hybrid: "Geometría LiDAR + fotogramas clave con pose para textura y Gaussian Splatting."
        case .ai: "Una foto → vistas desde varios ángulos con Gemini → reconstrucción."
        }
    }

    var symbol: String {
        switch self {
        case .lidar: "dot.radiowaves.right"
        case .photo: "camera.aperture"
        case .hybrid: "square.3.layers.3d"
        case .ai: "sparkles"
        }
    }
}
