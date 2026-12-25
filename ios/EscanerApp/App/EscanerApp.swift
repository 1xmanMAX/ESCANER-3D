import SwiftUI

@main
struct EscanerApp: App {
    @Environment(\.scenePhase) private var phase
    init() { MainActor.assumeIsolated { Diagnostics.shared.start() } }

    var body: some Scene {
        WindowGroup {
            #if DEBUG
            if let screen = Demo.screen { DemoView(screen: screen) } else { ContentView() }
            #else
            ContentView()
            #endif
        }
        .onChange(of: phase) { _, p in if p == .background { Diagnostics.aiRunning(false) } }
    }
}

/// Modos de escaneo disponibles.
enum ScanMode: String, CaseIterable, Identifiable {
    case quick, lidar, hybrid, guided, room, photo, ai
    var id: String { rawValue }

    var title: String {
        switch self {
        case .quick: "Escaneo rápido"
        case .lidar: "LiDAR"
        case .photo: "Fotos / Vídeo"
        case .hybrid: "LiDAR + Fotos"
        case .guided: "Captura guiada (Apple)"
        case .room: "Habitación (RoomPlan)"
        case .ai: "Generar con IA"
        }
    }

    var subtitle: String {
        switch self {
        case .quick: "Graba 12 segundos, aunque sea solo de frente, y se genera una escena con calidad de foto."
        case .lidar: "Fusión TSDF en tiempo real (Rust). Rápido, geometría métrica."
        case .photo: "Fotogrametría en el dispositivo a partir de fotos o un vídeo."
        case .hybrid: "Geometría LiDAR + fotos con pose → Gaussian Splatting en el iPhone (Brush)."
        case .guided: "Object Capture de RealityKit: guía en pantalla, fotos con profundidad, USDZ."
        case .room: "RoomPlan: paredes, puertas, ventanas y muebles con medidas reales."
        case .ai: "Una foto → vistas desde varios ángulos con Gemini → reconstrucción."
        }
    }

    var symbol: String {
        switch self {
        case .quick: "bolt.fill"
        case .lidar: "dot.radiowaves.right"
        case .photo: "camera.aperture"
        case .hybrid: "square.3.layers.3d"
        case .guided: "viewfinder"
        case .room: "house"
        case .ai: "sparkles"
        }
    }
}
