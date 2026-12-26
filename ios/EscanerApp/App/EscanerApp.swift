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
        case .lidar: "Solo LiDAR"
        case .photo: "Solo fotos"
        case .hybrid: "LiDAR + fotos"
        case .guided: "Captura guiada de Apple"
        case .room: "Plano de una habitación"
        case .ai: "Crear desde una foto con IA"
        }
    }

    var subtitle: String {
        switch self {
        case .quick: "Graba 12 segundos, aunque sea solo de frente, y se genera una escena con calidad de foto."
        case .lidar: "El más rápido y ligero, y funciona a oscuras. Forma y medidas, con color aproximado."
        case .photo: "El que más detalle da en objetos con dibujo o relieve. También con fotos o vídeos que ya tengas."
        case .hybrid: "El más completo: medidas del LiDAR y detalle de las fotos. Vale también para lo liso, como mesas y pantallas."
        case .guided: "Object Capture: te guía alrededor de un objeto pequeño."
        case .room: "RoomPlan: paredes, puertas, ventanas y muebles con medidas."
        case .ai: "Imagina el objeto desde otros ángulos con Gemini y lo reconstruye. Usa internet y tu clave."
        }
    }

    var symbol: String {
        switch self {
        case .quick: "bolt.fill"
        case .lidar: "dot.radiowaves.right"
        case .photo: "camera.fill"
        case .hybrid: "square.3.layers.3d"
        case .guided: "viewfinder"
        case .room: "house"
        case .ai: "sparkles"
        }
    }
}
