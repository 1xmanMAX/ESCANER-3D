import ARKit
import RealityKit
import RoomPlan
import SwiftUI

struct ContentView: View {
    @State private var settings = ScanSettings.shared

    var body: some View {
        NavigationStack {
            List {
                Section {
                    ForEach(ScanMode.allCases) { mode in
                        NavigationLink(value: mode) {
                            Label {
                                VStack(alignment: .leading, spacing: 2) {
                                    Text(mode.title).font(.headline)
                                    Text(mode.subtitle).font(.caption).foregroundStyle(.secondary)
                                }
                            } icon: {
                                Image(systemName: mode.symbol)
                            }
                        }
                        .disabled(!mode.isAvailable)
                    }
                } footer: {
                    if !ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth) {
                        Text("Este dispositivo no tiene LiDAR: solo están disponibles los modos de fotos e IA.")
                    }
                }
                Section {
                    NavigationLink {
                        ProjectListView()
                    } label: {
                        Label {
                            VStack(alignment: .leading, spacing: 2) {
                                Text("Proyectos por secciones y jornadas").font(.headline)
                                Text("Habitaciones, plantas, edificios: secciones alineadas por ICP, varias jornadas en el mismo sistema de coordenadas y puntos de control.")
                                    .font(.caption).foregroundStyle(.secondary)
                            }
                        } icon: { Image(systemName: "building.2") }
                    }
                    .disabled(!ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth))
                }
                Section {
                    Picker("Resolución de vóxel", selection: $settings.quality) {
                        ForEach(ScanQuality.allCases) { Text($0.label).tag($0) }
                    }
                    Toggle("Profundidad IA (PromptDA)", isOn: $settings.aiDepth)
                    if settings.aiDepth {
                        Picker("Modelo de profundidad", selection: $settings.aiModel) {
                            ForEach(AIDepthModel.allCases) { Text($0.label).tag($0) }
                        }
                    }
                } header: { Text("Calidad") } footer: {
                    Text("PromptDA combina la foto con el LiDAR y da profundidad métrica a 1008×756 (el LiDAR solo da 256×192): bordes y detalles finos mucho más precisos, a menor frecuencia de fusión.")
                }
                Section {
                    Toggle("Guardar LiDAR para entrenar", isOn: $settings.saveTrainingData)
                } footer: {
                    Text("Añade el LiDAR original de cada foto al escaneo (unos 0,25 MB por foto). Sirve para entrenar EscDepth, nuestro modelo propio. Nada sale del iPhone.")
                }
                Section {
                    NavigationLink("Comprobar el LiDAR con una cinta métrica") { LiDARCheckView() }
                        .disabled(!ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth))
                    NavigationLink("Ajustes de IA") { AISettingsView() }
                    NavigationLink("Escaneos guardados") { ScanLibraryView() }
                }
            }
            .navigationTitle("Escáner 3D")
            .navigationDestination(for: ScanMode.self) { mode in
                switch mode {
                case .lidar: LiDARScanView(recordKeyframes: false)
                case .hybrid: LiDARScanView(recordKeyframes: true)
                case .guided: ObjectCaptureFlowView()
                case .room: RoomScanView()
                case .photo: PhotoScanView()
                case .ai: AIGenerateView()
                }
            }
        }
    }
}

extension ScanMode {
    @MainActor var isAvailable: Bool {
        switch self {
        case .lidar, .hybrid: ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth)
        case .guided: ObjectCaptureFlowView.isSupported
        case .room: RoomCaptureSession.isSupported
        case .photo, .ai: true
        }
    }
}

enum ScanQuality: String, CaseIterable, Identifiable {
    case draft, standard, high, ultra
    var id: String { rawValue }
    /// Lado del vóxel en metros.
    var voxelSize: Float {
        switch self {
        case .draft: 0.02
        case .standard: 0.01
        case .high: 0.005
        case .ultra: 0.0025
        }
    }
    var label: String {
        switch self {
        case .draft: "Borrador (2 cm) — espacios grandes"
        case .standard: "Estándar (1 cm)"
        case .high: "Alta (5 mm) — objetos"
        case .ultra: "Ultra (2,5 mm) — objetos pequeños, más memoria"
        }
    }
}

/// Variante de PromptDA. La de objetos acierta más de cerca con modelos 3D conocidos; en fotos reales de habitaciones
/// empatan, con la de espacios algo mejor en los bordes.
enum AIDepthModel: String, CaseIterable, Identifiable {
    case automatic, spaces, objects
    var id: String { rawValue }
    var label: String {
        switch self {
        case .automatic: "Automático"
        case .spaces: "Espacios"
        case .objects: "Objetos"
        }
    }
    func isForObjects(voxelSize: Float) -> Bool { self == .objects || (self == .automatic && voxelSize < 0.0051) }
}

@Observable
final class ScanSettings {
    static let shared = ScanSettings()
    var quality: ScanQuality {
        didSet { UserDefaults.standard.set(quality.rawValue, forKey: "quality") }
    }
    var aiModel: AIDepthModel {
        didSet { UserDefaults.standard.set(aiModel.rawValue, forKey: "aiModel") }
    }
    var aiDepth: Bool {
        didSet { UserDefaults.standard.set(aiDepth, forKey: "aiDepth") }
    }
    var saveTrainingData: Bool {
        didSet { UserDefaults.standard.set(saveTrainingData, forKey: "saveTrainingData") }
    }
    /// Corrección medida con una cinta (m), para el LiDAR y para la profundidad IA por separado.
    var lidarOffset: Double {
        didSet { UserDefaults.standard.set(lidarOffset, forKey: "lidarOffset") }
    }
    /// Tras comprobar el LiDAR con la cinta: la profundidad IA se escala a él en cada foto, en vez de usar `aiOffset`.
    var aiFollowsLidar: Bool {
        didSet { UserDefaults.standard.set(aiFollowsLidar, forKey: "aiFollowsLidar") }
    }
    var aiOffset: Double {
        didSet { UserDefaults.standard.set(aiOffset, forKey: "aiOffset") }
    }
    private init() {
        lidarOffset = UserDefaults.standard.double(forKey: "lidarOffset")
        aiFollowsLidar = UserDefaults.standard.bool(forKey: "aiFollowsLidar")
        aiOffset = UserDefaults.standard.double(forKey: "aiOffset")
        saveTrainingData = UserDefaults.standard.bool(forKey: "saveTrainingData")
        aiModel = UserDefaults.standard.string(forKey: "aiModel").flatMap { AIDepthModel(rawValue: $0) } ?? .automatic
        aiDepth = UserDefaults.standard.object(forKey: "aiDepth") as? Bool ?? true
        quality = ScanQuality(rawValue: UserDefaults.standard.string(forKey: "quality") ?? "") ?? .standard
    }
}
