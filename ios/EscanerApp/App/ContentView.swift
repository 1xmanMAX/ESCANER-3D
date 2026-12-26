import ARKit
import CoreML
import RealityKit
import RoomPlan
import SwiftUI

struct ContentView: View {
    enum Tab { case library, scan, settings }
    @State var tab = Tab.scan

    var body: some View {
        TabView(selection: $tab) {
            NavigationStack { LibraryView { tab = .scan } }.tabItem { Label("Biblioteca", systemImage: "square.grid.2x2") }.tag(Tab.library)
            NavigationStack { MethodsView() }.tabItem { Label("Escanear", systemImage: "viewfinder") }.tag(Tab.scan)
            NavigationStack { SettingsView() }.tabItem { Label("Ajustes", systemImage: "gearshape") }.tag(Tab.settings)
        }
    }
}

struct SettingsView: View {
    @State private var settings = ScanSettings.shared
    @State private var reports: URL?

    var body: some View {
        Form {
            Section {
                Picker("Detalle", selection: $settings.quality) {
                    ForEach(ScanQuality.allCases) { Text($0.label).tag($0) }
                }
                Toggle("Modelos ligeros y planos rectos", isOn: $settings.lightModels)
                Toggle("Corregir la posición mientras escaneo", isOn: $settings.refinePoses)
            } header: { Text("Calidad") } footer: {
                Text("Al escanear un objeto, el detalle nunca es peor de 5 mm. «Modelos ligeros» reduce mucho el peso de lo que se comparte y endereza paredes, mesas y pantallas; el escaneo original se conserva.")
            }
            Section {
                Toggle("Grabar datos para mejorar la app", isOn: $settings.recordData)
                Toggle("Guardar LiDAR para entrenar", isOn: $settings.saveTrainingData)
                if let reports { ShareLink(item: reports) { Label("Enviar los informes de todos los escaneos", systemImage: "paperplane") } }
            } header: { Text("Mejorar la app") } footer: {
                Text("Cada escaneo guarda un informe con lo que ha ido mal, sin fotos. «Grabar datos» añade lo que mide el sensor y fotos reducidas (hasta 120 MB), donde se ve lo que escaneas. «Guardar LiDAR» suma unos 0,25 MB por foto. Nada sale del iPhone si no lo compartes.")
            }
            Section("Precisión") {
                NavigationLink("Comprobar el LiDAR con una cinta métrica") { Lazy { LiDARCheckView() } }
                    .disabled(!ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth))
                NavigationLink("Prueba de velocidad") { Lazy { SpeedTestView() } }
            }
            Section("IA") {
                AIDepthOptions()
                NavigationLink("Claves y servidor de IA") { Lazy { AISettingsView() } }
            }
            Section { NavigationLink("Acerca de y licencias") { Lazy { LicensesView() } } }
        }
        .navigationTitle("Ajustes")
        .task { reports = await Task.detached { ScanReport.bundle() }.value }
    }
}

extension ScanMode {
    @MainActor var isAvailable: Bool {
        switch self {
        case .quick, .lidar, .hybrid: ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth)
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

/// Dónde ejecutar la profundidad IA. La atención del modelo va en fp32, que el Neural Engine no hace, así que cuál gana
/// depende del chip: lo decide «Prueba de velocidad».
enum AIUnits: String, CaseIterable, Identifiable {
    case all, gpu, neuralEngine
    var id: String { rawValue }
    var label: String {
        switch self {
        case .all: "Todo (automático)"
        case .gpu: "GPU"
        case .neuralEngine: "Neural Engine"
        }
    }
    /// Lo siguiente que probar si la app se cierra.
    var next: AIUnits {
        switch self {
        case .all: .neuralEngine
        case .neuralEngine: .gpu
        case .gpu: .neuralEngine
        }
    }
    var coreML: MLComputeUnits {
        switch self {
        case .all: .all
        case .gpu: .cpuAndGPU
        case .neuralEngine: .cpuAndNeuralEngine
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
    /// Objeto rodeado de cerca (paredes finas, detalle, sin enderezar planos) o espacio.
    var objectMode: Bool {
        didSet { UserDefaults.standard.set(objectMode, forKey: "objectMode") }
    }
    /// Vóxel que toca: un objeto nunca a más de 5 mm.
    var scanVoxel: Float { objectMode ? min(quality.voxelSize, 0.005) : quality.voxelSize }
    /// Corregir la deriva de ARKit contra lo ya escaneado.
    var refinePoses: Bool {
        didSet { UserDefaults.standard.set(refinePoses, forKey: "refinePoses") }
    }
    /// Grabar el sensor en bruto para poder repetir el escaneo fuera del iPhone.
    var recordData: Bool {
        didSet { UserDefaults.standard.set(recordData, forKey: "recordData") }
    }
    /// Aplanar lo plano y simplificar el modelo que se comparte. El escaneo original se conserva.
    var lightModels: Bool {
        didSet { UserDefaults.standard.set(lightModels, forKey: "lightModels") }
    }
    var aiUnits: AIUnits {
        didSet { UserDefaults.standard.set(aiUnits.rawValue, forKey: "aiUnits") }
    }
    var aiModel: AIDepthModel {
        didSet { UserDefaults.standard.set(aiModel.rawValue, forKey: "aiModel") }
    }
    /// Ofrecer «Volver a medir con IA y fotos» al terminar (experimental).
    var improveWithAI: Bool {
        didSet { UserDefaults.standard.set(improveWithAI, forKey: "improveWithAI") }
    }
    /// Ofrecer «Máxima calidad», con Depth Anything 3 (experimental).
    var multiview: Bool {
        didSet { UserDefaults.standard.set(multiview, forKey: "multiview") }
    }
    /// Usar la red mediana aunque quepa la grande.
    var multiviewBase: Bool {
        didSet { UserDefaults.standard.set(multiviewBase, forKey: "multiviewBase") }
    }
    /// Ofrecer «Rehacer con fotogrametría propia» en el resultado (experimental).
    var denseEngine: Bool {
        didSet { UserDefaults.standard.set(denseEngine, forKey: "denseEngine") }
    }
    /// Guardar aparte las dos caras de lo fino al escanear un objeto (experimental).
    var splitSides: Bool {
        didSet { UserDefaults.standard.set(splitSides, forKey: "splitSides") }
    }
    /// Ofrecer «Reconocer objetos y corregirlos» al terminar (experimental).
    var fixElements: Bool {
        didSet { UserDefaults.standard.set(fixElements, forKey: "fixElements") }
    }
    /// La última vez, la app se cerró con la IA en marcha.
    var aiCrashed: Bool {
        didSet { UserDefaults.standard.set(aiCrashed, forKey: "aiCrashed") }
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
        // Por defecto, sí: al empezar se funde solo LiDAR, y sin alinear la red dejaría una segunda capa desplazada.
        aiFollowsLidar = UserDefaults.standard.object(forKey: "aiFollowsLidar") as? Bool ?? (UserDefaults.standard.double(forKey: "aiOffset") == 0)
        aiOffset = UserDefaults.standard.double(forKey: "aiOffset")
        saveTrainingData = UserDefaults.standard.bool(forKey: "saveTrainingData")
        objectMode = UserDefaults.standard.object(forKey: "objectMode") as? Bool ?? true
        refinePoses = UserDefaults.standard.object(forKey: "refinePoses") as? Bool ?? true
        recordData = UserDefaults.standard.object(forKey: "recordData") as? Bool ?? true
        lightModels = UserDefaults.standard.object(forKey: "lightModels") as? Bool ?? true
        aiUnits = UserDefaults.standard.string(forKey: "aiUnits").flatMap { AIUnits(rawValue: $0) } ?? .all
        aiModel = UserDefaults.standard.string(forKey: "aiModel").flatMap { AIDepthModel(rawValue: $0) } ?? .automatic
        aiCrashed = UserDefaults.standard.bool(forKey: "aiCrashed")
        multiview = UserDefaults.standard.object(forKey: "multiview") as? Bool ?? true
        multiviewBase = UserDefaults.standard.bool(forKey: "multiviewBase")
        denseEngine = UserDefaults.standard.object(forKey: "denseEngine") as? Bool ?? true
        splitSides = UserDefaults.standard.bool(forKey: "splitSides")
        fixElements = UserDefaults.standard.object(forKey: "fixElements") as? Bool ?? true
        improveWithAI = UserDefaults.standard.object(forKey: "improveWithAI") as? Bool ?? true
        // Apagada hasta comprobarla en un iPhone: en la primera prueba la app se cerraba al activarla.
        aiDepth = UserDefaults.standard.object(forKey: "aiDepth") as? Bool ?? false
        quality = ScanQuality(rawValue: UserDefaults.standard.string(forKey: "quality") ?? "") ?? .standard
    }
}

/// `NavigationLink { Vista() }` crea la vista, con su estado, al dibujar el enlace. Así se crea al entrar.
struct Lazy<Content: View>: View {
    @ViewBuilder let content: () -> Content
    var body: some View { content() }
}
