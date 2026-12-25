import ARKit
import CoreML
import RealityKit
import RoomPlan
import SwiftUI

struct ContentView: View {
    @State private var settings = ScanSettings.shared
    /// Modos que este dispositivo no admite. Se consulta después de dibujar: cargar RoomPlan y Object Capture cuesta.
    @State private var unavailable: Set<ScanMode> = []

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
                        .disabled(unavailable.contains(mode))
                    }
                } footer: {
                    if !ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth) {
                        Text("Este dispositivo no tiene LiDAR: solo están disponibles los modos de fotos e IA.")
                    }
                }
                Section {
                    NavigationLink {
                        Lazy { ProjectListView() }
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
                    Picker("Qué vas a escanear", selection: $settings.objectMode) {
                        Text("Objeto").tag(true)
                        Text("Espacio").tag(false)
                    }
                    .pickerStyle(.segmented)
                    Picker("Resolución de vóxel", selection: $settings.quality) {
                        ForEach(ScanQuality.allCases) { Text($0.label).tag($0) }
                    }
                    Toggle("Profundidad IA (PromptDA)", isOn: $settings.aiDepth)
                    if settings.aiCrashed {
                        VStack(alignment: .leading, spacing: 8) {
                            Label("La app se cerró usando la IA y la he apagado. El LiDAR funciona sin ella.", systemImage: "exclamationmark.triangle").foregroundStyle(.orange)
                            Button("Probar otra vez, en el \(settings.aiUnits.next.label)") {
                                settings.aiUnits = settings.aiUnits.next
                                settings.aiCrashed = false
                                settings.aiDepth = true
                            }
                        }
                        .font(.callout)
                    }
                    if !Diagnostics.reports.isEmpty {
                        ShareLink(items: Diagnostics.reports) { Label("Enviar informe de la IA", systemImage: "paperplane") }
                    }
                    if settings.aiDepth {
                        Picker("Modelo de profundidad", selection: $settings.aiModel) {
                            ForEach(AIDepthModel.allCases) { Text($0.label).tag($0) }
                        }
                    }
                    Toggle("Modelos ligeros y planos rectos", isOn: $settings.lightModels)
                } header: { Text("Calidad") } footer: {
                    Text("PromptDA combina la foto con el LiDAR y da profundidad métrica a 1008×756 (el LiDAR solo da 256×192): bordes y detalles finos mucho más precisos, a menor frecuencia de fusión. «Modelos ligeros» deja planas las superficies planas y reduce mucho el peso de lo que se comparte; pierde relieves de pocos milímetros sobre un plano. El escaneo original se conserva.")
                }
                Section {
                    Toggle("Corregir la posición mientras escaneo", isOn: $settings.refinePoses)
                    Toggle("Grabar datos para mejorar la app", isOn: $settings.recordData)
                    Toggle("Guardar LiDAR para entrenar", isOn: $settings.saveTrainingData)
                } footer: {
                    Text("«Grabar datos» guarda con cada escaneo lo que mide el sensor y fotos reducidas (hasta 120 MB, en archivos de 24 MB). Al terminar aparece «Enviar datos del escaneo»: solo salen del iPhone si los compartes, y en las fotos se ve tu casa. «Guardar LiDAR» añade el LiDAR original de cada foto al escaneo (unos 0,25 MB por foto). Sirve para entrenar EscDepth, nuestro modelo propio. Nada sale del iPhone.")
                }
                Section {
                    NavigationLink("Comprobar el LiDAR con una cinta métrica") { Lazy { LiDARCheckView() } }
                        .disabled(!ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth))
                    NavigationLink("Prueba de velocidad") { Lazy { SpeedTestView() } }
                    NavigationLink("Ajustes de IA") { Lazy { AISettingsView() } }
                    NavigationLink("Acerca de y licencias") { Lazy { LicensesView() } }
                    NavigationLink("Escaneos guardados") { Lazy { ScanLibraryView() } }
                }
            }
            .navigationTitle("Escáner 3D")
            .task {
                try? await Task.sleep(for: .milliseconds(300))
                for mode in ScanMode.allCases where !mode.isAvailable { unavailable.insert(mode); await Task.yield() }
                // Adelantar la carga del modelo mientras se elige modo.
                if settings.aiDepth, !unavailable.contains(.lidar) { _ = DepthEnhancer.shared(voxelSize: settings.scanVoxel) }
            }
            .navigationDestination(for: ScanMode.self) { mode in
                switch mode {
                case .quick: QuickScanView()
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
