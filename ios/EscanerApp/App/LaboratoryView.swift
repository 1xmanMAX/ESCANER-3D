import SwiftUI

/// Lo técnico y lo que está a prueba. Nadie tiene que pasar por aquí para que los escaneos salgan bien.
struct LaboratoryView: View {
    @State private var settings = ScanSettings.shared

    var body: some View {
        Form {
            Section {
                Label("No hace falta tocar nada: la app ya viene con lo que mejor resultado da.", systemImage: "checkmark.seal")
                Button("Volver a los valores de fábrica") { settings.restoreDefaults() }
            }
            Section("Escaneo") {
                Picker("Detalle", selection: $settings.quality) {
                    ForEach(ScanQuality.allCases) { Text($0 == .standard ? "Automático: objetos 5 mm, espacios 1 cm" : $0.label).tag($0) }
                }
                .pickerStyle(.navigationLink)
                Toggle("Corregir la posición mientras escaneo", isOn: $settings.refinePoses)
                Toggle("Modelos ligeros y planos rectos", isOn: $settings.lightModels)
                Toggle("Bordes finos con las fotos, en espacios", isOn: $settings.photoEdges)
                Toggle("Mostrar datos técnicos", isOn: $settings.showTechnical)
            }
            Section("Experimentos") {
                ForEach(Experiment.available) { e in
                    NavigationLink { ExperimentView(experiment: e) } label: {
                        Label { HStack { Text(e.title); if isOn(e) { Badge("Activado") } } } icon: { Image(systemName: e.symbol) }
                    }
                }
            }
            Section("Inteligencia artificial") {
                AIDepthOptions()
                NavigationLink("Claves y servidor") { Lazy { AISettingsView() } }
            }
            Section {
                NavigationLink("Grabar con dos cámaras (para mejorar el 360 y la foto 3D)") { Lazy { DualTestView() } }
                NavigationLink("Prueba de velocidad") { Lazy { SpeedTestView() } }
                Toggle("Guardar LiDAR para entrenar", isOn: $settings.saveTrainingData)
            } header: { Text("Pruebas") } footer: { Text("«Guardar LiDAR» suma unos 0,25 MB por foto.") }
        }
        .navigationTitle("Laboratorio")
        .navigationBarTitleDisplayMode(.inline)
    }

    private func isOn(_ e: Experiment) -> Bool {
        switch e {
        case .multiview: settings.multiview
        case .dense: settings.denseEngine
        case .improve: settings.improveWithAI
        case .elements: settings.fixElements
        case .thinParts: settings.splitSides
        case .liveAI: settings.aiDepth
        case .splatGuide: false
        }
    }
}

/// Mejoras que salen de artículos científicos o ideas nuestras y aún no están comprobadas en un iPhone. Al comprobarse pasan a ser
/// parte de los métodos normales.
enum Experiment: String, CaseIterable, Identifiable {
    case multiview, dense, improve, elements, thinParts, liveAI, splatGuide
    var id: String { rawValue }
    /// La IA multivista ocupa cientos de megas y no va en todas las versiones.
    static var available: [Experiment] { allCases.filter { $0 != .multiview || MultiviewNetwork.Size.allCases.contains(where: \.isAvailable) } }

    var title: String {
        switch self {
        case .improve: "Volver a medir con IA y fotos"
        case .dense: "Máxima calidad: fotogrametría propia"
        case .multiview: "IA multivista"
        case .elements: "Reconocer objetos y corregirlos"
        case .thinParts: "Piezas finas sin agujeros"
        case .liveAI: "Profundidad IA en directo"
        case .splatGuide: "Escena guiada por el LiDAR"
        }
    }
    var symbol: String {
        switch self {
        case .improve: "wand.and.stars"
        case .dense: "camera.metering.matrix"
        case .multiview: "sparkles.rectangle.stack"
        case .elements: "rectangle.3.group"
        case .thinParts: "square.on.square"
        case .liveAI: "brain"
        case .splatGuide: "sparkles"
        }
    }
    var detail: String {
        switch self {
        case .improve: "Al terminar, la IA mide cada foto y solo se queda lo que coincide desde varios ángulos. Para piezas finas, cables y bordes."
        case .dense: "Compara todas las fotos entre sí a alta resolución, en la GPU del iPhone y sin ninguna IA. Funciona en LiDAR + fotos y en Solo fotos."
        case .multiview: "Una red mira las fotos de 8 en 8, entiende la forma completa y la rehace entera. Las medidas las pone el LiDAR o el movimiento del iPhone."
        case .elements: "Sabe qué es una pantalla, un portátil, un libro o una taza, y corrige cada uno según la forma que suele tener. Si las medidas no lo apoyan, no toca nada."
        case .thinParts: "Al escanear, guarda por separado las dos caras de lo fino: la tapa de un portátil, un balde. Usa más batería."
        case .liveAI: "La IA mejora la profundidad mientras escaneas. En una prueba la app se cerró: si pasa, se apaga sola."
        case .splatGuide: "Al crear una escena con calidad de foto, aparece la opción de guiarla con el LiDAR. Más lento."
        }
    }
    var state: String {
        switch self {
        case .improve: "Simulado, tal como funciona en la app: un casco pasa de 2,4 a 1,5 mm de error, y un escritorio con portátil, de 3,7 a 2,6 mm. Sin probar en un iPhone."
        case .dense: "En doce objetos de LEGO reales que no se usaron para ajustarlo, con LiDAR: el 57 % de la superficie a menos de 2 mm con 60 fotos y el 48 % con 20. En habitaciones empeora la forma, así que ahí no se usa solo."
        case .multiview: "Simulado, en un escritorio con portátil: 3,20 mm de error con el LiDAR; 1,44 con la red mediana y afinado; 1,10 con la grande. Funciona en un Mac; el tiempo en tu iPhone está por ver."
        case .elements: "Simulado: junto con «Volver a medir», un escritorio pasa del 51 al 75 % de superficie con menos de 2 mm de error, y la pantalla del portátil queda plana y completa. Sin probar en un iPhone."
        case .thinParts: "Simulado: un balde pasa del 21 al 7 % de huecos. Combina bien con «Reconocer objetos», pero no con «Volver a medir con IA y fotos», que da mejor resultado sin esto. Actívalo antes de escanear."
        case .liveAI: "Mejora en simulaciones. Sin confirmar en tu iPhone."
        case .splatGuide: "Sin mejora clara todavía."
        }
    }
    var source: String {
        switch self {
        case .improve: "PromptDA (2025), PatchMatch estéreo (2011) y consenso entre vistas"
        case .dense: "PatchMatch estéreo (2011) y sus versiones en GPU, con implementación propia"
        case .multiview: "Depth Anything 3 (2025). La red grande es solo para uso no comercial"
        case .elements: "RF-DETR-Seg (2025), con reglas de forma propias"
        case .thinParts: "TSDF por direcciones (2019), con implementación propia"
        case .liveAI: "PromptDA (2025)"
        case .splatGuide: "3D Gaussian Splatting (2023)"
        }
    }
}

struct ExperimentView: View {
    let experiment: Experiment
    @State private var settings = ScanSettings.shared
    var body: some View {
        Form {
            Section { Text(experiment.detail) }
            Section("Qué sabemos") {
                Text(experiment.state)
                LabeledContent("Basado en") { Text(experiment.source).multilineTextAlignment(.trailing) }
            }
            Section {
                switch experiment {
                case .multiview:
                    Toggle("Ofrecerlo al terminar", isOn: $settings.multiview)
                    Toggle("Usar la red mediana (más rápida)", isOn: $settings.multiviewBase)
                case .dense:
                    Toggle("Hacerlo al terminar", isOn: $settings.denseEngine)
                case .improve:
                    Toggle("Ofrecerlo al terminar", isOn: $settings.improveWithAI)
                case .elements:
                    Toggle("Hacerlo al terminar", isOn: $settings.fixElements)
                case .thinParts:
                    Toggle("Usarlo al escanear objetos", isOn: $settings.splitSides)
                case .liveAI:
                    AIDepthOptions()
                case .splatGuide:
                    Text("Se activa al crear la escena, en «Guiar la geometría con el LiDAR».").font(.callout)
                }
            } footer: {
                switch experiment {
                case .dense, .elements: Text("Se hace solo al acabar un escaneo con fotos. Tarda minutos y se puede deshacer.")
                case .multiview, .improve: Text("Aparece como botón en el resultado, en «Opciones avanzadas». Tarda minutos y se puede deshacer.")
                default: EmptyView()
                }
            }
        }
        .navigationTitle(experiment.title)
        .navigationBarTitleDisplayMode(.inline)
    }
}

/// Encender la IA en directo, y qué hacer si se ha cerrado la app con ella.
struct AIDepthOptions: View {
    @State private var settings = ScanSettings.shared
    var body: some View {
        Toggle("Profundidad IA en directo", isOn: $settings.aiDepth)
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
        if settings.aiDepth || settings.improveWithAI {
            Picker("Modelo de profundidad", selection: $settings.aiModel) {
                ForEach(AIDepthModel.allCases) { Text($0.label).tag($0) }
            }
        }
    }
}
