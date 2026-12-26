import ARKit
import SwiftUI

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
        case .dense: "Con fotos y LiDAR reales de un coche de LEGO: 0,84 mm de error, frente a 1,52 del LiDAR; y el 83 % de la superficie a menos de 2 mm, frente al 50 %. Un solo objeto real medido por ahora. Sin probar en un iPhone."
        case .multiview: "Simulado, en un escritorio con portátil: 3,20 mm de error con el LiDAR; 1,44 con la red mediana y afinado; 1,10 con la grande. Funciona en un Mac; el tiempo en tu iPhone está por ver."
        case .elements: "Simulado: junto con «Volver a medir», un escritorio pasa del 51 al 75 % de superficie con menos de 2 mm de error, y la pantalla del portátil queda plana y completa. Sin probar en un iPhone."
        case .thinParts: "Simulado: un balde pasa del 21 al 7 % de huecos. Combina bien con «Reconocer objetos», pero no con «Mejorar todo», que da mejor resultado sin esto. Actívalo antes de escanear."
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

struct MethodsView: View {
    @State private var settings = ScanSettings.shared
    /// Modos que este dispositivo no admite. Se consulta después de dibujar: cargar RoomPlan y Object Capture cuesta.
    @State private var unavailable: Set<ScanMode> = []

    var body: some View {
        ScrollView {
            VStack(alignment: .leading, spacing: 22) {
                if !ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth) {
                    Label("Este dispositivo no tiene LiDAR: solo están disponibles los modos de fotos e IA.", systemImage: "info.circle").font(.callout).foregroundStyle(.secondary)
                }
                VStack(alignment: .leading, spacing: 10) {
                    Text("¿Qué vas a escanear?").font(.title3.bold())
                    Picker("Qué vas a escanear", selection: $settings.objectMode) {
                        Label("Objeto", systemImage: "cube").tag(true)
                        Label("Espacio", systemImage: "square.split.bottomrightquarter").tag(false)
                    }
                    .pickerStyle(.segmented)
                    Text(settings.objectMode ? "Algo que puedes rodear: una taza, un portátil, una silla. Máximo detalle a menos de 1,5 m."
                         : "Una mesa grande, una habitación o un patio. Hasta 4 m, con paredes y suelos rectos.").font(.caption).foregroundStyle(.secondary)
                }
                VStack(alignment: .leading, spacing: 12) {
                    Text("¿Con qué?").font(.title3.bold())
                    big(.hybrid, "Recomendado")
                    big(.photo, "Nuevo")
                    big(.lidar, nil)
                }
                section("Otras formas de escanear") {
                    ForEach([ScanMode.quick, .guided, .room]) { row($0) }
                    NavigationLink { Lazy { ProjectListView() } } label: {
                        MethodRow(title: "Proyecto por partes", detail: "Edificios o sitios grandes: varias secciones y varios días en el mismo sistema de medidas.", symbol: "building.2")
                    }
                    .disabled(!ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth))
                }
                section("Experimentales") {
                    ForEach(Experiment.available) { e in
                        NavigationLink { ExperimentView(experiment: e) } label: {
                            MethodRow(title: e.title, detail: e.detail, symbol: e.symbol, badge: isOn(e) ? "Activado" : nil)
                        }
                    }
                    row(.ai)
                }
            }
            .padding()
        }
        .navigationTitle("Escanear")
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

    private func isOn(_ e: Experiment) -> Bool { switch e { case .multiview: settings.multiview; case .dense: settings.denseEngine; case .improve: settings.improveWithAI; case .elements: settings.fixElements; case .thinParts: settings.splitSides; case .liveAI: settings.aiDepth; case .splatGuide: false } }

    private func big(_ mode: ScanMode, _ badge: String?) -> some View {
        NavigationLink(value: mode) {
            HStack(spacing: 14) {
                Image(systemName: mode.symbol).font(.title2).frame(width: 48, height: 48).background(.tint.opacity(0.15), in: RoundedRectangle(cornerRadius: 12))
                VStack(alignment: .leading, spacing: 3) {
                    HStack { Text(mode.title).font(.headline); if let badge { Badge(badge) } }
                    Text(mode.subtitle).font(.caption).foregroundStyle(.secondary).multilineTextAlignment(.leading)
                }
                Spacer(minLength: 0)
                Image(systemName: "chevron.right").foregroundStyle(.tertiary)
            }
            .padding(14)
            .background(Color(.secondarySystemBackground), in: RoundedRectangle(cornerRadius: 18))
        }
        .buttonStyle(.plain)
        .disabled(unavailable.contains(mode))
        .opacity(unavailable.contains(mode) ? 0.4 : 1)
    }

    private func row(_ mode: ScanMode) -> some View {
        NavigationLink(value: mode) { MethodRow(title: mode.title, detail: mode.subtitle, symbol: mode.symbol) }
            .disabled(unavailable.contains(mode))
            .opacity(unavailable.contains(mode) ? 0.4 : 1)
    }

    private func section<C: View>(_ title: String, @ViewBuilder _ content: () -> C) -> some View {
        VStack(alignment: .leading, spacing: 10) {
            Text(title).font(.title3.bold())
            VStack(spacing: 0) { content() }.buttonStyle(.plain).background(Color(.secondarySystemBackground), in: RoundedRectangle(cornerRadius: 18))
        }
    }
}

struct Badge: View {
    let text: String
    init(_ text: String) { self.text = text }
    var body: some View { Text(text).font(.caption2.bold()).padding(.horizontal, 7).padding(.vertical, 3).background(.tint.opacity(0.18), in: Capsule()) }
}

private struct MethodRow: View {
    let title: String, detail: String, symbol: String
    var badge: String?
    var body: some View {
        HStack(spacing: 14) {
            Image(systemName: symbol).font(.body).frame(width: 30)
            VStack(alignment: .leading, spacing: 2) {
                HStack { Text(title).font(.subheadline.weight(.semibold)); if let badge { Badge(badge) } }
                Text(detail).font(.caption).foregroundStyle(.secondary).multilineTextAlignment(.leading)
            }
            Spacer(minLength: 0)
            Image(systemName: "chevron.right").font(.caption).foregroundStyle(.tertiary)
        }
        .padding(.horizontal, 14).padding(.vertical, 12)
        .contentShape(Rectangle())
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
                    Toggle("Ofrecerlo al terminar", isOn: $settings.denseEngine)
                case .improve:
                    Toggle("Ofrecerlo al terminar", isOn: $settings.improveWithAI)
                case .elements:
                    Toggle("Ofrecerlo al terminar", isOn: $settings.fixElements)
                case .thinParts:
                    Toggle("Usarlo al escanear objetos", isOn: $settings.splitSides)
                case .liveAI:
                    AIDepthOptions()
                case .splatGuide:
                    Text("Se activa al crear la escena, en «Guiar la geometría con el LiDAR».").font(.callout)
                }
            } footer: { if [.multiview, .dense, .improve, .elements].contains(experiment) { Text("Aparece como botón en el resultado. Tarda minutos y se puede deshacer.") } }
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
