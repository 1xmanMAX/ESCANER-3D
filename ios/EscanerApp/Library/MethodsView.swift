import ARKit
import SwiftUI

/// Adónde lleva cada tarjeta de «Crear».
private enum CreateOption: Hashable {
    case object, space, photo3D, tour, projects, dual
    case other(ScanMode)
}

/// Pantalla principal: se elige lo que se quiere conseguir, no la tecnología.
struct MethodsView: View {
    /// Modos que este dispositivo no admite. Se consulta después de dibujar: cargar RoomPlan y Object Capture cuesta.
    @State private var unavailable: Set<ScanMode> = []
    @State private var showOthers = false
    @State private var dualOK = false
    private static let hasLiDAR = ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth)

    var body: some View {
        ScrollView {
            VStack(alignment: .leading, spacing: 14) {
                Text("¿Qué quieres hacer?").font(.title2.bold()).accessibilityAddTraits(.isHeader)
                if !Self.hasLiDAR {
                    Label("Este dispositivo no tiene LiDAR. Puedes escanear con «Solo fotos».", systemImage: "info.circle").font(.callout).foregroundStyle(.secondary)
                }
                card(.object, "Escanear un objeto", "Rodéalo con el iPhone y quédate con su forma: una taza, una silla, una escultura.", "cube.fill", .blue, enabled: Self.hasLiDAR)
                card(.space, "Escanear un espacio", "Recorre una habitación, un patio o una fachada. Sale con sus medidas.", "sofa.fill", .green, enabled: Self.hasLiDAR)
                card(.other(.photo), "Solo fotos", "Sin LiDAR: haz fotos alrededor, o trae las tuyas o un vídeo, y sale el modelo 3D. Mejor de 30 a 60.", "camera.fill", .indigo)
                card(.photo3D, "Foto 3D", "Enmarca a una persona o un objeto y muévete un poco alrededor. Queda en 3D, con el fondo detrás como un mural.", "person.crop.rectangle.fill", .purple, enabled: Self.hasLiDAR)
                card(.tour, "Recorrido 360", "Camina por un pasillo o una casa y luego recórrelo mirando a todas partes, como en Street View.", "pano.fill", .orange, enabled: Self.hasLiDAR)
                DisclosureGroup(isExpanded: $showOthers) {
                    VStack(spacing: 0) {
                        NavigationLink(value: CreateOption.dual) {
                            MethodRow(title: "Espacio con las dos cámaras", detail: "A prueba. La gran angular llega a rincones que la principal no ve, para que quede menos superficie sin foto.", symbol: "camera.on.rectangle")
                        }
                        .disabled(!dualOK)
                        .opacity(dualOK ? 1 : 0.4)
                        ForEach([ScanMode.lidar, .quick, .guided, .room]) { row($0) }
                        NavigationLink(value: CreateOption.projects) {
                            MethodRow(title: "Proyecto por partes", detail: "Edificios o sitios grandes: varias zonas y varios días en un mismo modelo.", symbol: "building.2")
                        }
                        .disabled(!Self.hasLiDAR)
                        .opacity(Self.hasLiDAR ? 1 : 0.4)
                        row(.ai)
                    }
                    .buttonStyle(.plain)
                } label: { Text("Otras formas").font(.headline).foregroundStyle(.primary) }
                .padding(14)
                .background(Color(.secondarySystemBackground), in: RoundedRectangle(cornerRadius: 18))
                .padding(.top, 6)
            }
            .padding()
        }
        .navigationTitle("Crear")
        .task {
            try? await Task.sleep(for: .milliseconds(300))
            dualOK = DualCamera.isSupported
            for mode in ScanMode.allCases where !mode.isAvailable { unavailable.insert(mode); await Task.yield() }
        }
        .navigationDestination(for: CreateOption.self) { option in
            switch option {
            case .object: ObjectScanChooser()
            case .space: LiDARScanView(recordKeyframes: true, object: false)
            case .photo3D: Lazy { Photo3DCaptureView() }
            case .tour: Lazy { TourCaptureView() }
            case .dual: Lazy { DualScanView() }
            case .projects: Lazy { ProjectListView() }
            case .other(let mode): destination(mode)
            }
        }
    }

    @ViewBuilder private func destination(_ mode: ScanMode) -> some View {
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

    private func card(_ option: CreateOption, _ title: String, _ detail: String, _ symbol: String, _ color: Color, enabled: Bool = true) -> some View {
        NavigationLink(value: option) { CreateCard(title: title, detail: detail, symbol: symbol, color: color) }
            .buttonStyle(.plain)
            .disabled(!enabled)
            .opacity(enabled ? 1 : 0.4)
    }

    private func row(_ mode: ScanMode) -> some View {
        NavigationLink(value: CreateOption.other(mode)) { MethodRow(title: mode.title, detail: mode.subtitle, symbol: mode.symbol) }
            .disabled(unavailable.contains(mode))
            .opacity(unavailable.contains(mode) ? 0.4 : 1)
    }
}

private struct CreateCard: View {
    let title: String, detail: String, symbol: String
    let color: Color
    @Environment(\.dynamicTypeSize) private var typeSize
    /// Crece con el tamaño de letra.
    @ScaledMetric(relativeTo: .title) private var side: CGFloat = 76

    var body: some View {
        // Con letra muy grande, el dibujo encima para dejar todo el ancho al texto.
        let layout = typeSize.isAccessibilitySize ? AnyLayout(VStackLayout(alignment: .leading, spacing: 12)) : AnyLayout(HStackLayout(spacing: 16))
        layout {
            Image(systemName: symbol)
                .font(.largeTitle)
                .foregroundStyle(.white)
                .frame(width: side, height: side)
                .background(color.gradient, in: RoundedRectangle(cornerRadius: 18))
                .accessibilityHidden(true)
            VStack(alignment: .leading, spacing: 4) {
                Text(title).font(.title3.bold())
                Text(detail).font(.subheadline).foregroundStyle(.secondary)
            }
            .multilineTextAlignment(.leading)
            .frame(maxWidth: .infinity, alignment: .leading)
        }
        .padding(16)
        .background(Color(.secondarySystemBackground), in: RoundedRectangle(cornerRadius: 24))
        .contentShape(Rectangle())
        .accessibilityElement(children: .combine)
    }
}

struct Badge: View {
    let text: String
    init(_ text: String) { self.text = text }
    var body: some View { Text(text).font(.caption2.bold()).padding(.horizontal, 7).padding(.vertical, 3).background(.tint.opacity(0.18), in: Capsule()) }
}

private struct MethodRow: View {
    let title: String, detail: String, symbol: String
    var body: some View {
        HStack(spacing: 14) {
            Image(systemName: symbol).font(.body).frame(width: 30)
            VStack(alignment: .leading, spacing: 2) {
                Text(title).font(.subheadline.weight(.semibold))
                Text(detail).font(.caption).foregroundStyle(.secondary).multilineTextAlignment(.leading)
            }
            Spacer(minLength: 0)
            Image(systemName: "chevron.right").font(.caption).foregroundStyle(.tertiary)
        }
        .padding(.vertical, 12)
        .contentShape(Rectangle())
    }
}
