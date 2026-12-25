import RoomPlan
import SwiftUI

/// RoomPlan (iOS 16+, LiDAR): escaneo paramétrico de habitaciones. Devuelve paredes, puertas,
/// ventanas y muebles como cajas con medidas reales, exportables a USDZ (y a JSON con las dimensiones).
struct RoomScanView: View {
    @State private var controller = RoomScanController()

    var body: some View {
        ZStack(alignment: .bottom) {
            RoomCaptureRepresentable(controller: controller).ignoresSafeArea()
            VStack(spacing: 10) {
                if let summary = controller.summary { Text(summary).padding(8).background(.thinMaterial, in: RoundedRectangle(cornerRadius: 10)) }
                if let url = controller.exported {
                    ShareLink("Compartir USDZ", item: url).buttonStyle(.borderedProminent)
                } else if controller.scanning {
                    Button("Terminar") { controller.stop() }.buttonStyle(.borderedProminent)
                }
            }
            .padding(.bottom, 30)
        }
        .navigationTitle("Habitación (RoomPlan)")
        .navigationBarTitleDisplayMode(.inline)
        .onAppear { controller.start() }
        .onDisappear { controller.stop() }
    }
}

@Observable
final class RoomScanController: NSObject, RoomCaptureViewDelegate {
    let view = RoomCaptureView(frame: .zero)
    private(set) var scanning = false
    private(set) var exported: URL?
    private(set) var summary: String?
    @ObservationIgnored private lazy var folder = ScanStorage.newScanFolder(prefix: "habitacion")

    override init() {
        super.init()
        view.delegate = self
    }

    required init?(coder: NSCoder) { fatalError("no se usa") }
    func encode(with coder: NSCoder) {}

    func start() {
        guard RoomCaptureSession.isSupported, !scanning else { return }
        view.captureSession.run(configuration: RoomCaptureSession.Configuration())
        scanning = true
    }

    func stop() {
        guard scanning else { return }
        view.captureSession.stop()
        scanning = false
    }

    func captureView(shouldPresent roomDataForProcessing: CapturedRoomData, error: Error?) -> Bool { true }

    func captureView(didPresent processedResult: CapturedRoom, error: Error?) {
        let url = folder.appending(path: "habitacion.usdz")
        do {
            try processedResult.export(to: url, exportOptions: .parametric)
            if let json = try? JSONEncoder().encode(processedResult) {
                try? json.write(to: folder.appending(path: "habitacion.json"))
            }
            exported = url
            let area = processedResult.floors.reduce(Float(0)) { $0 + $1.dimensions.x * $1.dimensions.y }
            summary = "\(processedResult.walls.count) paredes · \(processedResult.doors.count) puertas · " +
                "\(processedResult.windows.count) ventanas · \(processedResult.objects.count) muebles" +
                (area > 0 ? String(format: " · %.1f m²", area) : "")
        } catch {
            summary = "Error al exportar: \(error.localizedDescription)"
        }
    }
}

private struct RoomCaptureRepresentable: UIViewRepresentable {
    let controller: RoomScanController
    func makeUIView(context: Context) -> RoomCaptureView { controller.view }
    func updateUIView(_ uiView: RoomCaptureView, context: Context) {}
}
