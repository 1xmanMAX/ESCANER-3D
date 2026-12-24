import ARKit
import RealityKit
import SwiftUI

struct LiDARScanView: View {
    let recordKeyframes: Bool
    @State private var session: LiDARScanSession
    @State private var result: ScanResult?
    @State private var finishing = false

    init(recordKeyframes: Bool) {
        self.recordKeyframes = recordKeyframes
        _session = State(initialValue: LiDARScanSession(
            voxelSize: ScanSettings.shared.quality.voxelSize, recordKeyframes: recordKeyframes))
    }

    var body: some View {
        ZStack(alignment: .bottom) {
            ARPreview(session: session.arSession).ignoresSafeArea()
            VStack(spacing: 12) {
                if !session.trackingMessage.isEmpty {
                    Text(session.trackingMessage).padding(8).background(.thinMaterial, in: Capsule())
                }
                HStack(spacing: 16) {
                    stat("Frames", "\(session.framesIntegrated)")
                    stat("Bloques", "\(session.blockCount)")
                    stat("Memoria", String(format: "%.0f MB", session.memoryMB))
                    if session.markerCount > 0 { stat("Marcadores", "\(session.markerCount)") }
                    if recordKeyframes { stat("Fotos", "\(session.keyframeCount)") }
                }
                .padding(10)
                .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 12))
                HStack(spacing: 24) {
                    Button(session.isScanning ? "Pausa" : "Continuar") {
                        session.isScanning ? session.pause() : session.start()
                    }
                    .buttonStyle(.bordered)
                    Button {
                        finishing = true
                        Task {
                            let (mesh, folder) = await session.finish()
                            finishing = false
                            if let mesh { result = ScanResult(mesh: mesh, folder: folder) }
                        }
                    } label: {
                        if finishing { ProgressView() } else { Text("Terminar") }
                    }
                    .buttonStyle(.borderedProminent)
                    .disabled(finishing || session.framesIntegrated == 0)
                }
            }
            .padding(.bottom, 30)
        }
        .navigationTitle(recordKeyframes ? "LiDAR + Fotos" : "LiDAR")
        .navigationBarTitleDisplayMode(.inline)
        .onAppear { session.start() }
        .onDisappear { session.stop() }
        .navigationDestination(item: $result) { r in MeshResultView(result: r) }
    }

    private func stat(_ title: String, _ value: String) -> some View {
        VStack {
            Text(value).font(.headline.monospacedDigit())
            Text(title).font(.caption2).foregroundStyle(.secondary)
        }
    }
}

struct ScanResult: Identifiable, Hashable {
    let id = UUID()
    let mesh: ScanMesh
    let folder: URL
    static func == (a: Self, b: Self) -> Bool { a.id == b.id }
    func hash(into h: inout Hasher) { h.combine(id) }
}

/// Vista de cámara AR con la malla de reconstrucción de ARKit como guía de cobertura.
struct ARPreview: UIViewRepresentable {
    let session: ARSession
    func makeUIView(context: Context) -> ARView {
        let view = ARView(frame: .zero, cameraMode: .ar, automaticallyConfigureSession: false)
        view.session = session
        view.debugOptions.insert(.showSceneUnderstanding)
        view.environment.sceneUnderstanding.options = []
        view.renderOptions = [.disableMotionBlur, .disableDepthOfField, .disablePersonOcclusion]
        return view
    }
    func updateUIView(_ uiView: ARView, context: Context) {}
}
