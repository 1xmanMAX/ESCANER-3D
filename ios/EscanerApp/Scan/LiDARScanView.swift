import ARKit
import RealityKit
import SwiftUI

struct LiDARScanView: View {
    let recordKeyframes: Bool
    /// Se crea al aparecer: SwiftUI repite el `init` de la vista cuando quiere, y con él crearía otra sesión y otra carpeta.
    @State private var session: LiDARScanSession?

    var body: some View {
        ZStack {
            if let session { LiDARScanContent(session: session, recordKeyframes: recordKeyframes) } else { ProgressView("Abriendo la cámara…") }
        }
        .navigationTitle(recordKeyframes ? "Alta calidad" : "Sencillo")
        .navigationBarTitleDisplayMode(.inline)
        .task {
            guard session == nil else { return }
            await Task.yield() // que la pantalla se dibuje antes
            // El modo LiDAR también guarda fotos, menos: sin ellas la malla solo tendría un color por vértice.
            session = LiDARScanSession(voxelSize: ScanSettings.shared.scanVoxel, recordKeyframes: true, photos: recordKeyframes ? .dense : .sparse,
                                       object: ScanSettings.shared.objectMode)
        }
    }
}

private struct LiDARScanContent: View {
    let session: LiDARScanSession
    let recordKeyframes: Bool
    @State private var result: ScanResult?
    @State private var finishing = false

    var body: some View {
        ZStack(alignment: .bottom) {
            ARPreview(session: session.arSession).ignoresSafeArea()
            VStack(spacing: 12) {
                if !session.trackingMessage.isEmpty {
                    Text(session.trackingMessage).padding(8).background(.thinMaterial, in: Capsule())
                }
                if let reason = session.stopReason {
                    Text(reason).font(.callout.bold()).foregroundStyle(.white).padding(10).background(.red, in: RoundedRectangle(cornerRadius: 10))
                } else if !session.advice.isEmpty {
                    Text(session.advice).padding(8).background(.yellow.opacity(0.85), in: Capsule()).foregroundStyle(.black)
                }
                if !session.aiStatus.isEmpty { Text(session.aiStatus).font(.caption).padding(6).background(.thinMaterial, in: Capsule()) }
                LivePreviewView(live: session.live)
                HStack(spacing: 16) {
                    stat("Frames", "\(session.framesIntegrated)")
                    stat("Bloques", "\(session.blockCount)")
                    stat("Memoria", String(format: "%.0f MB", session.memoryMB))
                    if session.markerCount > 0 { stat("Marcadores", "\(session.markerCount)") }
                    if session.recordKeyframes { stat("Fotos", "\(session.keyframeCount)") }
                }
                .padding(10)
                .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 12))
                if session.finished, !finishing {
                    VStack(spacing: 8) {
                        Text("Escaneo guardado. ¿Falta alguna parte o ha salido mal?").multilineTextAlignment(.center)
                        if session.canResume {
                            Button("Añadir más datos") { session.addMoreData() }.buttonStyle(.borderedProminent)
                            Text("Apunta primero a algo ya escaneado, para que reconozca el sitio.").font(.caption)
                        } else {
                            Text("No se puede continuar: el iPhone no llegó a memorizar bien el sitio.").font(.caption)
                        }
                    }
                    .padding(12)
                    .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 14))
                } else {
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
            }
            .padding(.bottom, 30)
        }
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
