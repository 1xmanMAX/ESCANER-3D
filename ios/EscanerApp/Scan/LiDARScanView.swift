import ARKit
import RealityKit
import SwiftUI

struct LiDARScanView: View {
    let recordKeyframes: Bool
    /// Objeto o espacio. nil = preguntarlo antes de abrir la cámara.
    var object: Bool?
    @State private var chosen: Bool?
    /// Se crea al aparecer: SwiftUI repite el `init` de la vista cuando quiere, y con él crearía otra sesión y otra carpeta.
    @State private var session: LiDARScanSession?

    var body: some View {
        ZStack {
            if let session {
                LiDARScanContent(session: session)
            } else if kind == nil {
                question
            } else {
                ProgressView("Abriendo la cámara…")
            }
        }
        .navigationTitle(!recordKeyframes ? "Solo LiDAR" : kind == false ? "Escanear un espacio" : "Escanear un objeto")
        .navigationBarTitleDisplayMode(.inline)
        .task(id: chosen) {
            guard session == nil, let isObject = kind else { return }
            await Task.yield() // que la pantalla se dibuje antes
            ScanSettings.shared.objectMode = isObject // de aquí sale el detalle
            session = LiDARScanSession(voxelSize: ScanSettings.shared.scanVoxel, recordKeyframes: recordKeyframes, photos: recordKeyframes ? .dense : .sparse,
                                       object: isObject)
        }
    }

    private var kind: Bool? { object ?? chosen }

    private var question: some View {
        VStack(spacing: 16) {
            Text("¿Qué vas a escanear?").font(.title2.bold())
            Button { chosen = true } label: { Label("Un objeto que puedo rodear", systemImage: "cube.fill").frame(maxWidth: .infinity) }
            Button { chosen = false } label: { Label("Una habitación u otro espacio", systemImage: "sofa.fill").frame(maxWidth: .infinity) }
        }
        .buttonStyle(.borderedProminent)
        .controlSize(.large)
        .padding(24)
    }
}

private struct LiDARScanContent: View {
    let session: LiDARScanSession
    @State private var settings = ScanSettings.shared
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
                if session.recordKeyframes, !settings.showTechnical {
                    Label("\(session.keyframeCount) \(session.keyframeCount == 1 ? "foto" : "fotos")", systemImage: "camera.fill")
                        .font(.headline.monospacedDigit()).padding(10).background(.ultraThinMaterial, in: Capsule())
                }
                if settings.showTechnical {
                    HStack(spacing: 16) {
                        stat("Fotogramas", "\(session.framesIntegrated)")
                        stat("Bloques", "\(session.blockCount)")
                        stat("Memoria", String(format: "%.0f MB", session.memoryMB))
                        if session.markerCount > 0 { stat("Marcadores", "\(session.markerCount)") }
                        if session.recordKeyframes { stat("Fotos", "\(session.keyframeCount)") }
                    }
                    .padding(10)
                    .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 12))
                }
                if session.finished, !finishing {
                    VStack(spacing: 8) {
                        Text("Escaneo guardado. ¿Falta alguna parte o ha salido mal?").multilineTextAlignment(.center)
                        if session.canResume {
                            Button("Añadir más datos") {
                                ScanFolder(url: session.folder).markImproved(false) // al terminar otra vez, se vuelve a mejorar
                                session.addMoreData()
                            }.buttonStyle(.borderedProminent)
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
        .navigationDestination(item: $result) { r in MeshResultView(result: r, isNew: true) }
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
    /// Enseñar lo que ARKit va reconociendo.
    var showMesh = true
    func makeUIView(context: Context) -> ARView {
        let view = ARView(frame: .zero, cameraMode: .ar, automaticallyConfigureSession: false)
        view.session = session
        if showMesh { view.debugOptions.insert(.showSceneUnderstanding) }
        view.environment.sceneUnderstanding.options = []
        view.renderOptions = [.disableMotionBlur, .disableDepthOfField, .disablePersonOcclusion]
        return view
    }
    func updateUIView(_ uiView: ARView, context: Context) {}
}
