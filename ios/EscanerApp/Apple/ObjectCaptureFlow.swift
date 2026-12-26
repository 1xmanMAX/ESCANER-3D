import RealityKit
import SwiftUI

#if targetEnvironment(simulator)
/// Object Capture no existe en el simulador.
struct ObjectCaptureFlowView: View {
    static let isSupported = false
    var body: some View { ContentUnavailableView("No disponible en el simulador", systemImage: "viewfinder") }
}
#else
/// Captura guiada de Apple (RealityKit Object Capture, iOS 17+, iPhone/iPad con LiDAR).
/// `ObjectCaptureSession` detecta el objeto, guía las pasadas alrededor y guarda fotos HEIC con
/// profundidad LiDAR, gravedad y máscaras; luego `PhotogrammetrySession` reconstruye en el dispositivo.
@MainActor
struct ObjectCaptureFlowView: View {
    static var isSupported: Bool { ObjectCaptureSession.isSupported }
    @State private var session: ObjectCaptureSession?
    @State private var folder = ScanStorage.root // la de esta captura se crea en start()
    @State private var reconstructing = false
    @State private var ours: ScanResult?
    @State private var progress = 0.0
    @State private var result: URL?
    @State private var errorText: String?
    /// El mismo modelo como escaneo nuestro: medir, recortar, exportar…
    @State private var opened: ScanResult?

    var body: some View {
        ZStack(alignment: .bottom) {
            if let session, !reconstructing, result == nil {
                ObjectCaptureView(session: session).ignoresSafeArea()
                controls(session)
            } else if reconstructing {
                VStack(spacing: 12) {
                    ProgressView(value: progress)
                    Text("Reconstruyendo en el iPhone… \(Int(progress * 100)) %")
                }.padding()
            } else if let result {
                TexturedViewer(url: result).ignoresSafeArea(edges: .bottom)
                VStack(spacing: 16) {
                    Label("Modelo listo", systemImage: "checkmark.circle.fill").font(.title2)
                    if let ours { Button("Medir, recortar o exportar") { opened = ours }.buttonStyle(.borderedProminent) }
                    ShareLink("Compartir USDZ (AR Quick Look)", item: result)
                }.padding().background(.thinMaterial, in: RoundedRectangle(cornerRadius: 14)).padding()
            }
            if let errorText { Text(errorText).foregroundStyle(.red).padding().background(.thinMaterial) }
        }
        .navigationTitle("Escanear un objeto")
        .navigationDestination(item: $opened) { MeshResultView(result: $0) }
        .navigationBarTitleDisplayMode(.inline)
        .task { start() }
        .onDisappear { session?.cancel() }
    }

    @ViewBuilder
    private func controls(_ s: ObjectCaptureSession) -> some View {
        VStack(spacing: 8) {
            Text(hint(for: s)).padding(8).background(.thinMaterial, in: Capsule())
            HStack(spacing: 16) {
                switch s.state {
                case .ready:
                    Button("Detectar objeto") { _ = s.startDetecting() }.buttonStyle(.borderedProminent)
                case .detecting:
                    Button("Empezar captura") { s.startCapturing() }.buttonStyle(.borderedProminent)
                case .capturing:
                    if s.userCompletedScanPass {
                        Button("Otra pasada (más alta/baja)") { s.beginNewScanPass() }.buttonStyle(.bordered)
                        Button("Terminar") { s.finish() }.buttonStyle(.borderedProminent)
                    } else {
                        Text("\(s.numberOfShotsTaken) fotos").monospacedDigit()
                        // No hace falta la vuelta completa: con menos, el modelo sale solo por el lado visto.
                        if s.numberOfShotsTaken >= 20 { Button("Terminar ya") { s.finish() }.buttonStyle(.bordered) }
                    }
                case .completed:
                    ProgressView().onAppear { if !reconstructing { Task { await reconstruct() } } }
                case .failed(let e):
                    Text("Error: \(e.localizedDescription)")
                default:
                    ProgressView()
                }
            }
        }
        .padding(.bottom, 30)
    }

    private func hint(for s: ObjectCaptureSession) -> String {
        switch s.state {
        case .ready: "Apunta al objeto, sobre una superficie despejada"
        case .detecting: "Ajusta la caja al objeto"
        case .capturing: s.userCompletedScanPass ? "Pasada completa" : "Rodea el objeto despacio"
        case .finishing: "Guardando…"
        default: ""
        }
    }

    private func start() {
        guard ObjectCaptureSession.isSupported else {
            errorText = "Object Capture requiere un iPhone/iPad con LiDAR e iOS 17."
            return
        }
        guard session == nil else { return }
        folder = ScanStorage.newScanFolder(prefix: "objectcapture")
        for name in ["images", "checkpoint"] {
            try? FileManager.default.createDirectory(at: folder.appending(path: name, directoryHint: .isDirectory), withIntermediateDirectories: true)
        }
        let s = ObjectCaptureSession()
        var config = ObjectCaptureSession.Configuration()
        config.checkpointDirectory = folder.appending(path: "checkpoint", directoryHint: .isDirectory)
        config.isOverCaptureEnabled = true   // fotos extra que mejoran la reconstrucción
        s.start(imagesDirectory: folder.appending(path: "images", directoryHint: .isDirectory), configuration: config)
        session = s
    }

    private func reconstruct() async {
        reconstructing = true
        defer { reconstructing = false }
        do {
            let made = try await PhotogrammetryReconstructor.run(
                images: folder.appending(path: "images"), output: folder, ordered: true, object: true,
                checkpoint: folder.appending(path: "checkpoint")) { p in
                Task { @MainActor in progress = p }
            }
            result = made.model
            // Con LiDAR, el modelo de Apple ya sale a tamaño real.
            let folder = folder
            if let mesh = await Task.detached(priority: .userInitiated, operation: { try? PhotogrammetryReconstructor.adopt(made, folder: folder, arkit: false).0 }).value { ours = ScanResult(mesh: mesh, folder: folder) }
        } catch {
            errorText = error.localizedDescription
        }
    }
}
#endif
