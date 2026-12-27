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
    @State private var chrome = true
    /// Colocando las fotos para nuestro motor, y si ha salido.
    @State private var preparing = false
    @State private var finer = false
    @State private var step = PhotoTexture.Progress()
    @State private var passes = 1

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
                FullScreenViewer(title: "Modelo listo", chrome: $chrome) { TexturedViewer(url: result) } left: { EmptyView() } right: {
                    ShareModel(url: result, side: true)
                    if let ours { Button { opened = ours } label: { SideLabel(finer ? "Mejorar" : "Abrir", finer ? "wand.and.stars" : "ruler") }.accessibilityHint("Afinar con las fotos, medir, recortar o exportar") }
                } bottom: {
                    if preparing { HStack { ProgressView(); Text("Preparando las fotos para afinarlo…").font(.callout) }.padding(12).background(.regularMaterial, in: Capsule()) }
                }
                .buttonStyle(.plain)
            }
            if let errorText { Text(errorText).foregroundStyle(.red).padding().background(.thinMaterial) }
        }
        .navigationTitle("Escanear un objeto")
        .navigationDestination(item: $opened) { MeshResultView(result: $0) }
        .navigationBarTitleDisplayMode(.inline)
        .task { start() }
        .onDisappear {
            session?.cancel()
            if opened == nil { step.cancelled = true }
        }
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
                        Button(passes < 3 ? "Otra vuelta, más alta" : "Otra vuelta") { passes += 1; s.beginNewScanPass() }.buttonStyle(.bordered)
                        // Dándole la vuelta también sale por debajo. Una tela cambiaría de forma.
                        if !s.feedback.contains(.objectNotFlippable) { Button("Girar el objeto") { passes += 1; s.beginNewScanPassAfterFlip() }.buttonStyle(.bordered) }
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
        case .capturing:
            if s.feedback.contains(.movingTooFast) { "Más despacio" }
            else if s.feedback.contains(.environmentTooDark) || s.feedback.contains(.environmentLowLight) { "Hay poca luz: enciende más luces" }
            else if s.feedback.contains(.objectTooClose) { "Aléjate un poco" }
            else if s.feedback.contains(.objectTooFar) { "Acércate más" }
            else if s.feedback.contains(.outOfFieldOfView) { "El objeto se sale de la imagen" }
            else if s.userCompletedScanPass { passes < 3 ? "Vuelta \(passes) hecha. Con tres, a alturas distintas, sale mucho mejor. Gira el objeto solo si es rígido" : "Tres vueltas hechas" }
            else { "Vuelta \(passes): rodea el objeto despacio" }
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
            if let mesh = await Task.detached(priority: .userInitiated, operation: { try? PhotogrammetryReconstructor.adopt(made, folder: folder, arkit: false).0 }).value {
                // El modelo ya se puede ver; mientras, las fotos se preparan para afinarlo con nuestro motor.
                preparing = true
                try? Data("Modo objeto\n".utf8).write(to: folder.appending(path: "objeto.txt"))
                let step = step
                let ready = await Task.detached(priority: .userInitiated) { PhotogrammetryReconstructor.bringPhotos(made, from: folder.appending(path: "images"), folder: folder, mesh: mesh, step) }.value
                preparing = false
                finer = ready
                ours = ScanResult(mesh: mesh, folder: folder)
            }
        } catch {
            errorText = error.localizedDescription
        }
    }
}
#endif
