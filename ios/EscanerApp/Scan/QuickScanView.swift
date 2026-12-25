import SwiftUI

/// Escaneo rápido: unos segundos de grabación y se entrena un Gaussian Splat, enseñándolo mientras mejora.
/// Vale con el frente: la vista se limita a lo grabado.
struct QuickScanView: View {
    private enum Phase { case aiming, recording, closing, training, failed }
    private let seconds = 12.0

    @State private var session: LiDARScanSession?
    @State private var phase = Phase.aiming
    @State private var recorded = 0.0
    @State private var folder: URL?
    @State private var trainer = SplatTrainer()
    @State private var shown: URL?
    @State private var camera: SplatCamera?
    @State private var viewError: String?
    @State private var job: Task<Void, Never>?

    var body: some View {
        Group {
            switch phase {
            case .aiming, .recording, .closing: capture
            case .training: training
            case .failed: ContentUnavailableView("No se han grabado suficientes fotos", systemImage: "exclamationmark.triangle",
                                                 description: Text("Mueve el iPhone despacio de un lado a otro mientras grabas, con buena luz."))
            }
        }
        .navigationTitle("Escaneo rápido")
        .navigationBarTitleDisplayMode(.inline)
        .task {
            guard session == nil, phase == .aiming else { return }
            await Task.yield()
            let s = LiDARScanSession(voxelSize: 0.005, recordKeyframes: true, photos: .quick)
            session = s
            s.start()
            s.pause() // cámara abierta, sin grabar todavía
        }
        .onDisappear {
            job?.cancel()
            session?.stop()
            trainer.cancel()
            UIApplication.shared.isIdleTimerDisabled = false
        }
    }

    @ViewBuilder private var capture: some View {
        ZStack(alignment: .bottom) {
            if let session { ARPreview(session: session.arSession).ignoresSafeArea() } else { ProgressView("Abriendo la cámara…").frame(maxHeight: .infinity) }
            VStack(spacing: 14) {
                if phase == .recording, let a = session?.advice, !a.isEmpty {
                    Text(a).padding(8).background(.yellow.opacity(0.85), in: Capsule()).foregroundStyle(.black)
                }
                if let m = session?.trackingMessage, !m.isEmpty { Text(m).padding(8).background(.thinMaterial, in: Capsule()) }
                switch phase {
                case .aiming:
                    Text("Colócate a medio metro o un metro. Al grabar, muévete despacio de lado a lado y de arriba abajo, siempre apuntando al objeto.")
                        .font(.callout).multilineTextAlignment(.center).padding(10).background(.thinMaterial, in: RoundedRectangle(cornerRadius: 12))
                    Button { job = Task { await record() } } label: { Image(systemName: "record.circle").font(.system(size: 72)) }
                        .tint(.red).disabled(session == nil || session?.trackingMessage.isEmpty == false)
                case .recording:
                    ProgressView(value: min(recorded, seconds), total: seconds).tint(.red)
                    Text("\(max(0, Int((seconds - recorded).rounded(.up)))) s · \(session?.keyframeCount ?? 0) fotos").font(.title2.monospacedDigit().bold())
                default:
                    ProgressView("Preparando…").padding().background(.thinMaterial, in: RoundedRectangle(cornerRadius: 12))
                }
            }
            .padding(.horizontal, 24).padding(.bottom, 30)
        }
    }

    @ViewBuilder private var training: some View {
        ZStack(alignment: .bottom) {
            if let shown {
                SplatMetalView(url: shown, error: $viewError, camera: camera, fps: trainer.state == .running ? 15 : 60)
                    .ignoresSafeArea(edges: .bottom)
            } else if trainer.state == .running {
                ProgressView("Generando la primera versión…").frame(maxHeight: .infinity)
            }
            VStack(spacing: 8) {
                switch trainer.state {
                case .running:
                    ProgressView(value: trainer.fraction)
                    Text("\(trainer.stageText) · paso \(trainer.progress.iter) de \(trainer.progress.total) · \(Int(trainer.progress.elapsed_s)) s").font(.caption.monospacedDigit())
                    Text("Va mejorando solo. No bloquees el iPhone.").font(.caption2).foregroundStyle(.secondary)
                case .finished(let url):
                    HStack {
                        ShareLink(item: url) { Label("Compartir", systemImage: "square.and.arrow.up") }.buttonStyle(.bordered)
                        if let folder { NavigationLink("Mejorar calidad") { SplatTrainView(scanFolder: folder) }.buttonStyle(.borderedProminent) }
                    }
                case .failed(let message): Text("Error: \(message)").font(.caption).foregroundStyle(.red)
                default: EmptyView()
                }
            }
            .padding(12).frame(maxWidth: .infinity).background(.thinMaterial, in: RoundedRectangle(cornerRadius: 14)).padding()
        }
        .task {
            // Ir enseñando cada versión parcial.
            while !Task.isCancelled, trainer.state == .running {
                if let folder, let url = await Task.detached(operation: { SplatTrainer.latestPartial(folder) }).value, url != shown { shown = url }
                try? await Task.sleep(for: .seconds(1))
            }
            if case .finished(let url) = trainer.state { shown = url }
        }
    }

    private func record() async {
        guard let session else { return }
        phase = .recording
        UIApplication.shared.isIdleTimerDisabled = true
        session.resume()
        while recorded < seconds, session.stopReason == nil {
            try? await Task.sleep(for: .milliseconds(100))
            if Task.isCancelled { return }
            if session.trackingMessage.isEmpty { recorded += 0.1 } // sin seguimiento no cuenta
        }
        phase = .closing
        let (_, url) = await session.finish()
        guard !Task.isCancelled else { return }
        guard ScanFolder(url: url).hasDataset, session.keyframeCount >= 8 else { phase = .failed; return }
        folder = url
        camera = SplatCamera(dataset: url.appending(path: "dataset"))
        self.session = nil // liberar cámara y volumen antes de entrenar
        trainer.start(scanFolder: url, preset: .quick, pruneWithLiDAR: true, useLiDARGuide: false)
        phase = .training
    }
}
