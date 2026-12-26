import ARKit
import SwiftUI

/// Lleva la cuenta de hacia dónde se ha mirado en cada parada, para decir qué hacer a continuación.
@MainActor @Observable final class TourGuide {
    static let sectors = 12
    /// Lados ya vistos en la parada actual.
    private(set) var seen: Set<Int> = []
    /// Paradas con la vuelta completa.
    private(set) var done = 0
    /// Hacia dónde se mira ahora (0 a 1).
    private(set) var heading = 0.0
    private(set) var turning = true
    /// Metros desde la última parada.
    private(set) var walked: Float = 0
    @ObservationIgnored private var center: SIMD3<Float>?
    @ObservationIgnored private var recent: [(time: TimeInterval, position: SIMD3<Float>)] = []
    @ObservationIgnored private let tap = UINotificationFeedbackGenerator()

    var message: String {
        if turning { return seen.count < 3 ? "Gira despacio sobre ti mismo, sin moverte del sitio" : "Sigue girando hasta cerrar el círculo" }
        return walked < 1.5 ? "¡Hecho! Ahora camina despacio unos 2 metros" : "Buen sitio: párate y gira otra vez, o termina"
    }

    func update(_ camera: simd_float4x4, time: TimeInterval) {
        let p = SIMD3(camera.columns.3.x, camera.columns.3.y, camera.columns.3.z), f = -SIMD3(camera.columns.2.x, camera.columns.2.y, camera.columns.2.z)
        let c = center ?? p
        if center == nil { center = p }
        walked = simd_length(SIMD2(p.x - c.x, p.z - c.z))
        recent.append((time, p))
        recent.removeAll { time - $0.time > 1 }
        // Mirando muy arriba o muy abajo no hay rumbo.
        guard abs(f.y) < 0.8 else { return }
        heading = Double(atan2(f.x, -f.z) / (2 * .pi) + 0.5)
        let sector = min(Self.sectors - 1, Int(heading * Double(Self.sectors)))
        if turning {
            // Un paso de más al girar es normal. Si se ha ido andando sin acabar, esta parada se queda como esté.
            if walked > 1.2 { turning = false; return }
            if walked < 0.7 { seen.insert(sector) }
            if seen.count >= Self.sectors - 1 {
                (turning, done) = (false, done + 1)
                tap.notificationOccurred(.success)
            }
        } else if walked > 1.5, let old = recent.first, time - old.time > 0.8, simd_distance(old.position, p) < 0.25 {
            // Se ha parado: otra parada.
            (center, seen, turning, walked) = (p, [sector], true, 0)
        }
    }
}

struct TourCaptureView: View {
    @State private var session: LiDARScanSession?
    @State private var guide = TourGuide()
    @State private var maker = PanoramaMaker()
    @State private var working = false
    @State private var ready: URL?
    @State private var problem: String?
    /// Ya se ha enseñado el resultado: al volver de él se sale también de aquí, sin reabrir la cámara.
    @State private var shown = false
    @Environment(\.dismiss) private var dismiss

    var body: some View {
        ZStack(alignment: .bottom) {
            if working || problem != nil {
                PanoramaWorkView(maker: maker, problem: problem, title: "Preparando el recorrido")
            } else if let session {
                ARPreview(session: session.arSession, showMesh: false).ignoresSafeArea()
                VStack(spacing: 14) {
                    if let text = session.stopReason ?? (session.trackingMessage.isEmpty ? nil : session.trackingMessage) {
                        Text(text).font(.callout.bold()).padding(10).background(.yellow.opacity(0.9), in: Capsule()).foregroundStyle(.black)
                    } else if session.advice == "Muévete más despacio" || session.advice.hasPrefix("Hay poca luz") {
                        Text(session.advice).font(.callout.bold()).padding(10).background(.yellow.opacity(0.9), in: Capsule()).foregroundStyle(.black)
                    }
                    TourRing(guide: guide).frame(width: 150, height: 150)
                    Text(guide.message).font(.headline).multilineTextAlignment(.center).padding(12).background(.regularMaterial, in: RoundedRectangle(cornerRadius: 14))
                    Text("\(guide.done) \(guide.done == 1 ? "vuelta" : "vueltas") · \(session.keyframeCount) fotos").font(.caption.monospacedDigit()).padding(6).background(.thinMaterial, in: Capsule())
                    Button("Terminar") { finish(session) }.buttonStyle(.borderedProminent).controlSize(.large).disabled(session.keyframeCount < 8)
                }
                .padding(.horizontal)
                .padding(.bottom, 30)
            } else {
                ProgressView("Abriendo la cámara…")
            }
        }
        .navigationTitle("Recorrido 360")
        .navigationBarTitleDisplayMode(.inline)
        .toolbar(.hidden, for: .tabBar)
        .task {
            guard session == nil, !shown, problem == nil else { return }
            await Task.yield()
            let s = LiDARScanSession(voxelSize: 0.02, recordKeyframes: true, photos: .tour, folder: ScanStorage.newScanFolder(prefix: "recorrido"))
            session = s
            s.start()
            while !Task.isCancelled, session != nil {
                if let frame = s.arSession.currentFrame, case .normal = frame.camera.trackingState { guide.update(frame.camera.transform, time: frame.timestamp) }
                try? await Task.sleep(for: .milliseconds(100))
            }
        }
        .onChange(of: ready) { if shown, ready == nil { dismiss() } }
        .onDisappear { session?.stop(); if ready == nil { maker.cancel() } }
        .navigationDestination(item: $ready) { TourScreen(folder: $0) }
    }

    private func finish(_ s: LiDARScanSession) {
        working = true
        Task {
            let (mesh, folder) = await s.finish()
            session = nil // suelta la cámara y la memoria
            guard let mesh else { (problem, working) = ("No se ha medido ninguna superficie. Vuelve a intentarlo más despacio.", false); return }
            if await maker.make(.tour, mesh: mesh, folder: folder) { (shown, ready) = (true, folder) } else { problem = maker.failure ?? "Cancelado. Las fotos se han guardado en la biblioteca." }
            working = false
        }
    }
}

/// Círculo que se va cerrando al girar, con una marca hacia donde se mira.
private struct TourRing: View {
    let guide: TourGuide
    var body: some View {
        ZStack {
            Circle().fill(.black.opacity(0.35))
            ForEach(0..<TourGuide.sectors, id: \.self) { i in
                let n = Double(TourGuide.sectors)
                Circle().trim(from: Double(i) / n + 0.008, to: Double(i + 1) / n - 0.008)
                    .stroke(guide.seen.contains(i) ? Color.green : .white.opacity(0.35), style: StrokeStyle(lineWidth: 12, lineCap: .butt))
                    .padding(10)
            }
            Circle().fill(.white).frame(width: 14, height: 14).offset(x: 65).rotationEffect(.degrees(guide.heading * 360))
        }
        .rotationEffect(.degrees(-90 - guide.heading * 360)) // se mira siempre hacia arriba del dibujo
        .overlay { Image(systemName: guide.turning ? "arrow.clockwise" : "figure.walk").font(.largeTitle.bold()).foregroundStyle(.white) }
        .overlay { if !guide.turning { Text(String(format: "%.1f m", guide.walked)).font(.title2.bold().monospacedDigit()).foregroundStyle(.white).offset(y: 34) } }
        .accessibilityElement()
        .accessibilityLabel("\(guide.seen.count) de \(TourGuide.sectors) lados vistos")
    }
}

/// Espera mientras se prepara un recorrido o una foto 3D.
struct PanoramaWorkView: View {
    let maker: PanoramaMaker
    let problem: String?
    let title: String
    var body: some View {
        if let problem {
            ContentUnavailableView("No ha salido", systemImage: "exclamationmark.triangle", description: Text(problem))
        } else {
            VStack(spacing: 16) {
                Text(title).font(.title2.bold())
                ProgressView(value: maker.progress).padding(.horizontal, 30)
                Text(maker.stage).foregroundStyle(.secondary)
                Label("Deja la app abierta: puede tardar un par de minutos.", systemImage: "hourglass").font(.callout)
                Button("Cancelar") { maker.cancel() }.buttonStyle(.bordered)
            }
            .multilineTextAlignment(.center)
            .padding()
            .frame(maxWidth: .infinity, maxHeight: .infinity)
        }
    }
}
