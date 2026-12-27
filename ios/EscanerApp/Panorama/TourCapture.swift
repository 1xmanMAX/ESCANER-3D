import ARKit
import SwiftUI

/// Lleva la cuenta de qué se ha FOTOGRAFIADO en cada parada, para decir qué hacer a continuación.
@MainActor @Observable final class TourGuide {
    static let sectors = 12
    /// A la altura de los ojos, hacia arriba y hacia abajo.
    enum Row: Int, CaseIterable { case level, up, down }
    /// Lados con foto en la parada actual, por fila.
    private(set) var seen: [Set<Int>] = [[], [], []]
    /// Paradas con las tres vueltas.
    private(set) var done = 0
    /// Hacia dónde se mira ahora (0 a 1) y en qué fila.
    private(set) var heading = 0.0
    private(set) var row = Row.level
    private(set) var turning = true
    /// Metros desde la última parada.
    private(set) var walked: Float = 0
    /// Con la ultra gran angular, hacia arriba y hacia abajo bastan cuatro fotos: cada una vale por tres tramos.
    @ObservationIgnored var ultra = false
    @ObservationIgnored private var center: SIMD3<Float>?
    @ObservationIgnored private var recent: [(time: TimeInterval, position: SIMD3<Float>)] = []
    @ObservationIgnored private var photos = 0
    @ObservationIgnored private let tap = UINotificationFeedbackGenerator()
    @ObservationIgnored private let shutter = UIImpactFeedbackGenerator(style: .light)

    private func full(_ r: Row) -> Bool { seen[r.rawValue].count >= Self.sectors - 1 }
    /// La vuelta que toca.
    var wanted: Row { Row.allCases.first { !full($0) } ?? .level }

    var message: String {
        guard turning else { return walked < 1.5 ? "¡Hecho! Ahora camina despacio unos 2 metros" : "Buen sitio: párate y gira otra vez, o termina" }
        if walked > 0.4 { return "Te has separado del punto de giro: vuelve un paso atrás" }
        switch wanted {
        case .level: return seen[0].count < 3 ? "Gira despacio sobre ti mismo. Cada tramo se pone verde al hacer la foto" : "Sigue hasta que todo el círculo esté verde"
        case .up: return row == .up ? "Sigue girando, mirando hacia arriba" : "Ahora inclina el iPhone hacia el techo y da otra vuelta"
        case .down: return row == .down ? "Sigue girando, mirando hacia abajo" : "Por último, inclínalo hacia el suelo y da la última vuelta"
        }
    }

    /// `count`: fotos guardadas hasta ahora. Un lado solo cuenta cuando hay foto.
    func update(_ camera: simd_float4x4, time: TimeInterval, photos count: Int) {
        let p = SIMD3(camera.columns.3.x, camera.columns.3.y, camera.columns.3.z), f = -SIMD3(camera.columns.2.x, camera.columns.2.y, camera.columns.2.z)
        let c = center ?? p
        if center == nil { center = p }
        walked = simd_length(SIMD2(p.x - c.x, p.z - c.z))
        recent.append((time, p))
        recent.removeAll { time - $0.time > 1 }
        let shot = count > photos
        photos = count
        if shot { shutter.impactOccurred() }
        // Mirando casi recto hacia arriba o hacia abajo no hay rumbo.
        guard abs(f.y) < 0.95 else { return }
        row = f.y > 0.4 ? .up : f.y < -0.4 ? .down : .level
        heading = Double(atan2(f.x, -f.z) / (2 * .pi) + 0.5)
        let sector = min(Self.sectors - 1, Int(heading * Double(Self.sectors)))
        if turning {
            // Un paso de más al girar es normal. Si se ha ido andando sin acabar, esta parada se queda como esté.
            if walked > 1.2 { turning = false; return }
            guard shot, walked < 0.5 else { return }
            let before = wanted
            for k in ultra && row != .level ? [-1, 0, 1] : [0] { seen[row.rawValue].insert((sector + k + Self.sectors) % Self.sectors) }
            if Row.allCases.allSatisfy(full) {
                (turning, done) = (false, done + 1)
                tap.notificationOccurred(.success)
            } else if wanted != before { tap.notificationOccurred(.success) }
        } else if walked > 1.5, let old = recent.first, time - old.time > 0.8, simd_distance(old.position, p) < 0.25 {
            // Se ha parado: otra parada.
            (center, seen, turning, walked) = (p, [[], [], []], true, 0)
        }
    }
}

struct TourCaptureView: View {
    @State private var session: LiDARScanSession?
    @State private var dual: DualTour?
    @State private var sphere = SphereGuide()
    @State private var box = UltraPreview.Box()
    @State private var leaving = false
    /// Con una sola cámara y ARKit, si las dos dan problemas.
    @State private var single = false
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
            } else if let dual {
                UltraPreview(camera: dual.camera, box: box).ignoresSafeArea()
                SphereOverlay(guide: sphere, shooting: dual.shooting) { box.screen($0) }.ignoresSafeArea()
                VStack(spacing: 14) {
                    if let warning = dual.stopped ?? dual.warning { Text(warning).font(.callout.bold()).multilineTextAlignment(.center).padding(10).background(.yellow.opacity(0.9), in: Capsule()).foregroundStyle(.black) }
                    Text(dual.shooting ? "Quieto, haciendo las fotos…" : sphere.message).font(.headline).multilineTextAlignment(.center).padding(12).background(.regularMaterial, in: RoundedRectangle(cornerRadius: 14))
                    ProgressView(value: Double(sphere.targets.count - sphere.left), total: Double(max(1, sphere.targets.count))).tint(.green).frame(width: 220).accessibilityLabel("Fotos de este punto")
                    Button("Terminar") { if sphere.canFinish { finish(dual) } else { leaving = true } }
                        .buttonStyle(.borderedProminent).controlSize(.large).disabled(dual.photos < 8 || dual.shooting)
                }
                .padding(.horizontal)
                .padding(.bottom, 30)
                .confirmationDialog("Faltan \(sphere.left) puntos", isPresented: $leaving, titleVisibility: .visible) {
                    Button("Terminar así", role: .destructive) { finish(dual) }
                    Button("Seguir", role: .cancel) {}
                } message: { Text("Lo que no se fotografíe saldrá difuminado.") }
            } else if let session {
                ARPreview(session: session.arSession, showMesh: false).ignoresSafeArea()
                let advice = session.advice == "Muévete más despacio" || session.advice.hasPrefix("Hay poca luz") ? session.advice : nil
                controls(session.stopReason ?? (session.trackingMessage.isEmpty ? advice : session.trackingMessage), session.keyframeCount) { finish(session) }
            } else {
                ProgressView("Abriendo la cámara…")
            }
        }
        .navigationTitle("Recorrido 360")
        .navigationBarTitleDisplayMode(.inline)
        .toolbar(.hidden, for: .tabBar)
        .toolbar { if dual != nil, !working { Button("Una cámara") { dual?.close(); (dual, guide, sphere, single) = (nil, TourGuide(), SphereGuide(), true) } } }
        .task(id: single) {
            guard session == nil, dual == nil, !shown, problem == nil else { return }
            await Task.yield()
            if !single, let made = await DualTour.open() {
                if Task.isCancelled { made.close(); return }
                dual = made
                made.start { [sphere] camera, time, turn in
                    guard sphere.update(camera, time: time, turn: turn, lens: made.ultra, busy: made.shooting), !made.shooting else { return }
                    UIImpactFeedbackGenerator(style: .medium).impactOccurred()
                    Task { sphere.shot(await made.shoot()) }
                }
                return
            }
            let s = LiDARScanSession(voxelSize: 0.02, recordKeyframes: true, photos: .tour, folder: ScanStorage.newScanFolder(prefix: "recorrido"))
            session = s
            s.start()
            while !Task.isCancelled, session != nil {
                if let frame = s.arSession.currentFrame, case .normal = frame.camera.trackingState { guide.update(frame.camera.transform, time: frame.timestamp, photos: s.keyframeCount) }
                try? await Task.sleep(for: .milliseconds(100))
            }
        }
        .onChange(of: ready) { if shown, ready == nil { dismiss() } }
        .onDisappear { session?.stop(); if !working { dual?.close() }; if ready == nil { maker.cancel() } }
        .navigationDestination(item: $ready) { TourScreen(folder: $0) }
    }

    private func controls(_ warning: String?, _ photos: Int, _ end: @escaping () -> Void) -> some View {
        VStack(spacing: 14) {
            if let warning { Text(warning).font(.callout.bold()).multilineTextAlignment(.center).padding(10).background(.yellow.opacity(0.9), in: Capsule()).foregroundStyle(.black) }
            TourRing(guide: guide).frame(width: 170, height: 170)
            Text(guide.message).font(.headline).multilineTextAlignment(.center).padding(12).background(.regularMaterial, in: RoundedRectangle(cornerRadius: 14))
            Text("\(guide.done) \(guide.done == 1 ? "vuelta" : "vueltas") · \(photos) fotos").font(.caption.monospacedDigit()).padding(6).background(.thinMaterial, in: Capsule())
            Button("Terminar", action: end).buttonStyle(.borderedProminent).controlSize(.large).disabled(photos < 8)
        }
        .padding(.horizontal)
        .padding(.bottom, 30)
    }

    private func finish(_ d: DualTour) {
        working = true
        Task {
            let result = await d.finish()
            dual = nil
            switch result {
            case .failure(let e): problem = e.message
            case .success(let mesh):
                if await maker.make(.tour, mesh: mesh, folder: d.folder) { (shown, ready) = (true, d.folder) } else { problem = maker.failure ?? "Cancelado. Las fotos se han guardado en la biblioteca." }
            }
            working = false
        }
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

/// Tres círculos: el de fuera, hacia arriba; el del medio, a la altura de los ojos; el de dentro, hacia abajo. Se ponen verdes con cada foto.
private struct TourRing: View {
    let guide: TourGuide
    private static let order: [TourGuide.Row] = [.up, .level, .down]
    var body: some View {
        ZStack {
            Circle().fill(.black.opacity(0.4))
            ForEach(Self.order, id: \.self) { r in
                let inset = CGFloat(Self.order.firstIndex(of: r) ?? 0) * 17 + 8, active = guide.turning && guide.wanted == r
                ForEach(0..<TourGuide.sectors, id: \.self) { i in
                    let n = Double(TourGuide.sectors)
                    Circle().trim(from: Double(i) / n + 0.008, to: Double(i + 1) / n - 0.008)
                        .stroke(guide.seen[r.rawValue].contains(i) ? Color.green : .white.opacity(active ? 0.7 : 0.25), lineWidth: active ? 13 : 9)
                        .padding(inset)
                }
            }
            let at = CGFloat(Self.order.firstIndex(of: guide.row) ?? 1) * 17 + 8
            Circle().fill(.white).frame(width: 15, height: 15).overlay(Circle().stroke(.black, lineWidth: 1.5)).offset(x: 85 - at).rotationEffect(.degrees(guide.heading * 360))
        }
        .rotationEffect(.degrees(-90 - guide.heading * 360)) // se mira siempre hacia arriba del dibujo
        .overlay {
            if guide.turning {
                Image(systemName: guide.wanted == .up ? "arrow.up" : guide.wanted == .down ? "arrow.down" : "arrow.clockwise").font(.title.bold()).foregroundStyle(.white)
            } else {
                VStack(spacing: 2) { Image(systemName: "figure.walk").font(.title2.bold()); Text(String(format: "%.1f m", guide.walked)).font(.headline.monospacedDigit()) }.foregroundStyle(.white)
            }
        }
        .accessibilityElement()
        .accessibilityLabel("\(guide.seen.map(\.count).reduce(0, +)) de \(3 * TourGuide.sectors) fotos en este punto")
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
