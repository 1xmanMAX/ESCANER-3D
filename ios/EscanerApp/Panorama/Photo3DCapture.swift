import ARKit
import SwiftUI

/// Por qué ángulos se ha pasado alrededor de lo que hay en el marco.
@MainActor @Observable final class ArcGuide {
    /// Posición actual respecto al inicio, de −1 a 1 en cada eje (1 = todo lo que se pide).
    private(set) var at = SIMD2<Float>.zero
    /// Extremos alcanzados: izquierda, derecha, abajo y arriba (0 a 1).
    private(set) var reached = SIMD4<Float>.zero
    @ObservationIgnored private var subject: SIMD3<Float>?
    @ObservationIgnored private var base = SIMD2<Float>.zero
    /// Lo que se pide a cada lado y en vertical (radianes): unos 25° y 12°.
    private static let wide: Float = 0.44, tall: Float = 0.21

    var complete: Bool { reached.x >= 1 && reached.y >= 1 && reached.z >= 1 && reached.w >= 1 }
    var enough: Bool { reached.x + reached.y >= 1 }
    var message: String {
        if reached.x < 1 && reached.y < 1 { return "Muévete despacio hacia un lado, sin dejar de apuntar" }
        if reached.x < 1 || reached.y < 1 { return "Ahora hacia el otro lado" }
        if reached.w < 1 { return "Sube un poco el iPhone" }
        if reached.z < 1 { return "Y ahora bájalo un poco" }
        return "¡Listo!"
    }

    /// `distance`: a lo que hay en el centro, al empezar.
    func start(_ camera: simd_float4x4, distance: Float) {
        let p = SIMD3(camera.columns.3.x, camera.columns.3.y, camera.columns.3.z), f = -SIMD3(camera.columns.2.x, camera.columns.2.y, camera.columns.2.z)
        subject = p + f * distance
        (base, at, reached) = (angles(p), .zero, .zero)
    }

    private func angles(_ p: SIMD3<Float>) -> SIMD2<Float> {
        let d = p - (subject ?? .zero)
        return SIMD2(atan2(d.x, d.z), atan2(d.y, simd_length(SIMD2(d.x, d.z))))
    }

    func update(_ camera: simd_float4x4) {
        guard subject != nil else { return }
        var a = angles(SIMD3(camera.columns.3.x, camera.columns.3.y, camera.columns.3.z)) - base
        a.x = atan2(sin(a.x), cos(a.x))
        at = SIMD2(a.x / Self.wide, a.y / Self.tall)
        reached = simd_min(simd_max(reached, SIMD4(-at.x, at.x, -at.y, at.y)), SIMD4(repeating: 1))
    }
}

struct Photo3DCaptureView: View {
    @State private var session: LiDARScanSession?
    @State private var guide = ArcGuide()
    @State private var maker = PanoramaMaker()
    @State private var shooting = false
    @State private var working = false
    @State private var ready: URL?
    @State private var problem: String?
    /// Ya se ha enseñado el resultado: al volver de él se sale también de aquí, sin reabrir la cámara.
    @State private var shown = false
    @Environment(\.dismiss) private var dismiss
    /// Metros hasta lo que hay en el centro del marco.
    @State private var distance: Float?

    var body: some View {
        ZStack(alignment: .bottom) {
            if working || problem != nil {
                PanoramaWorkView(maker: maker, problem: problem, title: "Preparando la foto 3D")
            } else if let session {
                ARPreview(session: session.arSession, showMesh: false).ignoresSafeArea()
                FrameOverlay().ignoresSafeArea()
                VStack(spacing: 14) {
                    if let text = session.stopReason ?? (session.trackingMessage.isEmpty ? nil : session.trackingMessage) {
                        Text(text).font(.callout.bold()).padding(10).background(.yellow.opacity(0.9), in: Capsule()).foregroundStyle(.black)
                    }
                    Text(shooting ? guide.message : hint).font(.headline).multilineTextAlignment(.center).padding(12).background(.regularMaterial, in: RoundedRectangle(cornerRadius: 14))
                    if shooting {
                        ArcCross(guide: guide).frame(width: 190, height: 90)
                        Button("Terminar") { finish(session) }.buttonStyle(.borderedProminent).controlSize(.large).disabled(!guide.enough || session.keyframeCount < 6)
                    } else {
                        Button { begin(session) } label: {
                            Circle().fill(.white).frame(width: 66, height: 66).padding(5).overlay(Circle().strokeBorder(.white, lineWidth: 3))
                        }
                        .accessibilityLabel("Empezar la foto 3D")
                        .disabled(!inRange)
                        .opacity(inRange ? 1 : 0.4)
                    }
                }
                .padding(.horizontal)
                .padding(.bottom, 30)
            } else {
                ProgressView("Abriendo la cámara…")
            }
        }
        .navigationTitle("Foto 3D")
        .navigationBarTitleDisplayMode(.inline)
        .toolbar(.hidden, for: .tabBar)
        .task {
            guard session == nil, !shown, problem == nil else { return }
            await Task.yield()
            let folder = ScanStorage.newScanFolder(prefix: "foto3d")
            // Para una persona o un objeto: que al aligerar no se enderecen planos.
            try? Data("Foto 3D\n".utf8).write(to: folder.appending(path: "objeto.txt"))
            let s = LiDARScanSession(voxelSize: 0.008, recordKeyframes: true, photos: .arc, folder: folder)
            session = s
            s.start()
            s.pause() // la cámara se ve, pero no se guarda nada hasta pulsar
            while !Task.isCancelled, session != nil {
                if let frame = s.arSession.currentFrame {
                    if shooting { guide.update(frame.camera.transform) } else { distance = s.centerDepth(frame) }
                }
                if shooting, guide.complete, !working { finish(s) }
                try? await Task.sleep(for: .milliseconds(100))
            }
        }
        .onChange(of: ready) { if shown, ready == nil { dismiss() } }
        .onDisappear { session?.stop(); if ready == nil { maker.cancel() } }
        .navigationDestination(item: $ready) { Photo3DScreen(folder: $0) }
    }

    private var inRange: Bool { distance.map { $0 > 0.3 && $0 < 3 } ?? false }

    private var hint: String {
        guard let distance else { return "Pon a la persona o el objeto dentro del marco" }
        if distance > 3 { return "Acércate: tiene que estar a menos de 3 metros" }
        if distance < 0.3 { return "Aléjate un poco" }
        return "Encuádralo como una foto y pulsa. Si es una persona, que se quede quieta"
    }

    private func begin(_ s: LiDARScanSession) {
        guard let distance, let frame = s.arSession.currentFrame else { return }
        guide.start(frame.camera.transform, distance: distance)
        UIImpactFeedbackGenerator(style: .medium).impactOccurred()
        s.resume()
        shooting = true
    }

    private func finish(_ s: LiDARScanSession) {
        guard !working else { return }
        UINotificationFeedbackGenerator().notificationOccurred(.success)
        working = true
        Task {
            let (mesh, folder) = await s.finish()
            session = nil
            guard let mesh else { (problem, working) = ("No se ha medido nada. Acércate y vuelve a intentarlo.", false); return }
            if await maker.make(.photo, mesh: mesh, folder: folder) { (shown, ready) = (true, folder) } else { problem = maker.failure ?? "Cancelado. Las fotos se han guardado en la biblioteca." }
            working = false
        }
    }
}

/// Oscurece lo de fuera del marco, que es lo que se verá en la foto.
private struct FrameOverlay: View {
    var body: some View {
        GeometryReader { g in
            let w = min(g.size.width - 40, g.size.height * 0.6 * 0.75), frame = CGRect(x: (g.size.width - w) / 2, y: g.size.height * 0.14, width: w, height: w / 0.75)
            Path { p in
                p.addRect(CGRect(origin: .zero, size: g.size))
                p.addRoundedRect(in: frame, cornerSize: CGSize(width: 22, height: 22))
            }
            .fill(.black.opacity(0.45), style: FillStyle(eoFill: true))
            RoundedRectangle(cornerRadius: 22).strokeBorder(.white, lineWidth: 4).frame(width: frame.width, height: frame.height).position(x: frame.midX, y: frame.midY)
        }
        .allowsHitTesting(false)
        .accessibilityHidden(true)
    }
}

/// Cruz que se rellena hacia cada lado según se rodea.
private struct ArcCross: View {
    let guide: ArcGuide
    var body: some View {
        GeometryReader { g in
            let c = CGPoint(x: g.size.width / 2, y: g.size.height / 2), r = guide.reached
            let ends: [(CGPoint, Float)] = [(CGPoint(x: 8, y: c.y), r.x), (CGPoint(x: g.size.width - 8, y: c.y), r.y), (CGPoint(x: c.x, y: g.size.height - 8), r.z), (CGPoint(x: c.x, y: 8), r.w)]
            ForEach(0..<4, id: \.self) { i in
                let (e, v) = (ends[i].0, CGFloat(ends[i].1))
                Path { $0.move(to: c); $0.addLine(to: e) }.stroke(.white.opacity(0.4), style: StrokeStyle(lineWidth: 12, lineCap: .round))
                Path { $0.move(to: c); $0.addLine(to: CGPoint(x: c.x + (e.x - c.x) * v, y: c.y + (e.y - c.y) * v)) }.stroke(v >= 1 ? .green : .yellow, style: StrokeStyle(lineWidth: 12, lineCap: .round))
            }
            Circle().fill(.white).frame(width: 20, height: 20)
                .position(x: c.x + CGFloat(max(-1, min(1, guide.at.x))) * (c.x - 8), y: c.y - CGFloat(max(-1, min(1, guide.at.y))) * (c.y - 8))
        }
        .accessibilityElement()
        .accessibilityLabel(guide.message)
    }
}
