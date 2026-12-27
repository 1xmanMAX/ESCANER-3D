import simd
import SwiftUI

/// Los puntos a los que hay que apuntar para que la esfera quede completa: diez a la altura de los ojos, cinco hacia arriba y cinco hacia abajo. En cada uno se
/// dispara la principal, que da el detalle, y la ultra gran angular, que cubre los huecos, el techo y el suelo.
@MainActor @Observable final class SphereGuide {
    struct Target: Identifiable { let id: Int, direction: SIMD3<Float>; var done = false }
    private(set) var targets: [Target] = []
    /// Paradas completas.
    private(set) var stops = 0
    /// Cuánto se ha aguantado quieto sobre el punto (0 a 1).
    private(set) var hold = 0.0
    /// Dónde cae cada punto en la imagen de la ultra gran angular (0 a 1, con los ejes del sensor), y si está delante.
    private(set) var places: [Int: CGPoint] = [:]
    private(set) var aimed: Int?
    /// Metros desde el punto de giro.
    private(set) var away: Float = 0
    @ObservationIgnored private var center: SIMD3<Float>?
    @ObservationIgnored private var since: TimeInterval?
    @ObservationIgnored private var recent: [(time: TimeInterval, position: SIMD3<Float>)] = []

    var left: Int { targets.count { !$0.done } }
    var complete: Bool { !targets.isEmpty && left == 0 }
    /// Se puede acabar sin que falte nada.
    var canFinish: Bool { complete || (targets.isEmpty && stops > 0) }

    var message: String {
        if complete { return away > 1.5 ? "Párate aquí para otro punto, o termina" : "¡Esfera completa! Termina, o camina unos 2 metros para añadir otro punto" }
        if away > 0.35 { return "Vuelve al punto de giro: gira el iPhone sobre sí mismo" }
        if aimed != nil { return "Quieto…" }
        return "Lleva el círculo a un punto · Faltan \(left)"
    }

    private func place(_ camera: simd_float4x4) {
        center = SIMD3(camera.columns.3.x, camera.columns.3.y, camera.columns.3.z)
        let f = -SIMD3(camera.columns.2.x, camera.columns.2.y, camera.columns.2.z), start = atan2(f.x, -f.z)
        var all: [SIMD3<Float>] = (0..<10).map { Relief.direction(start + Float($0) * .pi / 5, 0) }
        for lat in [Float(0.87), -0.87] { all += (0..<5).map { Relief.direction(start + Float($0) * 2 * .pi / 5, lat) } }
        targets = all.enumerated().map { Target(id: $0.offset, direction: $0.element) }
    }

    /// true cuando toca disparar.
    func update(_ camera: simd_float4x4, time: TimeInterval, turn: Float, lens: (k: simd_float3x3, size: CGSize)?, busy: Bool) -> Bool {
        let p = SIMD3(camera.columns.3.x, camera.columns.3.y, camera.columns.3.z)
        if center == nil { place(camera) }
        away = simd_distance(p, center ?? p)
        recent.append((time, p))
        recent.removeAll { time - $0.time > 1 }
        if complete {
            places = [:]
            // Se ha caminado y se ha parado: otra parada.
            if away > 1.5, let old = recent.first, time - old.time > 0.8, simd_distance(old.position, p) < 0.2 { stops += 1; place(camera) }
            return false
        }
        // En los ejes de la foto: x a la derecha, y hacia abajo, z hacia delante.
        let toCamera = Pose.arkitToOpenCV(camera).inverse
        var best: (id: Int, angle: Float)?
        var seen: [Int: CGPoint] = [:]
        for t in targets where !t.done {
            let d = toCamera * SIMD4(t.direction, 0)
            guard d.z > 0.2 else { continue }
            if let lens {
                let u = lens.k.columns.0.x * d.x / d.z + lens.k.columns.2.x, v = lens.k.columns.1.y * d.y / d.z + lens.k.columns.2.y
                seen[t.id] = CGPoint(x: CGFloat(u) / lens.size.width, y: CGFloat(v) / lens.size.height)
            }
            let a = acos(min(1, d.z / simd_length(d)))
            if a < best?.angle ?? .infinity { best = (t.id, a) }
        }
        places = seen
        guard !busy else { return false }
        guard let best, best.angle < 0.1, away < 0.5 else { (aimed, since, hold) = (nil, nil, 0); return false }
        aimed = best.id
        guard turn < 0.12 else { (since, hold) = (nil, 0); return false }
        since = since ?? time
        hold = min(1, (time - (since ?? time)) / 0.4)
        return hold >= 1
    }

    /// La foto del punto al que se apuntaba ya está guardada.
    func shot(_ ok: Bool) {
        if ok, let a = aimed, targets.indices.contains(a) { targets[a].done = true }
        (aimed, since, hold) = (nil, nil, 0)
        if complete { UINotificationFeedbackGenerator().notificationOccurred(.success) }
    }
}

/// Los puntos sobre la imagen de la cámara, el círculo con el que se apunta y cuántos faltan.
struct SphereOverlay: View {
    let guide: SphereGuide
    let shooting: Bool
    /// De la imagen de la ultra gran angular a la pantalla.
    let screen: (CGPoint) -> CGPoint?

    var body: some View {
        ZStack {
            ForEach(guide.targets) { t in
                if !t.done, let p = guide.places[t.id], let s = screen(p) {
                    Circle().fill(guide.aimed == t.id ? Color.green : .white).frame(width: 30, height: 30).overlay(Circle().stroke(.black.opacity(0.5), lineWidth: 2)).position(s)
                }
            }
            GeometryReader { g in
                ZStack {
                    Circle().stroke(.white.opacity(0.9), lineWidth: 4)
                    Circle().trim(from: 0, to: shooting ? 1 : guide.hold).stroke(.green, style: StrokeStyle(lineWidth: 7, lineCap: .round)).rotationEffect(.degrees(-90))
                }
                .frame(width: 74, height: 74)
                .position(x: g.size.width / 2, y: g.size.height / 2)
            }
            if shooting { Color.white.opacity(0.12) }
        }
        .allowsHitTesting(false)
        .accessibilityElement()
        .accessibilityLabel(guide.message)
    }
}
