import Foundation
import simd

/// Por dónde pasó el iPhone al grabar, suavizado, para recorrer la escena sin salirse: donde no se grabó, las gaussianas se ven mal.
struct SplatWalk {
    private var eyes: [SIMD3<Float>] = [], looks: [SIMD3<Float>] = []
    /// Lo andado hasta cada punto. Girar sin moverse también cuenta: si no, un giro parado pasaría de golpe.
    private var upTo: [Float] = [0]
    /// Se movió bastante como para que pasear sea lo natural (metros; sin LiDAR, aproximados).
    let long: Bool
    /// Cuánto se puede mirar a los lados y arriba o abajo de por donde se miró al grabar.
    static let look = SIMD2<Float>(0.9, 0.45)

    init?(dataset: URL) {
        let cams = Self.cameras(dataset)
        guard cams.count >= 12 else { return nil }
        let w = max(2, cams.count / 40)
        func mean(_ i: Int, _ w: Int, _ v: (Int) -> SIMD3<Float>) -> SIMD3<Float> {
            // Lo mismo a cada lado, también en los extremos: si no, la posición y la mirada serían de momentos distintos.
            let w = min(w, i, cams.count - 1 - i), r = (i - w)...(i + w)
            return r.map(v).reduce(.zero, +) / Float(r.count)
        }
        for i in cams.indices {
            let look = mean(i, 2 * w) { cams[$0].dir }
            eyes.append(mean(i, w) { cams[$0].eye })
            looks.append(simd_length(look) > 0.1 ? simd_normalize(look) : cams[i].dir)
        }
        for i in 1..<eyes.count {
            let turn = acos(max(-1, min(1, simd_dot(looks[i - 1], looks[i]))))
            upTo.append(upTo[i - 1] + simd_distance(eyes[i - 1], eyes[i]) + 0.3 * turn)
        }
        let size = simd_distance(eyes.reduce(eyes[0], simd_min), eyes.reduce(eyes[0], simd_max))
        guard size > 0.4, upTo[upTo.count - 1] > 0 else { return nil }
        long = size > 1.5
    }

    /// Dónde se está y hacia dónde se mira en la parte `t` (0–1) del recorrido.
    func at(_ t: Float) -> (eye: SIMD3<Float>, look: SIMD3<Float>) {
        let s = max(0, min(1, t)) * upTo[upTo.count - 1]
        let j = min(upTo.count - 1, max(1, upTo.firstIndex { $0 >= s } ?? upTo.count - 1)), i = j - 1
        let f = upTo[j] > upTo[i] ? (s - upTo[i]) / (upTo[j] - upTo[i]) : 0
        let look = simd_mix(looks[i], looks[j], SIMD3(repeating: f))
        return (simd_mix(eyes[i], eyes[j], SIMD3(repeating: f)), simd_length(look) > 0.01 ? simd_normalize(look) : looks[i])
    }

    /// Posición y dirección de cada foto, en el orden en que se hicieron.
    static func cameras(_ dataset: URL) -> [(eye: SIMD3<Float>, dir: SIMD3<Float>)] {
        // Sin dataset (recibida, o guardada solo la versión final) queda su copia.
        guard let text = (try? String(contentsOf: dataset.appending(path: "sparse/0/images.txt"), encoding: .utf8))
            ?? (try? String(contentsOf: dataset.deletingLastPathComponent().appending(path: "camino.txt"), encoding: .utf8)) else { return [] }
        var cams: [(name: String, eye: SIMD3<Float>, dir: SIMD3<Float>)] = []
        for line in text.split(separator: "\n") where !line.hasPrefix("#") {
            let f = line.split(separator: " ")
            // La línea de puntos de cada foto son solo números: ahí no hay nombre.
            guard f.count >= 10, Float(f[9]) == nil else { continue }
            let v = f[1...7].compactMap { Float($0) }
            guard v.count == 7 else { continue }
            let inv = simd_quatf(ix: v[1], iy: v[2], iz: v[3], r: v[0]).inverse // COLMAP: mundo → cámara
            cams.append((String(f[9]), -inv.act(SIMD3(v[4], v[5], v[6])), inv.act(SIMD3(0, 0, 1))))
        }
        return cams.sorted { $0.name.localizedStandardCompare($1.name) == .orderedAscending }.map { ($0.eye, $0.dir) }
    }
}
