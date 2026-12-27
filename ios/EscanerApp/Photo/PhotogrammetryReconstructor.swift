import EscanerCore
import Foundation
import ImageIO
import ModelIO
import RealityKit
import simd

/// Fotogrametría en el dispositivo con Object Capture de Apple (RealityKit, iOS 17+), y paso de su resultado a nuestras herramientas.
///
/// En iOS Apple solo ofrece el detalle «reducido». Por eso de ahí se toma la forma, y las fotos a resolución completa, el afinado y las medidas
/// los ponemos nosotros.
enum PhotogrammetryReconstructor {
    enum Failure: LocalizedError {
        case unsupported, failed(String), noMesh
        var errorDescription: String? {
            switch self {
            case .unsupported: "Este dispositivo no admite fotogrametría."
            case .failed(let m): m
            case .noMesh: "No ha salido ningún modelo. Hacen falta más fotos alrededor, con luz y con dibujo o relieve."
            }
        }
    }

    struct Output {
        let model: URL
        /// Por nombre de archivo, en el marco del modelo.
        let poses: [String: PhotogrammetrySession.Pose]
        let center: SIMD3<Float>?
    }

    static func run(images: URL, output: URL, ordered: Bool, object: Bool, checkpoint: URL? = nil, progress: @escaping (Double) -> Void) async throws -> Output {
        guard PhotogrammetrySession.isSupported else { throw Failure.unsupported }
        var config = PhotogrammetrySession.Configuration()
        config.sampleOrdering = ordered ? .sequential : .unordered
        config.featureSensitivity = .high // más puntos en superficies con poco dibujo
        config.isObjectMaskingEnabled = object
        if let checkpoint { config.checkpointDirectory = checkpoint }
        let session = try PhotogrammetrySession(input: images, configuration: config)
        let model = output.appending(path: "modelo.usdz")
        try session.process(requests: [.modelFile(url: model, detail: .reduced), .poses, .bounds])
        var poses: [String: PhotogrammetrySession.Pose] = [:], center: SIMD3<Float>?, done = false
        for try await out in session.outputs {
            if Task.isCancelled { session.cancel(); throw CancellationError() }
            switch out {
            case .requestProgress(let r, let f): if case .modelFile = r { progress(f) }
            case .requestComplete(_, let result):
                switch result {
                case .modelFile: done = true
                case .poses(let p):
                    for (id, pose) in p.posesBySample { if let url = p.urlsBySample[id] { poses[url.lastPathComponent] = pose } }
                case .bounds(let b): center = b.center
                default: break
                }
            // Sin las poses el modelo sigue valiendo, aunque sin medidas ni fotos propias.
            case .requestError(let r, let e): if case .modelFile = r { throw Failure.failed(e.localizedDescription) }
            case .processingComplete:
                guard done else { throw Failure.noMesh }
                return Output(model: model, poses: poses, center: center)
            default: break
            }
        }
        throw Failure.noMesh
    }

    // MARK: - A nuestro formato

    /// Convierte el modelo en un escaneo nuestro: `malla.ply`, en el marco de ARKit si se puede. Devuelve la malla y una nota sobre las medidas.
    /// `arkit`: las fotos se hicieron con la app, y `dataset/sparse` ya tiene sus poses en metros. Bloqueante.
    static func adopt(_ out: Output, folder: URL, arkit: Bool) throws -> (ScanMesh, String) {
        guard var geometry = read(out.model), !geometry.indices.isEmpty else { throw Failure.noMesh }
        let dataset = folder.appending(path: "dataset", directoryHint: .isDirectory)
        // Por si el archivo del modelo tiene otro origen que las poses.
        let box = geometry.bounds, shift = out.center.map { $0 - (box.0 + box.1) / 2 } ?? .zero
        var note = "Sin medidas reales: el tamaño es aproximado."
        var placed = false
        if arkit, let photos = KeyframeRecorder.read(dataset) {
            let pairs = photos.compactMap { k in out.poses[k.name].map { (from: $0.translation, to: SIMD3(k.camToWorld.columns.3.x, k.camToWorld.columns.3.y, k.camToWorld.columns.3.z)) } }
            if let fit = Similarity.fit(pairs) {
                let options = [SIMD3<Float>.zero, shift].map { s in (s, seen(fit.apply((box.0 + box.1) / 2 + s), photos)) }
                let best = options.max { $0.1 < $1.1 }!
                if best.1 > 0.6, fit.error < 0.03 {
                    geometry.apply { fit.apply($0 + best.0) }
                    placed = true
                    note = String(format: "Medidas aproximadas, a partir del movimiento del iPhone (%d fotos colocadas, desacuerdo de %.0f mm).", pairs.count, fit.error * 1000)
                }
            }
        }
        if !arkit, out.poses.count >= 12 {
            // Fotos traídas: Apple dice desde dónde se hizo cada una, en el marco de su modelo. Con eso sirven para la fotogrametría propia y para el color.
            let photos = keyframes(out.poses, dataset.appending(path: "images"))
            let options = [SIMD3<Float>.zero, shift].map { s in (s, seen((box.0 + box.1) / 2 + s, photos)) }
            if let best = options.max(by: { $0.1 < $1.1 }), best.1 > 0.6, (try? KeyframeRecorder.write(photos, to: dataset)) != nil {
                geometry.apply { $0 + best.0 }
                placed = true
            }
        }
        // Con unas poses que no encajan, las fotos caerían fuera de sitio: se enseña el color que pone Apple.
        if !placed { try? FileManager.default.removeItem(at: dataset.appending(path: "sparse")) }
        guard let raw = geometry.mesh() else { throw Failure.noMesh }
        let b = geometry.bounds, size = simd_length(b.1 - b.0)
        // Con vértices cada pocas décimas de milímetro o milímetros, las fotos tienen algo que afinar.
        guard let ready = esc_mesh_montar(raw.handle, size * 1e-5, min(0.004, max(0.0006, size / 500)), 700_000) else { throw Failure.noMesh }
        let mesh = ScanMesh(handle: ready)
        try mesh.export(to: folder.appending(path: "malla.ply"), format: .meshPLY)
        try? mesh.export(to: folder.appending(path: "puntos.ply"), format: .pointsPLY)
        if ScanFolder(url: folder).hasDataset { try? mesh.export(to: dataset.appending(path: "init.ply"), format: .gaussianPLY) }
        return (mesh, note)
    }

    /// Las fotos de la captura guiada, para nuestra fotogrametría y el color a resolución completa. Las colocamos nosotros, al subpíxel, y el resultado se lleva al marco
    /// de Apple por los sitios de las cámaras: así no importa cómo cuente Apple el giro de cada foto. Bloqueante. false = se queda como estaba.
    static func bringPhotos(_ out: Output, from source: URL, folder: URL, mesh: ScanMesh, _ step: PhotoTexture.Progress) -> Bool {
        let fm = FileManager.default, dataset = folder.appending(path: "dataset", directoryHint: .isDirectory), images = dataset.appending(path: "images", directoryHint: .isDirectory)
        guard !fm.fileExists(atPath: dataset.path), (try? fm.createDirectory(at: images, withIntermediateDirectories: true)) != nil else { return false }
        var done = false
        defer { if !done { try? fm.removeItem(at: dataset) } }
        let all = ((try? fm.contentsOfDirectory(at: source, includingPropertiesForKeys: nil)) ?? []).filter { out.poses[$0.lastPathComponent] != nil }.sorted { $0.lastPathComponent < $1.lastPathComponent }
        // Las que usa la fotogrametría, como mucho.
        let n = min(all.count, 60)
        guard n >= 12 else { return false }
        var place: [String: SIMD3<Float>] = [:]
        for i in 0..<n {
            if step.cancelled { return false }
            let url = all[i * all.count / n], name = String(format: "%05d.jpg", i)
            autoreleasepool { if let d = try? Data(contentsOf: url), PhotoImport.upright(d, to: images.appending(path: name)) { place[name] = out.poses[url.lastPathComponent]?.translation } }
        }
        let report: EscTexturaProgreso = { v, user in Unmanaged<PhotoTexture.Progress>.fromOpaque(user!).takeUnretainedValue().report(Double(v)) ? 1 : 0 }
        let code = withExtendedLifetime(step) { dataset.path.withCString { esc_coloca_fotos($0, 0, nil, 0, report, Unmanaged.passUnretained(step).toOpaque(), nil, nil, 0) } }
        guard code == 0, let ours = KeyframeRecorder.read(dataset) else { return false }
        let pairs = ours.compactMap { k in place[k.name].map { (from: SIMD3(k.camToWorld.columns.3.x, k.camToWorld.columns.3.y, k.camToWorld.columns.3.z), to: $0) } }
        guard pairs.count >= 12, let fit = Similarity.fit(pairs), fit.error < 0.01 else { return false }
        let (lo, hi) = mesh.bounds(), middle = (lo + hi) / 2
        // Por si el archivo del modelo tiene otro origen que las poses.
        let options = [SIMD3<Float>.zero, out.center.map { middle - $0 } ?? .zero].map { move in
            ours.map { k -> KeyframeRecorder.Keyframe in
                var m = simd_float4x4(fit.rotation) * k.camToWorld
                m.columns.3 = SIMD4(fit.apply(SIMD3(k.camToWorld.columns.3.x, k.camToWorld.columns.3.y, k.camToWorld.columns.3.z)) + move, 1)
                return .init(name: k.name, camToWorld: m, fx: k.fx, fy: k.fy, cx: k.cx, cy: k.cy, width: k.width, height: k.height)
            }
        }
        guard let best = options.max(by: { seen(middle, $0) < seen(middle, $1) }), seen(middle, best) > 0.6, (try? KeyframeRecorder.write(best, to: dataset)) != nil else { return false }
        try? mesh.export(to: dataset.appending(path: "init.ply"), format: .gaussianPLY)
        done = true
        return true
    }

    /// Poses de Apple (cámara con y hacia arriba, mirando a −z) con la focal que dice cada foto.
    private static func keyframes(_ poses: [String: PhotogrammetrySession.Pose], _ images: URL) -> [KeyframeRecorder.Keyframe] {
        poses.sorted { $0.key < $1.key }.compactMap { name, pose in
            guard let source = CGImageSourceCreateWithURL(images.appending(path: name) as CFURL, nil), let p = CGImageSourceCopyPropertiesAtIndex(source, 0, nil) as? [CFString: Any],
                  let w = p[kCGImagePropertyPixelWidth] as? Int, let h = p[kCGImagePropertyPixelHeight] as? Int else { return nil }
            let exif = p[kCGImagePropertyExifDictionary] as? [CFString: Any]
            // Equivalente a 35 mm: el lado largo de la foto son 36 mm. Sin dato, la cámara principal de un iPhone.
            let f = Float((exif?[kCGImagePropertyExifFocalLenIn35mmFilm] as? NSNumber)?.doubleValue ?? 26) / 36 * Float(max(w, h))
            var m = simd_float4x4(pose.rotation)
            m.columns.3 = SIMD4(pose.translation, 1)
            return .init(name: name, camToWorld: Pose.arkitToOpenCV(m), fx: f, fy: f, cx: Float(w) / 2, cy: Float(h) / 2, width: w, height: h)
        }
    }

    /// Parte de las fotos que ven `p` dentro del encuadre.
    private static func seen(_ p: SIMD3<Float>, _ photos: [KeyframeRecorder.Keyframe]) -> Float {
        let n = photos.filter { k in
            let c = k.camToWorld.inverse * SIMD4(p, 1)
            guard c.z > 0.02 else { return false }
            let (u, v) = (k.fx * c.x / c.z + k.cx, k.fy * c.y / c.z + k.cy)
            return u > 0 && v > 0 && u < Float(k.width) && v < Float(k.height)
        }.count
        return Float(n) / Float(max(photos.count, 1))
    }

    struct Geometry {
        var positions: [SIMD3<Float>] = []
        var indices: [UInt32] = []
        var bounds: (SIMD3<Float>, SIMD3<Float>) {
            positions.reduce((SIMD3(repeating: .infinity), SIMD3(repeating: -.infinity))) { (simd_min($0.0, $1), simd_max($0.1, $1)) }
        }
        mutating func apply(_ f: (SIMD3<Float>) -> SIMD3<Float>) { for i in positions.indices { positions[i] = f(positions[i]) } }
        func mesh() -> ScanMesh? {
            let flat = positions.flatMap { [$0.x, $0.y, $0.z] }, gray = [UInt8](repeating: 190, count: flat.count)
            return esc_mesh_new(flat, gray, UInt32(positions.count), indices, UInt32(indices.count / 3)).map { ScanMesh(handle: $0) }
        }
    }

    static func read(_ url: URL) -> Geometry? {
        let asset = MDLAsset(url: url)
        var g = Geometry()
        for mesh in (asset.childObjects(of: MDLMesh.self) as? [MDLMesh]) ?? [] {
            guard let p = mesh.vertexAttributeData(forAttributeNamed: MDLVertexAttributePosition, as: .float3) else { continue }
            let t = MDLTransform.globalTransform(with: mesh, atTime: 0), base = UInt32(g.positions.count)
            for i in 0..<mesh.vertexCount {
                let f = (p.dataStart + i * p.stride).assumingMemoryBound(to: Float.self)
                let q = t * SIMD4(f[0], f[1], f[2], 1)
                g.positions.append(SIMD3(q.x, q.y, q.z))
            }
            for s in (mesh.submeshes as? [MDLSubmesh]) ?? [] where s.geometryType == .triangles {
                let map = s.indexBuffer(asIndexType: .uInt32).map(), ids = map.bytes.assumingMemoryBound(to: UInt32.self)
                for i in 0..<s.indexCount / 3 * 3 where Int(ids[i / 3 * 3]) < mesh.vertexCount { g.indices.append(base + ids[i]) }
            }
        }
        return g.positions.isEmpty ? nil : g
    }
}

/// Escala, giro y desplazamiento entre dos juegos de puntos emparejados.
struct Similarity {
    var scale: Float
    var rotation: simd_quatf
    var translation: SIMD3<Float>
    /// Desacuerdo mediano (m).
    var error: Float = .infinity

    func apply(_ p: SIMD3<Float>) -> SIMD3<Float> { rotation.act(p) * scale + translation }

    /// Horn (1987), quitando en cada vuelta las parejas que peor encajan. nil con menos de 6.
    static func fit(_ pairs: [(from: SIMD3<Float>, to: SIMD3<Float>)]) -> Similarity? {
        guard pairs.count >= 6 else { return nil }
        var use = pairs, out: Similarity?
        for _ in 0..<5 {
            guard use.count >= 6, var s = solve(use) else { return out }
            let errors = pairs.map { simd_distance(s.apply($0.from), $0.to) }, median = errors.sorted()[errors.count / 2]
            s.error = median
            out = s
            use = zip(pairs, errors).filter { $0.1 <= max(3 * median, 0.002) }.map(\.0)
        }
        return out
    }

    private static func solve(_ p: [(from: SIMD3<Float>, to: SIMD3<Float>)]) -> Similarity? {
        let n = Double(p.count)
        let a = p.map { SIMD3<Double>($0.from) }, b = p.map { SIMD3<Double>($0.to) }
        let ca = a.reduce(.zero, +) / n, cb = b.reduce(.zero, +) / n
        var s = simd_double3x3(0), va = 0.0, vb = 0.0
        for i in a.indices {
            let (x, y) = (a[i] - ca, b[i] - cb)
            s += simd_double3x3(columns: (x * y.x, x * y.y, x * y.z)) // s[j][i] = Σ x_i·y_j
            va += simd_length_squared(x)
            vb += simd_length_squared(y)
        }
        guard va > 1e-9, vb > 1e-9 else { return nil }
        let (xx, yx, zx) = (s[0][0], s[0][1], s[0][2]), (xy, yy, zy) = (s[1][0], s[1][1], s[1][2]), (xz, yz, zz) = (s[2][0], s[2][1], s[2][2])
        // Cuaternión (w, x, y, z): vector propio mayor. Sumando la traza en la diagonal son todos positivos, y al elevar al cuadrado queda ese.
        var m = simd_double4x4(rows: [
            SIMD4(xx + yy + zz, yz - zy, zx - xz, xy - yx), SIMD4(yz - zy, xx - yy - zz, xy + yx, zx + xz),
            SIMD4(zx - xz, xy + yx, yy - xx - zz, yz + zy), SIMD4(xy - yx, zx + xz, yz + zy, zz - xx - yy),
        ])
        let lift = (va * vb).squareRoot() * 2
        m += simd_double4x4(diagonal: SIMD4(repeating: lift))
        for _ in 0..<40 {
            m = m * m
            let big = (0..<4).map { simd_reduce_max(abs(m[$0])) }.max()!
            guard big > 0 else { return nil }
            m = m * (1 / big)
        }
        let c = (0..<4).map { m[$0] }.max { simd_length($0) < simd_length($1) }!, q = simd_normalize(c)
        let r = simd_quatd(ix: q.y, iy: q.z, iz: q.w, r: q.x)
        let scale = zip(a, b).map { simd_dot(r.act($0 - ca), $1 - cb) }.reduce(0, +) / va
        guard scale > 0 else { return nil }
        let t = cb - r.act(ca) * scale
        return Similarity(scale: Float(scale), rotation: simd_quatf(ix: Float(q.y), iy: Float(q.z), iz: Float(q.w), r: Float(q.x)), translation: SIMD3<Float>(t))
    }
}
