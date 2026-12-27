import EscanerCore
import Foundation
import SceneKit
import simd
import UIKit

/// Recorrido 360 guardado en `recorrido/` (lo escribe core/src/panorama.rs).
struct Tour: Decodable {
    struct Stop: Decodable {
        let archivo: String
        let posicion: [Float]
        /// Hacia dónde se miraba al pasar por aquí (longitud, radianes).
        let rumbo: Float
        let enlaces: [Int]
        var position: SIMD3<Float> { SIMD3(posicion[0], posicion[1], posicion[2]) }
    }
    let paradas: [Stop]

    static func folder(_ scan: URL) -> URL { scan.appending(path: "recorrido", directoryHint: .isDirectory) }
    static func load(_ scan: URL) -> Tour? {
        guard let data = try? Data(contentsOf: folder(scan).appending(path: "recorrido.json")), let tour = try? JSONDecoder().decode(Tour.self, from: data), !tour.paradas.isEmpty else { return nil }
        return tour
    }
}

/// Foto 3D guardada en `foto3d/`.
struct Photo3D: Decodable {
    let sujeto: [Float], ojo: [Float]
    /// Cuánto se puede girar: izquierda, derecha, abajo y arriba (radianes).
    let giro: [Float]
    let campo: Float
    let lon: [Float], lat: [Float]
    var subject: SIMD3<Float> { SIMD3(sujeto[0], sujeto[1], sujeto[2]) }
    var eye: SIMD3<Float> { SIMD3(ojo[0], ojo[1], ojo[2]) }

    static func folder(_ scan: URL) -> URL { scan.appending(path: "foto3d", directoryHint: .isDirectory) }
    static func load(_ scan: URL) -> Photo3D? {
        guard let data = try? Data(contentsOf: folder(scan).appending(path: "foto3d.json")) else { return nil }
        return try? JSONDecoder().decode(Photo3D.self, from: data)
    }
}

/// Superficie con la foto pegada: cada punto, a su distancia en su dirección.
enum Relief {
    /// Dirección de una longitud y una latitud. Longitud 0 = −z; crece hacia +x.
    static func direction(_ lon: Float, _ lat: Float) -> SIMD3<Float> { SIMD3(cos(lat) * sin(lon), sin(lat), -cos(lat) * cos(lon)) }

    /// `depth`: archivo .prof. nil si está dañado. Lee el disco: fuera del hilo principal.
    static func node(image: URL, depth: URL, lon: ClosedRange<Float>, lat: ClosedRange<Float>, columns: Int = 192) -> SCNNode? {
        guard let data = try? Data(contentsOf: depth), data.count > 8, let picture = UIImage(contentsOfFile: image.path) else { return nil }
        let (w, h) = data.withUnsafeBytes { (Int($0.loadUnaligned(fromByteOffset: 0, as: UInt32.self)), Int($0.loadUnaligned(fromByteOffset: 4, as: UInt32.self))) }
        guard w > 1, h > 1, data.count == 8 + w * h * 4 else { return nil }
        let depths = data.withUnsafeBytes { b in (0..<w * h).map { b.loadUnaligned(fromByteOffset: 8 + $0 * 4, as: Float.self) } }
        let nx = columns, ny = max(8, columns * h / w)
        var points: [SCNVector3] = [], uvs: [CGPoint] = [], index: [UInt32] = []
        points.reserveCapacity((nx + 1) * (ny + 1))
        for j in 0...ny {
            for i in 0...nx {
                let (u, v) = (Float(i) / Float(nx), Float(j) / Float(ny))
                let d = depths[min(h - 1, Int(v * Float(h))) * w + min(w - 1, Int(u * Float(w)))]
                let p = direction(lon.lowerBound + u * (lon.upperBound - lon.lowerBound), lat.upperBound - v * (lat.upperBound - lat.lowerBound)) * d
                points.append(SCNVector3(p.x, p.y, p.z))
                uvs.append(CGPoint(x: CGFloat(u), y: CGFloat(v)))
            }
        }
        let row = UInt32(nx + 1)
        for j in 0..<UInt32(ny) {
            for i in 0..<UInt32(nx) {
                let a = j * row + i
                index += [a, a + row, a + 1, a + 1, a + row, a + row + 1]
            }
        }
        let geometry = SCNGeometry(sources: [SCNGeometrySource(vertices: points), SCNGeometrySource(textureCoordinates: uvs)],
                                   elements: [SCNGeometryElement(indices: index, primitiveType: .triangles)])
        let material = SCNMaterial()
        material.lightingModel = .constant
        material.diffuse.contents = picture
        material.diffuse.mipFilter = .linear
        material.isDoubleSided = true
        geometry.materials = [material]
        return SCNNode(geometry: geometry)
    }
}

/// Convierte lo capturado en un recorrido o en una foto 3D. Bloqueante por dentro, siempre fuera del hilo principal.
@MainActor @Observable final class PanoramaMaker {
    enum Kind { case tour, photo }
    private(set) var stage = ""
    private(set) var progress = 0.0
    private(set) var failure: String?
    private var job: PhotoTexture.Progress?

    /// Pantallas y tapas: el LiDAR no mide bien lo negro, y sin su plano se rompen al girar.
    private let elements = ElementCorrector()

    func cancel() { job?.cancelled = true; elements.cancel() }

    /// true si ha quedado listo para verse.
    func make(_ kind: Kind, mesh: ScanMesh, folder: URL) async -> Bool {
        let job = PhotoTexture.Progress()
        self.job = job
        (failure, progress, stage) = (nil, 0, kind == .tour ? "Colocando las fotos…" : "Separando lo de delante del fondo…")
        UIApplication.shared.isIdleTimerDisabled = true
        defer { UIApplication.shared.isIdleTimerDisabled = false }
        var mesh = mesh
        if ScanSettings.shared.fixElements, ElementCorrector.modelURL != nil {
            stage = "Buscando pantallas…"
            if let flat = await elements.correct(mesh, folder: folder) { mesh = flat }
            if job.cancelled { return false }
        }
        let shape = mesh
        let say: @Sendable (String, Double) -> Void = { text, value in Task { @MainActor [weak self] in self?.stage = text; self?.progress = value } }
        let error = await StepMeter.measure(kind == .tour ? "Recorrido 360" : "Foto 3D", folder) {
            await Task.detached(priority: .userInitiated) { () -> String? in
                if kind == .tour { return Self.tour(shape, folder, job, say) }
                return await Self.photo(shape, folder, job, say)
            }.value
        }
        if let error { failure = error.isEmpty ? nil : error } else { FinalVersion.schedule(folder) }
        return error == nil
    }

    /// Avance de una llamada al núcleo, dentro de un tramo de la barra.
    private nonisolated static func track(_ job: PhotoTexture.Progress, _ text: String, _ from: Double, _ to: Double, _ say: @escaping @Sendable (String, Double) -> Void) {
        job.restart()
        job.onChange = { v in say(text, from + (to - from) * v) }
        say(text, from)
    }

    private nonisolated static let step: @convention(c) (Float, UnsafeMutableRawPointer?) -> UInt8 = { v, user in
        Unmanaged<PhotoTexture.Progress>.fromOpaque(user!).takeUnretainedValue().report(Double(v)) ? 1 : 0
    }

    /// Las poses de ARKit se desvían unos milímetros: se corrigen con las propias fotos. Si no se puede, valen las que hay.
    private nonisolated static func align(_ folder: URL, _ job: PhotoTexture.Progress) {
        var error = [CChar](repeating: 0, count: 256)
        _ = folder.appending(path: "dataset").path.withCString { d in folder.appending(path: "malla.ply").path.withCString { m in
            esc_fotos_alinear(d, m, step, Unmanaged.passUnretained(job).toOpaque(), nil, &error, error.count)
        } }
    }

    /// nil = bien; texto = por qué no (vacío si se ha cancelado).
    private nonisolated static func tour(_ mesh: ScanMesh, _ folder: URL, _ job: PhotoTexture.Progress, _ say: @escaping @Sendable (String, Double) -> Void) -> String? {
        track(job, "Colocando las fotos…", 0, 0.3, say)
        // Con dos cámaras no: van fijas una a la otra, y el propio recorrido las ajusta juntas.
        let names = (try? FileManager.default.contentsOfDirectory(atPath: folder.appending(path: "dataset/images").path)) ?? []
        if !names.contains(where: { $0.hasPrefix("u") }) { align(folder, job) }
        if job.cancelled { return "" }
        track(job, "Preparando cada punto del recorrido…", 0.3, 1, say)
        let out = Tour.folder(folder)
        try? FileManager.default.removeItem(at: out)
        // El vídeo da para 5120 (14 píxeles por grado). Las fotos completas, para mucho más: 8192, lo que admite cualquier visor.
        let full = names.contains { $0.hasPrefix("uf") }
        let width: UInt32 = os_proc_available_memory() > 3_000_000_000 && full ? 8192 : os_proc_available_memory() > 2_500_000_000 ? 5120 : 4096
        var info = EscRecorridoInforme(), error = [CChar](repeating: 0, count: 512)
        let code = withExtendedLifetime((mesh, job)) {
            folder.appending(path: "dataset").path.withCString { d in out.path.withCString { o in
                esc_recorrido(d, mesh.handle, o, 1.5, width, step, Unmanaged.passUnretained(job).toOpaque(), &info, &error, error.count)
            } }
        }
        guard code == 0 else { return code == 1 ? "" : String(cString: error) }
        if let first = Tour.load(folder)?.paradas.first { thumbnail(out.appending(path: first.archivo + ".jpg"), folder, middle: true) }
        let summary = "Recorrido: \(info.paradas) puntos, \(Int(info.visto * 100)) % visto en fotos"
        Task { @MainActor in ScanReport.note(folder, summary) }
        return nil
    }

    private nonisolated static func photo(_ mesh: ScanMesh, _ folder: URL, _ job: PhotoTexture.Progress, _ say: @escaping @Sendable (String, Double) -> Void) async -> String? {
        let dataset = folder.appending(path: "dataset"), images = dataset.appending(path: "images")
        // Qué es lo de delante, foto a foto. Sin ello también sale, solo con las distancias del LiDAR.
        _ = try? await ObjectMasker.generateMasks(images: images, masks: dataset.appending(path: "masks")) { v in say("Separando lo de delante del fondo…", v * 0.2) }
        if job.cancelled { return "" }
        say("Afinando el contorno…", 0.2)
        let main = FineCutout.refine(dataset: dataset)
        // A una persona no se la parte por capas: se abriría por las mangas.
        let person = FineCutout.isPerson(dataset: dataset, photo: main)
        if job.cancelled { return "" }
        track(job, "Colocando las fotos…", 0.2, 0.35, say)
        align(folder, job)
        if job.cancelled { return "" }
        track(job, "Preparando la foto 3D…", 0.35, 1, say)
        // Aparte: si falla, la foto 3D que hubiera se queda como estaba.
        let out = LayeredPhotoStage.file(folder), packed = folder.appending(path: "nueva.foto3d"), new = folder.appending(path: "foto3d_nueva", directoryHint: .isDirectory)
        defer { try? FileManager.default.removeItem(at: new) }
        try? FileManager.default.removeItem(at: new)
        try? FileManager.default.createDirectory(at: new, withIntermediateDirectories: true)
        var settings = EscCapasAjustes(central: main ?? -1, lado: os_proc_available_memory() > 2_500_000_000 ? 2048 : 1440, margen: -1, relieve_fondo: -1, partes: person ? 0 : 1), error = [CChar](repeating: 0, count: 512)
        let code = withExtendedLifetime((mesh, job)) {
            dataset.path.withCString { d in new.path.withCString { o in
                esc_foto_capas(d, mesh.handle, &settings, o, step, Unmanaged.passUnretained(job).toOpaque(), &error, error.count)
            } }
        }
        guard code == 0 else { return code == 1 ? "" : String(cString: error) }
        guard new.path.withCString({ a in packed.path.withCString { esc_capas_empaqueta(a, $0, &error, error.count) } }) == 0 else { return String(cString: error) }
        try? FileManager.default.removeItem(at: out)
        do { try FileManager.default.moveItem(at: packed, to: out) } catch { return error.localizedDescription }
        for old in ["foto3d", "foto3d.mp4", "modelo_fotos.usdz", "modelo_fotos.glb"] { try? FileManager.default.removeItem(at: folder.appending(path: old)) }
        // La foto del centro del recorrido, para la biblioteca.
        let all = ((try? FileManager.default.contentsOfDirectory(at: images, includingPropertiesForKeys: nil)) ?? []).filter { $0.pathExtension == "jpg" }.sorted { $0.lastPathComponent < $1.lastPathComponent }
        if !all.isEmpty { thumbnail(all[all.count / 2], folder, middle: false) }
        return nil
    }

    /// `middle`: solo la franja del horizonte, que es lo que se reconoce de una esfera. Si no, la foto, puesta de pie.
    private nonisolated static func thumbnail(_ url: URL, _ folder: URL, middle: Bool) {
        guard let image = UIImage(contentsOfFile: url.path), let cg = image.cgImage else { return }
        let side = CGFloat(480), size = CGSize(width: CGFloat(cg.width), height: CGFloat(cg.height))
        let format = UIGraphicsImageRendererFormat()
        format.scale = 1
        let small = UIGraphicsImageRenderer(size: CGSize(width: side, height: side), format: format).image { context in
            if middle {
                let k = side / (size.height * 0.45)
                image.draw(in: CGRect(x: side / 2 - size.width * k / 2, y: side / 2 - size.height * k / 2, width: size.width * k, height: size.height * k))
            } else {
                // El sensor da la foto tumbada cuando el iPhone está de pie.
                context.cgContext.translateBy(x: side / 2, y: side / 2)
                context.cgContext.rotate(by: .pi / 2)
                let k = side / min(size.width, size.height)
                image.draw(in: CGRect(x: -size.width * k / 2, y: -size.height * k / 2, width: size.width * k, height: size.height * k))
            }
        }
        try? small.jpegData(compressionQuality: 0.8)?.write(to: ScanFolder(url: folder).thumbnail, options: .atomic)
    }
}
