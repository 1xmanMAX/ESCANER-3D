import EscanerCore
import Foundation

/// Quedarse solo con el resultado: el modelo con fotos y una malla ligera para medir. Lo demás (fotos, volumen, grabación del sensor) son cientos de megas.
enum FinalVersion {
    private static func mark(_ folder: URL) -> URL { folder.appending(path: "por_aligerar.txt") }

    /// Al volver a la biblioteca se quedará solo la versión final. Hasta entonces se puede deshacer, mejorar o añadir datos.
    @MainActor static func schedule(_ folder: URL) {
        guard ScanSettings.shared.finalOnly, !ScanSettings.shared.saveTrainingData else { return }
        try? Data("Al terminar\n".utf8).write(to: mark(folder))
    }
    static func unschedule(_ folder: URL) { try? FileManager.default.removeItem(at: mark(folder)) }

    @MainActor private static var running = false
    /// Aligera los escaneos ya terminados. true si ha cambiado algo.
    @MainActor static func runPending() async -> Bool {
        guard !running else { return false }
        running = true
        defer { running = false }
        return await Task.detached(priority: .utility) { () -> Bool in
            var changed = false
            for folder in ScanStorage.allScans() where FileManager.default.fileExists(atPath: mark(folder).path) {
                unschedule(folder)
                let f = ScanFolder(url: folder)
                if f.isTour || f.isPhoto3D {
                    (leftovers(folder) + ["malla.ply", "crudo"].map { folder.appending(path: $0) }).forEach { try? FileManager.default.removeItem(at: $0) }
                    changed = true
                } else if let full = f.loadMesh() {
                    let light = full.lightened(textured: true, object: f.isObject, elementsFixed: f.elementsFixed) ?? full
                    let problem = keepOnly(folder, full: full, light: light)
                    await ScanReport.note(folder, problem ?? "Guardada solo la versión final")
                    changed = changed || problem == nil
                }
            }
            return changed
        }.value
    }

    /// Desde dónde se hicieron las fotos, para poder decir después qué se coló por un hueco: u32 n y, por foto, 12 f32 (posición, delante, arriba, fx/ancho, fy/alto, 0).
    private static func keepCameras(_ folder: URL) {
        guard let photos = KeyframeRecorder.read(folder.appending(path: "dataset")) else { return }
        var out = withUnsafeBytes(of: UInt32(photos.count).littleEndian) { Data($0) }
        for k in photos {
            let m = k.camToWorld, v: [Float] = [m.columns.3.x, m.columns.3.y, m.columns.3.z, m.columns.2.x, m.columns.2.y, m.columns.2.z, -m.columns.1.x, -m.columns.1.y, -m.columns.1.z,
                                                k.fx / Float(k.width), k.fy / Float(k.height), 0]
            v.withUnsafeBytes { out.append(contentsOf: $0) }
        }
        try? out.write(to: folder.appending(path: "camaras.bin"))
    }

    /// Posición media de la cámara, con el dataset o con lo que quedó de él.
    static func focus(_ folder: URL) -> SIMD3<Float>? {
        var p: [SIMD3<Float>] = []
        if let photos = KeyframeRecorder.read(folder.appending(path: "dataset")) {
            p = photos.map { SIMD3($0.camToWorld.columns.3.x, $0.camToWorld.columns.3.y, $0.camToWorld.columns.3.z) }
        } else if let d = try? Data(contentsOf: folder.appending(path: "camaras.bin")), d.count >= 4 {
            let n = Int(d.withUnsafeBytes { $0.loadUnaligned(as: UInt32.self) }.littleEndian)
            guard n < 100_000, d.count == 4 + n * 48 else { return nil }
            p = (0..<n).map { k in d.withUnsafeBytes { b in SIMD3(b.loadUnaligned(fromByteOffset: 4 + k * 48, as: Float.self), b.loadUnaligned(fromByteOffset: 8 + k * 48, as: Float.self), b.loadUnaligned(fromByteOffset: 12 + k * 48, as: Float.self)) } }
        }
        return p.isEmpty ? nil : p.reduce(.zero, +) / Float(p.count)
    }

    private static let heavy = ["dataset", "tsdf.bin", "cierre.bin", "tsdf_rehecho.bin", "puntos.ply", "malla_editada.ply", "malla_arkit_clasificada.obj", "export_ply.ply"]

    private static func leftovers(_ folder: URL) -> [URL] {
        // Las copias de mientras se entrenaba, solo si la escena está guardada en su sitio.
        let copies = ScanFolder(url: folder).splat == nil ? [] : ["splat_entrenamiento"]
        return ((heavy + copies).map { folder.appending(path: $0) } + ScanRecording.parts(folder)).filter { FileManager.default.fileExists(atPath: $0.path) }
    }

    /// Bytes que se liberarían. Bloqueante.
    static func savings(_ folder: URL) -> Int { leftovers(folder).reduce(0) { $0 + ScanStorage.size($1) } }

    /// Comprueba que el modelo guardado está entero y borra lo demás. nil = hecho; texto = por qué no, sin haber borrado nada. Bloqueante.
    static func keepOnly(_ folder: URL, full: ScanMesh, light: ScanMesh) -> String? {
        let fm = FileManager.default, model = PhotoTexture.url(folder)
        guard fm.fileExists(atPath: model.path) else { return "Falta el modelo con fotos: espera a que termine de prepararse." }
        var covered: Float = 0
        guard model.path.withCString({ esc_final_vale($0, full.handle, &covered) }) == 1 else {
            return String(format: "El modelo guardado solo cubre el %.0f %% del escaneo: no se borra nada.", covered * 100)
        }
        // La malla ligera, antes de borrar nada, y comprobando que se puede volver a leer.
        let mesh = folder.appending(path: "malla.ply"), new = folder.appending(path: "malla_final.ply")
        guard (try? light.export(to: new, format: .meshPLY)) != nil, let back = ScanMesh.load(new), back.triangleCount == light.triangleCount,
              (try? fm.replaceItemAt(mesh, withItemAt: new)) != nil else {
            try? fm.removeItem(at: new)
            return "No se ha podido guardar la versión ligera: no se borra nada."
        }
        keepCameras(folder)
        // Por dónde se pasó: sin eso, la escena no se podría pasear ni compartir.
        let path = folder.appending(path: "camino.txt"), poses = folder.appending(path: "dataset/sparse/0/images.txt")
        if ScanFolder(url: folder).splat != nil, fm.fileExists(atPath: poses.path) {
            try? fm.removeItem(at: path)
            guard (try? fm.copyItem(at: poses, to: path)) != nil else { return "No se ha podido guardar el recorrido de la escena: no se borra nada." }
        }
        for url in leftovers(folder) { try? fm.removeItem(at: url) }
        return nil
    }
}
