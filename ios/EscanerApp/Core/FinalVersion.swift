import EscanerCore
import Foundation

/// Quedarse solo con el resultado: el modelo con fotos y una malla ligera para medir. Lo demás (fotos, volumen, grabación del sensor) son cientos de megas.
enum FinalVersion {
    private static let heavy = ["dataset", "tsdf.bin", "tsdf_rehecho.bin", "puntos.ply", "malla_editada.ply", "malla_arkit_clasificada.obj", "export_ply.ply"]

    private static func leftovers(_ folder: URL) -> [URL] {
        (heavy.map { folder.appending(path: $0) } + ScanRecording.parts(folder)).filter { FileManager.default.fileExists(atPath: $0.path) }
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
        for url in leftovers(folder) { try? fm.removeItem(at: url) }
        return nil
    }
}
