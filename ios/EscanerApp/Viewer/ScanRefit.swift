import EscanerCore
import Foundation
import os

/// Rehacer un escaneo de ARKit con las posiciones corregidas (core/src/odometria/escaneo.rs). ARKit se desvía unos centímetros y el LiDAR mide algo de más: de ahí
/// salen las paredes dobles.
enum ScanRefit {
    private static func sparse(_ folder: URL) -> URL { folder.appending(path: "dataset/sparse/0") }
    /// Las posiciones que dio ARKit, mientras valen las corregidas. No es `images_arkit.txt`: ese lo usan y lo borran otros pasos.
    private static func original(_ folder: URL) -> URL { sparse(folder).appending(path: "images_escaner.txt") }
    /// Ya se ha intentado, haya servido o no.
    private static func mark(_ folder: URL) -> URL { folder.appending(path: "posicion.txt") }

    /// Hay con qué, y no se ha hecho ya.
    static func possible(_ folder: URL) -> Bool {
        // Si ya se corrigió todo el recorrido mientras se escaneaba, no: tomaría esas posiciones por las de ARKit y las corregiría dos veces.
        !FileManager.default.fileExists(atPath: RustScanner.closingFile(folder).path) && !ScanRecording.parts(folder).isEmpty && ScanFolder(url: folder).hasDataset && !FileManager.default.fileExists(atPath: mark(folder).path)
    }

    /// Volver a las posiciones de ARKit, que son las del volumen guardado y las de la malla sin mejorar.
    static func undo(_ folder: URL) {
        let fm = FileManager.default
        try? fm.removeItem(at: mark(folder))
        guard let data = try? Data(contentsOf: original(folder)), (try? data.write(to: sparse(folder).appending(path: "images.txt"), options: .atomic)) != nil else { return }
        try? fm.removeItem(at: original(folder))
        try? fm.removeItem(at: sparse(folder).appending(path: "images_arkit.txt"))
    }

    private final class Step { let go: (Double) -> Bool; init(_ go: @escaping (Double) -> Bool) { self.go = go } }

    /// Bloqueante. Texto vacío = cancelado.
    static func run(_ mesh: ScanMesh, _ folder: URL, _ progress: @escaping (Double) -> Bool) -> (ScanMesh?, String) {
        // Un escaneo largo pide algo más de 1 GB. Sin marcarlo como hecho: se puede volver a intentar.
        guard os_proc_available_memory() > 1_600_000_000 else { return (nil, "Falta memoria para corregir la posición. Cierra otras apps y pulsa «Mejorar».") }
        let fm = FileManager.default
        SplatTrainer.restorePoses(folder)
        undo(folder)
        let voxel = Float(ScanReport.load(folder)?.voxelMM ?? 0) / 1000, object: UInt8 = ScanFolder(url: folder).isObject ? 1 : 0
        let step = Step(progress)
        var out: OpaquePointer?, info = EscRehaceInforme(), error = [CChar](repeating: 0, count: 512)
        let code = withExtendedLifetime(step) {
            folder.path.withCString {
                esc_rehace($0, voxel, object, { v, user in Unmanaged<Step>.fromOpaque(user!).takeUnretainedValue().go(Double(v)) ? 1 : 0 }, Unmanaged.passUnretained(step).toOpaque(), &out, &info, &error, error.count)
            }
        }
        if code == 1 { return (nil, "") }
        try? Data("Posición revisada\n".utf8).write(to: mark(folder))
        if code == 2 { return (nil, "La posición del iPhone ya era buena: no hacía falta corregirla.") }
        guard code == 0, let out else { return (nil, "No se ha podido corregir la posición: \(String(cString: error))") }
        let made = ScanMesh(handle: out)
        // Al añadir datos se sigue desde el volumen de ARKit, y al terminar se vuelve a corregir todo.
        try? fm.removeItem(at: folder.appending(path: "tsdf_rehecho.bin"))
        var covered: Float = 0
        // Si la grabación se cortó, a la malla nueva le falta lo último: entonces no.
        esc_mesh_free(esc_mesh_releva(mesh.handle, made.handle, &covered)) // solo interesa cuánto cubre: la nueva ya trae el color de las fotos
        guard covered > 0.9 else {
            SplatTrainer.restorePoses(folder)
            return (nil, String(format: "Los datos guardados solo cubren el %.0f %% del escaneo: se queda como estaba.", covered * 100))
        }
        let arkit = sparse(folder).appending(path: "images_arkit.txt")
        try? fm.removeItem(at: original(folder))
        try? fm.moveItem(at: arkit, to: original(folder))
        return (made, String(format: "Posición corregida: %.1f mm de media. Capas dobles: del %.0f al %.0f %%. Medidas del LiDAR: %+.1f %%.",
                             info.movidas_mm, info.dobles_antes * 100, info.dobles_despues * 100, (info.escala - 1) * 100))
    }
}
