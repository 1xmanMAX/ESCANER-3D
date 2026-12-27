import EscanerCore
import Foundation
import UniformTypeIdentifiers

/// Archivos compartidos desde esta app (.html, o nuestros formatos sueltos): se añaden a la biblioteca.
enum SharedInbox {
    static let arrived = Notification.Name("escaner.archivo-recibido")
    static let types: [UTType] = [.html] + ["esc3d", "foto3d"].compactMap { UTType(filenameExtension: $0) }

    struct Bad: LocalizedError { let text: String; var errorDescription: String? { text } }

    static func take(_ url: URL) async throws {
        try await Task.detached(priority: .userInitiated) {
            let ours = url.startAccessingSecurityScopedResource()
            defer { if ours { url.stopAccessingSecurityScopedResource() } }
            let fm = FileManager.default, tmp = fm.temporaryDirectory.appending(path: "recibido-\(UUID().uuidString)", directoryHint: .isDirectory)
            defer { try? fm.removeItem(at: tmp) }
            try fm.createDirectory(at: tmp, withIntermediateDirectories: true)
            switch url.pathExtension.lowercased() {
            case "foto3d": try fm.copyItem(at: url, to: LayeredPhotoStage.file(tmp))
            case "esc3d":
                try fm.copyItem(at: url, to: PhotoTexture.url(tmp))
                guard CompactModel.scene(PhotoTexture.url(tmp)) != nil else { throw Bad(text: "El modelo está dañado.") }
            default:
                var error = [CChar](repeating: 0, count: 256)
                guard url.path.withCString({ h in tmp.path.withCString { esc_html_abre(h, $0, &error, error.count) } }) == 0 else { throw Bad(text: "No se puede abrir: \(String(cString: error)).") }
            }
            let folder = ScanStorage.newScanFolder(prefix: ScanFolder(url: tmp).isTour ? "recorrido" : ScanFolder(url: tmp).isPhoto3D ? "foto3d" : ScanFolder(url: tmp).splat != nil ? "escena" : "hibrido")
            for f in try fm.contentsOfDirectory(at: tmp, includingPropertiesForKeys: nil) {
                let to = folder.appending(path: f.lastPathComponent)
                try? fm.removeItem(at: to)
                try fm.moveItem(at: f, to: to)
            }
            if !fm.fileExists(atPath: folder.appending(path: "nombre.txt").path) { ScanFolder(url: folder).rename(url.deletingPathExtension().lastPathComponent) }
        }.value
        await MainActor.run { NotificationCenter.default.post(name: arrived, object: nil) }
    }
}
