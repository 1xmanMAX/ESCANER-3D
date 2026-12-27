import CoreTransferable
import EscanerCore
import Foundation
import UniformTypeIdentifiers

/// Un solo archivo .html que se abre en cualquier navegador, sin instalar nada y sin conexión (core/src/html.rs). Se prepara al compartirlo.
struct SharedWeb: Transferable {
    enum Source {
        /// Un `.esc3d`, un `.foto3d`, la carpeta de un recorrido o el `splat.ply` de una escena con su recorrido.
        case file(URL)
        /// Una malla sin fotos.
        case mesh(ScanMesh)
    }
    let source: Source
    let title: String

    static func supports(_ url: URL) -> Bool { [CompactModel.fileExtension, "foto3d"].contains(url.pathExtension) }

    static var transferRepresentation: some TransferRepresentation {
        FileRepresentation(exportedContentType: .html) { item in SentTransferredFile(try await Task.detached(priority: .userInitiated) { try item.write() }.value) }
    }

    /// Bloqueante.
    private func write() throws -> URL {
        let bad = CharacterSet(charactersIn: "/\\:?%*|\"<>").union(.controlCharacters)
        let name = title.components(separatedBy: bad).joined(separator: "-").trimmingCharacters(in: .whitespaces)
        let folder = FileManager.default.temporaryDirectory.appending(path: "web-\(UUID().uuidString)", directoryHint: .isDirectory)
        try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
        let out = folder.appending(path: "\(name.isEmpty ? "Escaneo 3D" : String(name.prefix(60))).html")
        var error = [CChar](repeating: 0, count: 256)
        let code = title.withCString { t in out.path.withCString { o in
            switch source {
            case .file(let url): url.path.withCString { esc_html($0, nil, t, o, &error, error.count) }
            case .mesh(let m): esc_html(nil, m.handle, t, o, &error, error.count)
            }
        } }
        guard code == 0 else { throw NSError(domain: "Escaner3D", code: 1, userInfo: [NSLocalizedDescriptionKey: String(cString: error)]) }
        return out
    }
}
