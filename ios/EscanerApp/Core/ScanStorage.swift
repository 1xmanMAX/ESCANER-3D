import Foundation

/// Carpeta de cada escaneo en Documents/Scans/<fecha>/ (visible en la app Archivos).
enum ScanStorage {
    static var root: URL {
        let url = URL.documentsDirectory.appending(path: "Scans", directoryHint: .isDirectory)
        try? FileManager.default.createDirectory(at: url, withIntermediateDirectories: true)
        return url
    }

    static func newScanFolder(prefix: String) -> URL {
        let f = DateFormatter()
        f.dateFormat = "yyyyMMdd-HHmmss"
        let url = root.appending(path: "\(prefix)-\(f.string(from: .now))", directoryHint: .isDirectory)
        try? FileManager.default.createDirectory(at: url, withIntermediateDirectories: true)
        return url
    }

    /// Tamaño legible de un archivo o de una carpeta entera.
    static func sizeText(_ url: URL) -> String { ByteCountFormatter.string(fromByteCount: Int64(size(url)), countStyle: .file) }

    /// Bytes de un archivo o de una carpeta entera.
    static func size(_ url: URL) -> Int {
        let keys: Set<URLResourceKey> = [.fileSizeKey, .isDirectoryKey]
        var total = (try? url.resourceValues(forKeys: keys))?.fileSize ?? 0
        if let all = FileManager.default.enumerator(at: url, includingPropertiesForKeys: Array(keys)) {
            total = 0
            for case let f as URL in all { total += (try? f.resourceValues(forKeys: keys))?.fileSize ?? 0 }
            if total == 0 { total = (try? url.resourceValues(forKeys: keys))?.fileSize ?? 0 }
        }
        return total
    }

    static func allScans() -> [URL] {
        let items = (try? FileManager.default.contentsOfDirectory(
            at: root, includingPropertiesForKeys: [.creationDateKey], options: .skipsHiddenFiles)) ?? []
        return items.sorted { $0.lastPathComponent > $1.lastPathComponent }
    }
}
