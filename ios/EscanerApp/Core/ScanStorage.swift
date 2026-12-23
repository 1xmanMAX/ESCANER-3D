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

    static func allScans() -> [URL] {
        let items = (try? FileManager.default.contentsOfDirectory(
            at: root, includingPropertiesForKeys: [.creationDateKey], options: .skipsHiddenFiles)) ?? []
        return items.sorted { $0.lastPathComponent > $1.lastPathComponent }
    }
}
