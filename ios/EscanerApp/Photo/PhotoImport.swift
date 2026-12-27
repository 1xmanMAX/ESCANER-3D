import CoreImage
import PhotosUI
import SwiftUI

/// Traer fotos o un vídeo del carrete a una carpeta, como JPEG ya girados.
enum PhotoImport {
    /// Cuántas han quedado, y si venían de un vídeo (van en orden). `progress`: texto nuevo, si cambia, y de 0 a 1.
    @MainActor static func bring(_ picked: [PhotosPickerItem], to images: URL, progress: @escaping @MainActor (String?, Double) -> Void) async throws -> (Int, Bool) {
        try FileManager.default.createDirectory(at: images, withIntermediateDirectories: true)
        progress("Copiando…", 0)
        var n = 0, video = false
        for (i, item) in picked.enumerated() {
            try Task.checkCancellation()
            if item.supportedContentTypes.contains(where: { $0.conforms(to: .movie) }) {
                guard !video, let movie = try await item.loadTransferable(type: MovieFile.self) else { continue }
                defer { try? FileManager.default.removeItem(at: movie.url) }
                progress("Eligiendo los fotogramas más nítidos…", 0)
                // Las fotos que hubiera antes son de otra cámara o tamaño.
                try? FileManager.default.removeItem(at: images)
                try FileManager.default.createDirectory(at: images, withIntermediateDirectories: true)
                n = try await VideoFrameExtractor.extract(video: movie.url, to: images) { p in Task { @MainActor in progress(nil, p) } }
                video = true
            } else if !video, let data = try await item.loadTransferable(type: Data.self) {
                let url = images.appending(path: String(format: "%05d.jpg", n))
                if await Task.detached(operation: { upright(data, to: url) }).value { n += 1 }
            }
            progress(nil, Double(i + 1) / Double(picked.count))
        }
        return (n, video)
    }

    /// JPEG ya girado: nuestras herramientas y las poses de Apple hablan de los mismos píxeles.
    private static func upright(_ data: Data, to url: URL) -> Bool {
        guard let image = CIImage(data: data, options: [.applyOrientationProperty: true]), let space = CGColorSpace(name: CGColorSpace.sRGB) else { return false }
        let zero = image.transformed(by: CGAffineTransform(translationX: -image.extent.minX, y: -image.extent.minY))
        // La focal le sirve a la fotogrametría; el giro ya está aplicado.
        let exif = image.properties[kCGImagePropertyExifDictionary as String] as? [String: Any]
        return (try? CIContext().writeJPEGRepresentation(of: zero.settingProperties(exif.map { [kCGImagePropertyExifDictionary as String: $0] } ?? [:]), to: url, colorSpace: space,
                                                         options: [kCGImageDestinationLossyCompressionQuality as CIImageRepresentationOption: 0.95])) != nil
    }
}
