import PhotosUI
import SwiftUI

/// Modo fotos/vídeo: importar un vídeo (o fotos), elegir fotogramas nítidos y reconstruir en el dispositivo.
struct PhotoScanView: View {
    @State private var item: PhotosPickerItem?
    @State private var status = "Graba un vídeo rodeando el objeto despacio (2–3 vueltas a distintas alturas) e impórtalo."
    @State private var progress: Double?
    @State private var modelURL: URL?

    var body: some View {
        Form {
            Section {
                Text(status)
                if let progress { ProgressView(value: progress) }
            }
            Section {
                PhotosPicker("Importar vídeo o fotos", selection: $item, matching: .any(of: [.videos, .images]))
                    .disabled(progress != nil)
            }
            if let modelURL {
                Section("Resultado") {
                    ShareLink("Compartir modelo USDZ", item: modelURL)
                    Text(modelURL.deletingLastPathComponent().lastPathComponent).font(.caption)
                }
            }
            Section("Consejos de precisión") {
                Text("• Luz uniforme, sin reflejos ni objetos transparentes.")
                Text("• Solapamiento alto: cada punto debe verse en ≥ 3 fotos.")
                Text("• Para escala métrica exacta usa el modo LiDAR + Fotos.")
            }
        }
        .navigationTitle("Fotos / Vídeo")
        .onChange(of: item) { _, new in if let new { Task { await process(new) } } }
    }

    private func process(_ item: PhotosPickerItem) async {
        let folder = ScanStorage.newScanFolder(prefix: "fotos")
        let images = folder.appending(path: "images", directoryHint: .isDirectory)
        try? FileManager.default.createDirectory(at: images, withIntermediateDirectories: true)
        progress = 0
        defer { progress = nil }
        do {
            guard let movie = try await item.loadTransferable(type: MovieFile.self) else {
                status = "Selecciona un vídeo (para fotos sueltas usa la app Archivos → carpeta images)."
                return
            }
            status = "Seleccionando fotogramas nítidos (Metal)…"
            let n = try await VideoFrameExtractor.extract(video: movie.url, to: images) { p in
                Task { @MainActor in progress = p * 0.2 }
            }
            status = "Reconstruyendo con \(n) fotos en el dispositivo…"
            modelURL = try await PhotogrammetryReconstructor.reconstruct(images: images, output: folder) { p in
                Task { @MainActor in progress = 0.2 + p * 0.8 }
            }
            status = "Listo: modelo generado con \(n) fotos."
        } catch {
            status = "Error: \(error.localizedDescription)"
        }
    }
}

struct MovieFile: Transferable {
    let url: URL
    static var transferRepresentation: some TransferRepresentation {
        FileRepresentation(contentType: .movie) { SentTransferredFile($0.url) } importing: { received in
            let dst = URL.temporaryDirectory.appending(path: UUID().uuidString + ".mov")
            try FileManager.default.copyItem(at: received.file, to: dst)
            return Self(url: dst)
        }
    }
}
