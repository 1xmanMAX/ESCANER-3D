import PhotosUI
import SwiftUI

struct AISettingsView: View {
    @State private var key = Keychain.get() ?? ""
    @AppStorage("geminiImageModel") private var model = "gemini-3-pro-image-preview"

    var body: some View {
        Form {
            Section {
                SecureField("API key de Gemini", text: $key)
                    .textInputAutocapitalization(.never).autocorrectionDisabled()
                    .onSubmit { Keychain.set(key) }
                Button("Guardar en el Llavero") { Keychain.set(key) }
            } footer: {
                Text("Consíguela en aistudio.google.com. Se guarda solo en este dispositivo.")
            }
            Section {
                TextField("Modelo de imagen", text: $model)
                    .textInputAutocapitalization(.never).autocorrectionDisabled()
            } header: { Text("Modelo (Nano Banana)") } footer: {
                Text("Pon aquí el ID del modelo de imagen que quieras usar (p. ej. el de Nano Banana 3 cuando esté disponible en tu cuenta).")
            }
        }
        .navigationTitle("IA")
    }
}

/// Modo IA: una foto → vistas orbitales coherentes con Gemini → dataset con poses teóricas.
struct AIGenerateView: View {
    @AppStorage("geminiImageModel") private var model = "gemini-3-pro-image-preview"
    @State private var item: PhotosPickerItem?
    @State private var photo: Data?
    @State private var hint = ""
    @State private var views: [MultiViewGenerator.GeneratedView] = []
    @State private var status = ""
    @State private var running = false
    @State private var progress = 0.0
    @State private var folder: URL?

    var body: some View {
        Form {
            Section("1. Foto del objeto") {
                PhotosPicker("Elegir foto", selection: $item, matching: .images)
                if let photo, let ui = UIImage(data: photo) {
                    Image(uiImage: ui).resizable().scaledToFit().frame(maxHeight: 220)
                }
                TextField("¿Qué es? (p. ej. «carrito de juguete rojo»)", text: $hint)
            }
            Section("2. Generar vistas (16: 8 ángulos × 2 alturas)") {
                Button(running ? "Generando…" : "Generar con Gemini") { Task { await run() } }
                    .disabled(photo == nil || running)
                if running { ProgressView(value: progress) }
                if !status.isEmpty { Text(status).font(.callout) }
            }
            if !views.isEmpty {
                Section("Vistas generadas") {
                    ScrollView(.horizontal) {
                        HStack {
                            ForEach(views, id: \.file) { v in
                                VStack {
                                    if let ui = UIImage(contentsOfFile: v.file.path) {
                                        Image(uiImage: ui).resizable().scaledToFit().frame(height: 120)
                                    }
                                    Text("\(Int(v.azimuth))° / \(Int(v.elevation))°").font(.caption2)
                                }
                            }
                        }
                    }
                }
                if let folder {
                    Section("3. Reconstruir") {
                        Text("Dataset con poses en \(folder.lastPathComponent)/ (formato COLMAP). Reconstrúyelo con Gaussian Splatting (Brush) o WorldMirror 3 en servidor; ver docs/ARQUITECTURA.md.")
                            .font(.caption)
                        ShareLink("Compartir dataset", item: folder)
                    }
                }
            }
        }
        .navigationTitle("Generar con IA")
        .onChange(of: item) { _, new in
            Task { photo = try? await new?.loadTransferable(type: Data.self) }
        }
    }

    private func run() async {
        guard let photo, let key = Keychain.get(), !key.isEmpty else {
            status = "Configura tu API key en Ajustes de IA."
            return
        }
        running = true
        defer { running = false }
        let jpeg = UIImage(data: photo)?.jpegData(compressionQuality: 0.9) ?? photo
        let out = ScanStorage.newScanFolder(prefix: "ia")
        folder = out
        let gen = MultiViewGenerator(client: GeminiClient(apiKey: key, imageModel: model))
        do {
            views = try await gen.generate(from: jpeg, objectHint: hint, into: out) { i, n in
                Task { @MainActor in progress = Double(i) / Double(n); status = "Vista \(i)/\(n)" }
            }
            status = "Listo: \(views.count) vistas."
        } catch {
            status = "Error: \(error.localizedDescription)"
        }
    }
}
