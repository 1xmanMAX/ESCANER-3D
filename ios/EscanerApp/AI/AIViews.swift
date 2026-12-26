import PhotosUI
import SwiftUI

struct AISettingsView: View {
    @State private var key = Keychain.get() ?? ""
    @AppStorage("geminiImageModel") private var model = "gemini-3-pro-image-preview"
    @AppStorage("modelServerURL") private var server = ""
    @State private var serverToken = Keychain.get(account: "modelServerToken") ?? ""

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
            Section {
                TextField("http://192.168.1.20:8000", text: $server)
                    .textInputAutocapitalization(.never).autocorrectionDisabled().keyboardType(.URL)
                SecureField("Token", text: $serverToken).onSubmit { Keychain.set(serverToken, account: "modelServerToken") }
                Button("Guardar token") { Keychain.set(serverToken, account: "modelServerToken") }
            } header: { Text("Servidor propio de modelos 3D") } footer: {
                Text("Opcional. Genera el modelo 3D completo a partir de una foto en un ordenador con GPU (ml/servidor_3d). Con un escaneo LiDAR del objeto, la app le da su tamaño real.")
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
    @State private var result: ScanResult?

    var body: some View {
        Form {
            Section("1. Foto del objeto") {
                PhotosPicker("Elegir foto", selection: $item, matching: .images)
                if let photo, let ui = UIImage(data: photo) {
                    Image(uiImage: ui).resizable().scaledToFit().frame(maxHeight: 220)
                }
                TextField("¿Qué es? (p. ej. «carrito de juguete rojo»)", text: $hint)
            }
            if let server = ModelServer.configured {
                Section {
                    Button("Generar modelo 3D completo") { Task { await generateModel(server) } }.disabled(photo == nil || running)
                } header: { Text("Con tu servidor (recomendado)") } footer: {
                    Text("Sin medidas reales. Para tenerlas, escanea el objeto y usa «Aislar objeto» → «Completar con IA».")
                }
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
        .toolbar { NavigationLink("Claves") { Lazy { AISettingsView() } } }
        .navigationDestination(item: $result) { MeshResultView(result: $0) }
        .onChange(of: item) { _, new in
            Task { photo = try? await new?.loadTransferable(type: Data.self) }
        }
    }

    private func generateModel(_ server: ModelServer) async {
        guard let photo, let jpeg = UIImage(data: photo)?.jpegData(compressionQuality: 0.92) else { return }
        running = true
        status = "Generando el modelo en el servidor…"
        defer { running = false }
        do {
            let mesh = try await server.generate(photo: jpeg, type: "image/jpeg")
            let out = ScanStorage.newScanFolder(prefix: "ia3d")
            try? mesh.export(to: out.appending(path: "malla.ply"), format: .meshPLY)
            status = ""
            result = ScanResult(mesh: mesh, folder: out)
        } catch { status = "Error: \(error.localizedDescription)" }
    }

    private func run() async {
        guard let photo, let key = Keychain.get(), !key.isEmpty else {
            status = "Falta tu clave de Gemini: ponla en «Claves», arriba."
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
