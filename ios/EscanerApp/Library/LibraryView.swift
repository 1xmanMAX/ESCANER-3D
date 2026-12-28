import SceneKit
import simd
import SwiftUI

/// Un escaneo guardado, tal como se enseña en la biblioteca.
struct ScanEntry: Identifiable, Hashable {
    let url: URL
    var name: String
    let kind: String
    let symbol: String
    let date: Date
    var thumbnail: URL?
    let warnings: Int
    let interrupted: Bool
    var id: URL { url }

    private static let kinds: [(prefix: String, kind: String, symbol: String)] = [
        ("rapido", "Rápido", "bolt.fill"), ("lidar", "Solo LiDAR", "dot.radiowaves.right"), ("hibrido", "LiDAR + fotos", "square.3.layers.3d"),
        ("objectcapture", "Guiado", "viewfinder"), ("habitacion", "Habitación", "house"), ("fotos", "Solo fotos", "camera.fill"),
        ("foto3d", "Foto 3D", "person.crop.rectangle.fill"), ("recorrido", "Recorrido 360", "pano.fill"), ("escena", "Escena", "sparkles"), ("ia", "IA", "sparkles"),
    ]

    /// nil si la carpeta no tiene nada que enseñar (se abrió la cámara y no se escaneó). Lee el disco: fuera del hilo principal.
    init?(_ url: URL) {
        let f = ScanFolder(url: url)
        guard f.hasMesh || f.model != nil || f.splat != nil || f.hasDataset || f.isPhoto3D else { return nil }
        self.url = url
        let base = url.lastPathComponent
        let k = Self.kinds.first { base.hasPrefix($0.prefix) }
        kind = k?.kind ?? "Escaneo"
        symbol = k?.symbol ?? "cube"
        date = (try? url.resourceValues(forKeys: [.creationDateKey]))?.creationDate ?? .distantPast
        name = f.name ?? "\(kind) · \(date.formatted(.dateTime.day().month(.abbreviated).hour().minute()))"
        thumbnail = FileManager.default.fileExists(atPath: f.thumbnail.path) ? f.thumbnail : nil
        warnings = ScanReport.load(url)?.problems.filter(\.serious).count ?? 0
        interrupted = f.interrupted
    }

    static func all() -> [ScanEntry] { ScanStorage.allScans().compactMap(ScanEntry.init).sorted { $0.date > $1.date } }
}

/// Miniaturas de los modelos: se dibujan una vez y se guardan con el escaneo.
enum Thumbnail {
    /// Bloqueante. `mesh` nil = la del archivo con fotos o, si no hay, la malla guardada.
    static func make(_ folder: URL, mesh: ScanMesh? = nil) -> Bool {
        let f = ScanFolder(url: folder)
        let scene: SCNScene
        if mesh == nil || f.photoModel != nil, let model = f.model, let s = CompactModel.open(model) {
            scene = s
            s.rootNode.enumerateHierarchy { n, _ in n.geometry?.materials.forEach { $0.isDoubleSided = true } }
        } else if let m = mesh ?? ScanMesh.load(folder.appending(path: "malla.ply")) {
            scene = SCNScene()
            scene.rootNode.addChildNode(SCNNode(geometry: MeshViewer.geometry(m)))
        } else {
            return false
        }
        guard let device = MTLCreateSystemDefaultDevice() else { return false }
        let (lo, hi) = scene.rootNode.boundingBox
        let center = SIMD3((lo.x + hi.x) / 2, (lo.y + hi.y) / 2, (lo.z + hi.z) / 2)
        let radius = max(simd_length(SIMD3(hi.x - lo.x, hi.y - lo.y, hi.z - lo.z)) / 2, 0.01)
        let camera = SCNNode()
        camera.camera = SCNCamera()
        camera.camera?.fieldOfView = 40
        camera.camera?.zNear = Double(radius) * 0.01
        camera.camera?.zFar = Double(radius) * 10
        camera.simdPosition = center + simd_normalize(SIMD3<Float>(0.6, 0.55, 1)) * radius * 2.3
        camera.simdLook(at: center)
        scene.rootNode.addChildNode(camera)
        scene.background.contents = UIColor.secondarySystemBackground
        let renderer = SCNRenderer(device: device, options: nil)
        renderer.scene = scene
        renderer.pointOfView = camera
        renderer.autoenablesDefaultLighting = true
        let image = renderer.snapshot(atTime: 0, with: CGSize(width: 480, height: 480), antialiasingMode: .multisampling4X)
        guard let jpeg = image.jpegData(compressionQuality: 0.8) else { return false }
        return (try? jpeg.write(to: f.thumbnail, options: .atomic)) != nil
    }
}

struct LibraryView: View {
    /// Ir a la pestaña de escanear.
    var scan: () -> Void = {}
    @State private var scans: [ScanEntry]?
    @State private var search = ""
    @State private var opening: URL?
    @State private var opened: ScanResult?
    @State private var model: ScanEntry?
    @State private var tour: ScanEntry?
    @State private var photo: ScanEntry?
    @State private var failed = false
    @State private var renaming: ScanEntry?
    @State private var newName = ""
    @State private var deleting: ScanEntry?

    @State private var bringing = false
    @State private var bringProblem: String?
    private var visible: [ScanEntry] { (scans ?? []).filter { search.isEmpty || $0.name.localizedCaseInsensitiveContains(search) || $0.kind.localizedCaseInsensitiveContains(search) } }

    var body: some View {
        ScrollView {
            LazyVGrid(columns: [GridItem(.adaptive(minimum: 160), spacing: 14)], spacing: 18) {
                ForEach(visible) { s in
                    Button { open(s) } label: { ScanCard(entry: s, opening: opening == s.url) }
                        .buttonStyle(.plain)
                        .disabled(opening != nil)
                        .contextMenu { menu(s) }
                }
            }
            .padding()
        }
        .overlay {
            if scans == nil {
                ProgressView()
            } else if scans?.isEmpty == true {
                ContentUnavailableView {
                    Label("Aún no hay escaneos", systemImage: "cube.transparent")
                } description: { Text("Lo que escanees aparecerá aquí.") } actions: { Button("Escanear algo", action: scan).buttonStyle(.borderedProminent) }
            } else if visible.isEmpty {
                ContentUnavailableView.search(text: search)
            }
        }
        .navigationTitle("Biblioteca")
        .searchable(text: $search, prompt: "Buscar escaneos")
        .toolbar {
            Button { bringing = true } label: { Label("Abrir un archivo compartido", systemImage: "square.and.arrow.down") }
            NavigationLink { Lazy { ProjectListView() } } label: { Label("Proyectos", systemImage: "building.2") }
        }
        .fileImporter(isPresented: $bringing, allowedContentTypes: SharedInbox.types) { r in if case .success(let url) = r { bring(url) } }
        .onReceive(NotificationCenter.default.publisher(for: SharedInbox.arrived)) { _ in reload() }
        .alert("No se pudo abrir el archivo", isPresented: Binding(get: { bringProblem != nil }, set: { if !$0 { bringProblem = nil } })) {} message: { Text(bringProblem ?? "") }
        .navigationDestination(item: $opened) { MeshResultView(result: $0) }
        .navigationDestination(item: $model) { e in
            let f = ScanFolder(url: e.url)
            // Una escena recibida no tiene nada más que enseñar.
            if let s = f.splat, f.model == nil, !f.hasDataset { SplatViewerScreen(url: s) } else { ModelView(entry: e) }
        }
        .navigationDestination(item: $tour) { TourScreen(folder: $0.url) }
        .navigationDestination(item: $photo) { Photo3DScreen(folder: $0.url) }
        .onAppear { reload() }
        .task { if await FinalVersion.runPending() { reload() } }
        .refreshable { reload() }
        .alert("No se pudo abrir el escaneo", isPresented: $failed) {} message: { Text("El archivo está dañado o no tiene superficie.") }
        .alert("Cambiar el nombre", isPresented: Binding(get: { renaming != nil }, set: { if !$0 { renaming = nil } }), presenting: renaming) { s in
            TextField("Nombre", text: $newName)
            Button("Guardar") { ScanFolder(url: s.url).rename(newName); reload() }
            Button("Cancelar", role: .cancel) {}
        }
        .confirmationDialog("¿Borrar este escaneo con sus fotos? No se puede deshacer.", isPresented: Binding(get: { deleting != nil }, set: { if !$0 { deleting = nil } }),
                            titleVisibility: .visible, presenting: deleting) { s in
            Button("Borrar «\(s.name)»", role: .destructive) {
                PhotoTexture.running(s.url)?.cancel()
                try? FileManager.default.removeItem(at: s.url)
                reload()
            }
        }
    }

    @ViewBuilder private func menu(_ s: ScanEntry) -> some View {
        Button("Cambiar el nombre", systemImage: "pencil") { newName = s.name; renaming = s }
        let f = ScanFolder(url: s.url)
        if let m = f.model { ShareModel(url: m, title: s.name) }
        if LayeredPhotoStage.exists(s.url) { ShareModel(url: LayeredPhotoStage.file(s.url), title: s.name) }
        if f.isTour { ShareLink(item: SharedWeb(source: .file(Tour.folder(s.url)), title: s.name), preview: SharePreview(s.name)) { Label("Compartir", systemImage: "square.and.arrow.up") } }
        if !f.shareData.isEmpty { ShareLink(items: f.shareData) { Label("Enviar informe y datos", systemImage: "paperplane") } }
        ShareLink(item: s.url) { Label("Compartir todos los archivos", systemImage: "folder") }
        Button("Borrar", systemImage: "trash", role: .destructive) { deleting = s }
    }

    private func bring(_ url: URL) {
        Task {
            do { try await SharedInbox.take(url); reload() } catch { bringProblem = error.localizedDescription }
        }
    }

    private func open(_ s: ScanEntry) {
        if ScanFolder(url: s.url).isTour { tour = s; return }
        if ScanFolder(url: s.url).isPhoto3D { photo = s; return }
        guard ScanFolder(url: s.url).hasMesh else { model = s; return }
        opening = s.url
        Task {
            let mesh = await Task.detached { ScanFolder(url: s.url).loadMesh() }.value
            opening = nil
            if let mesh { opened = ScanResult(mesh: mesh, folder: s.url) } else { failed = true }
        }
    }

    private func reload() {
        Task {
            var list = await Task.detached { ScanEntry.all() }.value
            scans = list
            // Las que falten, de una en una: abrir un modelo ocupa memoria.
            for i in list.indices where list[i].thumbnail == nil && !list[i].interrupted {
                let url = list[i].url
                guard await Task.detached(priority: .utility, operation: { autoreleasepool { Thumbnail.make(url) } }).value else { continue }
                list[i].thumbnail = ScanFolder(url: url).thumbnail
                if let k = scans?.firstIndex(where: { $0.url == url }) { scans?[k].thumbnail = list[i].thumbnail }
            }
        }
    }
}

private struct ScanCard: View {
    let entry: ScanEntry
    let opening: Bool

    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            ZStack {
                RoundedRectangle(cornerRadius: 16).fill(Color(.secondarySystemBackground))
                if let t = entry.thumbnail, let image = UIImage(contentsOfFile: t.path) {
                    Image(uiImage: image).resizable().scaledToFill()
                } else {
                    Image(systemName: entry.interrupted ? "arrow.counterclockwise" : entry.symbol).font(.largeTitle).foregroundStyle(.secondary)
                }
                if opening { ProgressView().controlSize(.large).padding().background(.regularMaterial, in: Circle()) }
            }
            .aspectRatio(1, contentMode: .fit)
            .clipShape(RoundedRectangle(cornerRadius: 16))
            .overlay(alignment: .topTrailing) {
                if entry.warnings > 0 {
                    Image(systemName: "exclamationmark.triangle.fill").foregroundStyle(.orange).padding(8).background(.regularMaterial, in: Circle()).padding(6)
                        .accessibilityLabel("Con avisos")
                }
            }
            Text(entry.name).font(.subheadline.weight(.semibold)).lineLimit(1)
            Label(entry.interrupted ? "Sin terminar: toca para recuperar" : entry.kind, systemImage: entry.symbol)
                .font(.caption).foregroundStyle(entry.interrupted ? .orange : .secondary).lineLimit(1)
        }
        .contentShape(Rectangle())
        .accessibilityElement(children: .combine)
        .accessibilityAddTraits(.isButton)
    }
}

/// Escaneos sin malla propia: captura guiada, habitación, fotos, IA y escenas rápidas.
struct ModelView: View {
    let entry: ScanEntry
    @State private var chrome = true
    var body: some View {
        let f = ScanFolder(url: entry.url)
        FullScreenViewer(title: entry.name, chrome: $chrome) {
            if let m = f.model { TexturedViewer(url: m) } else if f.splat == nil {
                ContentUnavailableView("Solo hay fotos", systemImage: "photo.on.rectangle", description: Text("Puedes crear una escena con ellas."))
            } else { ContentUnavailableView("Escena con calidad de foto", systemImage: "sparkles") }
        } left: {
            if let s = f.splat { NavigationLink { SplatViewerScreen(url: s) } label: { SideLabel("Ver escena", "sparkles") } }
            if f.hasDataset { NavigationLink { Lazy { SplatTrainView(scanFolder: entry.url) } } label: { SideLabel(f.splat == nil ? "Crear escena" : "Repetir", "wand.and.stars") } }
        } right: {
            if let m = f.model { ShareModel(url: m, title: entry.name, side: true) }
            ShareLink(item: entry.url) { SideLabel("Archivos", "folder") }
        } bottom: { EmptyView() }
        .buttonStyle(.plain)
    }
}
