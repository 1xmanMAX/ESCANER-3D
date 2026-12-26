import SceneKit
import SwiftUI

/// Visor 3D de la malla de Rust con SceneKit (Metal por debajo).
struct MeshViewer: UIViewRepresentable {
    let mesh: ScanMesh
    var points = false

    func makeUIView(context: Context) -> SCNView {
        let view = SCNView()
        view.scene = SCNScene()
        view.allowsCameraControl = true
        view.autoenablesDefaultLighting = true
        view.backgroundColor = .systemBackground
        view.antialiasingMode = .multisampling4X
        let node = SCNNode(geometry: Self.geometry(mesh, points: points))
        view.scene?.rootNode.addChildNode(node)
        return view
    }

    func updateUIView(_ uiView: SCNView, context: Context) {}

    static func geometry(_ m: ScanMesh, points: Bool = false) -> SCNGeometry {
        let n = m.vertexCount
        let pos = SCNGeometrySource(data: Data(buffer: m.positions), semantic: .vertex, vectorCount: n,
            usesFloatComponents: true, componentsPerVector: 3, bytesPerComponent: 4, dataOffset: 0, dataStride: 12)
        let nrm = SCNGeometrySource(data: Data(buffer: m.normals), semantic: .normal, vectorCount: n,
            usesFloatComponents: true, componentsPerVector: 3, bytesPerComponent: 4, dataOffset: 0, dataStride: 12)
        // SceneKit no normaliza los colores de 8 bits (salen saturados) y los espera en espacio lineal.
        let linear = (0..<256).map { v -> Float in
            let c = Float(v) / 255
            return c <= 0.04045 ? c / 12.92 : pow((c + 0.055) / 1.055, 2.4)
        }
        let rgb = m.colors.map { linear[Int($0)] }
        let col = SCNGeometrySource(data: rgb.withUnsafeBufferPointer { Data(buffer: $0) }, semantic: .color, vectorCount: n,
            usesFloatComponents: true, componentsPerVector: 3, bytesPerComponent: 4, dataOffset: 0, dataStride: 12)
        let el: SCNGeometryElement
        if points {
            el = SCNGeometryElement(data: (0..<UInt32(n)).map { $0 }.withUnsafeBufferPointer { Data(buffer: $0) },
                                    primitiveType: .point, primitiveCount: n, bytesPerIndex: 4)
            el.pointSize = 6
            el.minimumPointScreenSpaceRadius = 1.5
            el.maximumPointScreenSpaceRadius = 6
        } else {
            el = SCNGeometryElement(data: Data(buffer: m.indices), primitiveType: .triangles, primitiveCount: m.triangleCount, bytesPerIndex: 4)
        }
        let g = SCNGeometry(sources: [pos, nrm, col], elements: [el])
        let mat = SCNMaterial()
        mat.lightingModel = points ? .constant : .physicallyBased
        mat.roughness.contents = 0.8
        mat.isDoubleSided = true
        g.materials = [mat]
        return g
    }
}

struct MeshResultView: View {
    let result: ScanResult
    /// Solo al ver un proyecto completo: permite repartir la corrección de los puntos de control.
    var project: ProjectController?
    @State private var mesh: ScanMesh
    @State private var version = 0
    @State private var exported: [URL] = []
    private enum Look { case photos, mesh, points }
    @State private var look = Look.mesh
    @State private var texture = PhotoTexture()
    /// Versión aplanada y simplificada de `mesh`: la que se enseña y se exporta si está activada.
    @State private var light: ScanMesh?
    /// Versión de la malla para la que se hizo (o se está haciendo) la textura.
    @State private var texturedVersion = -1
    @State private var folderSize = "…"
    @State private var sharing = false
    @State private var refiner = ShapeRefiner()
    /// La malla de antes de afinar, para volver atrás.
    @State private var beforeRefining: ScanMesh?

    init(result: ScanResult, project: ProjectController? = nil) {
        self.result = result
        self.project = project
        _mesh = State(initialValue: result.mesh)
    }

    var body: some View {
        VStack(spacing: 0) {
            if look == .photos, case .ready(let url) = texture.state {
                TexturedViewer(url: url).id(version)
            } else {
                MeshViewer(mesh: look == .mesh ? output : mesh, points: look == .points).id("\(version)-\(look)-\(light == nil)")
            }
            Picker("Vista", selection: $look) {
                if case .ready = texture.state { Text("Con fotos").tag(Look.photos) }
                Text("Malla").tag(Look.mesh)
                Text("Nube de puntos").tag(Look.points)
            }
            .pickerStyle(.segmented)
            .padding(8)
            List {
                Text("\(output.triangleCount) triángulos" + (light == nil ? "" : " (de \(mesh.triangleCount))") + (version > 0 ? " · editada" : ""))
                if ScanFolder(url: result.folder).hasDataset { textureRow; refineRow }
                Button {
                    sharing = true
                    let (m, url) = (output, result.folder.appending(path: "modelo_3d.usdz"))
                    Task {
                        let ok = await Task.detached { () -> Bool in
                            let scene = SCNScene()
                            scene.rootNode.addChildNode(SCNNode(geometry: MeshViewer.geometry(m)))
                            return scene.write(to: url, options: nil, delegate: nil, progressHandler: nil)
                        }.value
                        sharing = false
                        if ok { exported = [url] }
                    }
                } label: {
                    HStack { Label("Preparar la malla sin fotos para compartir", systemImage: "square.and.arrow.up"); if sharing { Spacer(); ProgressView() } }
                }
                .disabled(sharing)
                if let url = exported.first { ShareLink("Compartir \(url.lastPathComponent) (\(ScanStorage.sizeText(url)))", item: url) }
                NavigationLink { Lazy { MeshToolsView(mesh: $mesh, version: $version, folder: result.folder) } } label: {
                    Label("Medir y recortar", systemImage: "ruler")
                }
                NavigationLink {
                    Lazy { GeoreferenceView(mesh: mesh, folder: result.folder, project: project) }
                } label: { Label("Georreferenciar con puntos de control", systemImage: "mappin.and.ellipse") }
                if ScanFolder(url: result.folder).hasDataset {
                    NavigationLink { Lazy { SplatTrainView(scanFolder: result.folder) } } label: {
                        Label("Entrenar Gaussian Splat (fotos + LiDAR)", systemImage: "sparkles")
                    }
                }
                let data = ScanFolder(url: result.folder).recording
                if !data.isEmpty {
                    ShareLink(items: data) { Label("Enviar datos del escaneo (\(data.count) \(data.count == 1 ? "archivo" : "archivos"))", systemImage: "paperplane") }
                }
                Section("Otros formatos") {
                    ForEach([ScanMesh.Format.meshOBJ, .meshPLY, .pointsPLY, .gaussianPLY], id: \.rawValue) { f in
                        Button(f.label) {
                            let url = result.folder.appending(path: "export_\(f.rawValue).\(f.ext)")
                            if (try? (f == .meshOBJ || f == .meshPLY ? output : mesh).export(to: url, format: f)) != nil { exported = [url] }
                        }
                    }
                    Button("Nube LAS (coordenadas locales)") {
                        let url = result.folder.appending(path: "nube_local.las")
                        if (try? mesh.exportLAS(to: url, transform: nil, epsgHorizontal: 0, epsgVertical: 0)) != nil { exported = [url] }
                    }
                    ShareLink("Todos los datos: fotos, volumen… (\(folderSize))", item: result.folder)
                }
            }
            .frame(maxHeight: 340)
        }
        .navigationTitle("Resultado")
        .task(id: version) {
            // Con fotos es como se aprecia el detalle: se hace solo. Tras editar la malla hay que repetirlo.
            look = look == .photos ? .mesh : look
            if texturedVersion != version { light = nil }
            if case .ready = texture.state, texturedVersion == version { look = .photos; return }
            texture.cancel() // la que estuviera a medias era de la malla sin editar
            if ScanFolder(url: result.folder).hasDataset { texturedVersion = version; texture.start(mesh: mesh, folder: result.folder) }
            folderSize = await Task.detached { [folder = result.folder] in ScanStorage.sizeText(folder) }.value
            if ScanSettings.shared.lightModels { let (m, object) = (mesh, ScanFolder(url: result.folder).isObject); light = await Task.detached { m.lightened(textured: false, object: object) }.value }
        }
        .onDisappear { texture.cancel(); refiner.cancel() } // al entrenar o medir, que no compitan por la memoria; se reanuda al volver
        .onChange(of: texture.state) { if case .ready = texture.state { look = .photos } }
    }

    private var output: ScanMesh { light ?? mesh }

    @ViewBuilder private var refineRow: some View {
        if let p = refiner.progress {
            VStack(alignment: .leading) {
                HStack { Text("Afinando la forma con las fotos…").font(.callout); Spacer(); Button("Cancelar") { refiner.cancel() } }
                ProgressView(value: p)
            }
        } else if let old = beforeRefining {
            Button { replace(old); beforeRefining = nil } label: { Label("Volver a la forma del LiDAR", systemImage: "arrow.uturn.backward") }
        } else {
            VStack(alignment: .leading, spacing: 4) {
                Button {
                    texture.cancel() // comparten las poses de las fotos
                    let before = mesh
                    Task {
                        guard let m = await refiner.refine(before, folder: result.folder) else { texture.start(mesh: before, folder: result.folder); return }
                        beforeRefining = before
                        replace(m)
                    }
                } label: { Label("Afinar la forma con las fotos", systemImage: "wand.and.rays") }
                Text("Recomendado para objetos: en las simulaciones quita hasta un tercio del error. Tarda, y se puede deshacer.").font(.caption).foregroundStyle(.secondary)
            }
        }
        if !refiner.note.isEmpty { Text(refiner.note).font(.caption).foregroundStyle(.secondary) }
    }

    /// Como en «Medir y recortar»: el escaneo original no se toca.
    private func replace(_ m: ScanMesh) {
        mesh = m
        version += 1
        let url = result.folder.appending(path: "malla_editada.ply")
        Task.detached { try? m.export(to: url, format: .meshPLY) }
    }

    @ViewBuilder private var textureRow: some View {
        switch texture.state {
        case .running(let v):
            VStack(alignment: .leading) {
                Text("Poniendo las fotos sobre el modelo…").font(.callout)
                ProgressView(value: v)
            }
        case .ready(let url):
            ShareLink(item: url) { Label("Compartir el modelo con fotos (\(ScanStorage.sizeText(url)))", systemImage: "square.and.arrow.up") }
            ShareLink("Para Android, web o Blender (GLB)", item: result.folder.appending(path: "modelo_fotos.glb"))
            Text(texture.note).font(.caption).foregroundStyle(.secondary)
        case .failed(let message):
            Text("No se pudieron poner las fotos: \(message)").font(.caption).foregroundStyle(.red)
            Button("Reintentar") { texture.start(mesh: mesh, folder: result.folder) }
        case .idle:
            Button("Poner las fotos sobre el modelo") { texture.start(mesh: mesh, folder: result.folder) }
        }
    }
}

/// Qué contiene la carpeta de un escaneo.
struct ScanFolder {
    let url: URL
    private func exists(_ p: String) -> Bool { FileManager.default.fileExists(atPath: url.appending(path: p).path) }
    var hasDataset: Bool { exists("dataset/sparse/0/images.txt") }
    var splat: URL? { exists("splat.ply") ? url.appending(path: "splat.ply") : nil }
    var hasVolume: Bool { exists("tsdf.bin") }
    /// Escaneado en modo objeto.
    var isObject: Bool { exists("objeto.txt") }
    var recording: [URL] { ScanRecording.parts(url) }
    /// Quedó a medias (la app se cerró escaneando): hay volumen guardado, pero no malla.
    var interrupted: Bool { hasVolume && !exists("malla.ply") }

    /// Malla guardada: la editada si la hay; si no, la del volumen. Bloqueante.
    func loadMesh() -> ScanMesh? {
        if let m = ScanMesh.load(url.appending(path: "malla_editada.ply")) { return m }
        if let m = ScanMesh.load(url.appending(path: "malla.ply")) { return m }
        guard let scan = RustScanner.load(url.appending(path: "tsdf.bin"), voxelSize: 0), let m = scan.extractMesh() else { return nil }
        // Completar lo que faltó por guardar.
        try? m.export(to: url.appending(path: "malla.ply"), format: .meshPLY)
        try? m.export(to: url.appending(path: "puntos.ply"), format: .pointsPLY)
        if hasDataset { try? m.export(to: url.appending(path: "dataset/init.ply"), format: .gaussianPLY) }
        return m
    }
    var usdz: URL? { exists("modelo.usdz") ? url.appending(path: "modelo.usdz") : nil }
}

struct ScanLibraryView: View {
    @State private var scans = ScanStorage.allScans()
    @State private var opening: URL?
    @State private var opened: ScanResult?
    @State private var failed = false
    @State private var sizes: [URL: String] = [:]
    @State private var deleting: URL?
    var body: some View {
        List(scans, id: \.self) { url in
            let f = ScanFolder(url: url)
            Section(url.lastPathComponent) {
                if f.hasVolume {
                    Button {
                        opening = url
                        Task {
                            let mesh = await Task.detached { f.loadMesh() }.value
                            opening = nil
                            if let mesh { opened = ScanResult(mesh: mesh, folder: url) } else { failed = true }
                        }
                    } label: {
                        HStack {
                            Label(f.interrupted ? "Recuperar escaneo interrumpido" : "Abrir la malla",
                                  systemImage: f.interrupted ? "arrow.counterclockwise" : "cube")
                            if opening == url { Spacer(); ProgressView() }
                        }
                    }
                    .disabled(opening != nil)
                }
                if let splat = f.splat {
                    NavigationLink("Ver Gaussian Splat") { SplatViewerScreen(url: splat) }
                }
                if f.hasDataset {
                    NavigationLink(f.splat == nil ? "Entrenar Gaussian Splat" : "Reentrenar Gaussian Splat") {
                        SplatTrainView(scanFolder: url)
                    }
                }
                ShareLink(item: url) { Label("Compartir todos los datos", systemImage: "square.and.arrow.up") }
                LabeledContent("Ocupa", value: sizes[url] ?? "…")
                Button("Borrar", systemImage: "trash", role: .destructive) { deleting = url }
            }
        }
        .overlay { if scans.isEmpty { ContentUnavailableView("Sin escaneos", systemImage: "cube.transparent") } }
        .navigationTitle("Escaneos")
        .navigationDestination(item: $opened) { MeshResultView(result: $0) }
        .alert("No se pudo abrir el escaneo", isPresented: $failed) {} message: { Text("El archivo está dañado o no tiene superficie.") }
        .task(id: scans) {
            for url in scans where sizes[url] == nil { sizes[url] = await Task.detached { ScanStorage.sizeText(url) }.value }
        }
        .confirmationDialog("¿Borrar este escaneo con sus fotos? No se puede deshacer.", isPresented: Binding(get: { deleting != nil }, set: { if !$0 { deleting = nil } }),
                            titleVisibility: .visible, presenting: deleting) { url in
            Button("Borrar \(url.lastPathComponent)", role: .destructive) {
                try? FileManager.default.removeItem(at: url)
                scans = ScanStorage.allScans()
            }
        }
        .refreshable { scans = ScanStorage.allScans() }
    }
}
