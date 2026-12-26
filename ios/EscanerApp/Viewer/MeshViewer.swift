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
    @State private var elements = ElementCorrector()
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
            } else if look == .photos, let url = appleModel {
                TexturedViewer(url: url)
            } else {
                MeshViewer(mesh: look == .mesh ? output : mesh, points: look == .points).id("\(version)-\(look)-\(light == nil)")
            }
            Picker("Vista", selection: $look) {
                if case .ready = texture.state { Text("Con fotos").tag(Look.photos) } else if appleModel != nil { Text("Con fotos").tag(Look.photos) }
                Text("Malla").tag(Look.mesh)
                Text("Nube de puntos").tag(Look.points)
            }
            .pickerStyle(.segmented)
            .padding(8)
            List {
                let folder = ScanFolder(url: result.folder)
                if folder.hasDataset { Section("Compartir") { textureRow } }
                if let url = appleModel { Section("Compartir") { ShareLink(item: url) { Label("Compartir el modelo con fotos (\(ScanStorage.sizeText(url)))", systemImage: "square.and.arrow.up") } } }
                if folder.hasDataset { Section { refineRow } header: { Text("Mejorar la forma") } }
                Section("Revisar") {
                    NavigationLink { Lazy { ScanReportView(folder: result.folder) } } label: {
                        let n = ScanReport.load(result.folder)?.problems.count ?? 0
                        Label { HStack { Text("Qué ha salido bien y mal"); if n > 0 { Badge("\(n) \(n == 1 ? "aviso" : "avisos")") } } } icon: { Image(systemName: "checklist") }
                    }
                }
                Section("Herramientas") {
                    NavigationLink { Lazy { MeshToolsView(mesh: $mesh, version: $version, folder: result.folder) } } label: {
                        Label("Medir y recortar", systemImage: "ruler")
                    }
                    if folder.hasDataset {
                        NavigationLink { Lazy { SplatTrainView(scanFolder: result.folder) } } label: {
                            Label("Crear escena con calidad de foto", systemImage: "sparkles")
                        }
                    }
                    NavigationLink {
                        Lazy { GeoreferenceView(mesh: mesh, folder: result.folder, project: project) }
                    } label: { Label("Situar con puntos de control", systemImage: "mappin.and.ellipse") }
                }
                Section("Otros formatos") {
                    Text("\(output.triangleCount) triángulos" + (light == nil ? "" : " (de \(mesh.triangleCount))") + (version > 0 ? " · editada" : "")).foregroundStyle(.secondary)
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
                    } label: { HStack { Text("Modelo sin fotos (USDZ)"); if sharing { Spacer(); ProgressView() } } }
                    .disabled(sharing)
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
                    if let url = exported.first { ShareLink("Compartir \(url.lastPathComponent) (\(ScanStorage.sizeText(url)))", item: url) }
                    ShareLink("Todos los datos: fotos, volumen… (\(folderSize))", item: result.folder)
                }
            }
            .frame(maxHeight: 340)
        }
        .navigationTitle(ScanFolder(url: result.folder).name ?? "Resultado")
        .navigationBarTitleDisplayMode(.inline)
        .task(id: version) {
            // Con fotos es como se aprecia el detalle: se hace solo. Tras editar la malla hay que repetirlo.
            look = look == .photos ? .mesh : look
            if texturedVersion != version { light = nil }
            if appleModel != nil { look = .photos }
            if case .ready = texture.state, texturedVersion == version { look = .photos; return }
            texture.cancel() // la que estuviera a medias era de la malla sin editar
            if ScanFolder(url: result.folder).hasDataset { texturedVersion = version; texture.start(mesh: mesh, folder: result.folder) }
            folderSize = await Task.detached { [folder = result.folder] in ScanStorage.sizeText(folder) }.value
            if ScanSettings.shared.lightModels { let (m, f) = (mesh, ScanFolder(url: result.folder)); light = await Task.detached { m.lightened(textured: false, object: f.isObject, elementsFixed: f.elementsFixed) }.value }
        }
        .onDisappear { texture.cancel(); refiner.cancel(); elements.cancel() } // al entrenar o medir, que no compitan por la memoria; se reanuda al volver
        .onChange(of: texture.state) {
            switch texture.state {
            case .ready:
                look = .photos
                drawThumbnail()
                ScanReport.note(result.folder, "Fotos sobre el modelo: \(texture.note)")
            case .failed(let m): ScanReport.note(result.folder, "Fotos sobre el modelo: ha fallado (\(m))")
            default: break
            }
        }
    }

    private var output: ScanMesh { light ?? mesh }

    /// Fotogrametría sin poses propias: el color es el que trae el modelo de Apple, mientras no se edite la malla.
    private var appleModel: URL? {
        let f = ScanFolder(url: result.folder)
        return version == 0 && !f.hasDataset ? f.usdz : nil
    }

    /// Para la biblioteca.
    private func drawThumbnail() {
        let (m, folder) = (mesh, result.folder)
        Task.detached(priority: .utility) { autoreleasepool { _ = Thumbnail.make(folder, mesh: m) } }
    }

    @ViewBuilder private var refineRow: some View {
        if let p = elements.progress {
            VStack(alignment: .leading) {
                HStack { Text("Reconociendo los objetos…").font(.callout); Spacer(); Button("Cancelar") { elements.cancel() } }
                ProgressView(value: p)
            }
        } else if let p = refiner.progress {
            VStack(alignment: .leading) {
                HStack { Text(refiner.stage).font(.callout); Spacer(); Button("Cancelar") { refiner.cancel() } }
                ProgressView(value: p)
            }
        } else {
            if let old = beforeRefining {
                Button { ScanFolder(url: result.folder).markElements(false); replace(old); beforeRefining = nil } label: { Label("Volver a la forma del LiDAR", systemImage: "arrow.uturn.backward") }
            }
            let ai = ScanSettings.shared.improveWithAI && ScanFolder(url: result.folder).isObject && DepthEnhancer.kind(voxelSize: 0.005) != nil
            let objects = ScanSettings.shared.fixElements && ElementCorrector.modelURL != nil
            if ScanSettings.shared.denseEngine {
                VStack(alignment: .leading, spacing: 4) {
                    Button { improve(objects ? [.dense, .elements] : [.dense]) } label: { HStack { Label("Máxima calidad", systemImage: "camera.metering.matrix"); Badge("Recomendado") } }
                    Text("Rehace la forma comparando todas las fotos entre sí a alta resolución, y endereza pantallas y libros. Tarda unos minutos y se puede deshacer.").font(.caption).foregroundStyle(.secondary)
                }
            }
            if ScanSettings.shared.multiview, MultiviewNetwork.best() != nil {
                VStack(alignment: .leading, spacing: 4) {
                    Button { improve([.multiview]) } label: { HStack { Label("Rehacer con la IA multivista", systemImage: "sparkles.rectangle.stack"); Badge("Experimental") } }
                    Text("La IA mira las fotos en grupos y rehace la forma. Lo que mejor resultado da en las simulaciones. Tarda minutos y se puede deshacer.").font(.caption).foregroundStyle(.secondary)
                }
            }
            if ai, objects {
                VStack(alignment: .leading, spacing: 4) {
                    Button { improve([.ai, .elements]) } label: { HStack { Label("Mejorar con IA", systemImage: "wand.and.stars"); Badge("Experimental") } }
                    Text("Vuelve a medir con IA y fotos, y después corrige cada objeto que reconoce. Tarda minutos y se puede deshacer.").font(.caption).foregroundStyle(.secondary)
                }
            }
            DisclosureGroup("Solo un paso") {
                Button { improve([.photos]) } label: { Label("Afinar con las fotos", systemImage: "wand.and.rays") }
                if ai { Button { improve([.ai]) } label: { Label("Volver a medir con IA y fotos", systemImage: "brain") } }
                if objects { Button { improve([.elements]) } label: { Label("Reconocer objetos y corregirlos", systemImage: "rectangle.3.group") } }
            }
        }
        if !elements.note.isEmpty {
            VStack(alignment: .leading, spacing: 3) {
                Text(elements.note)
                ForEach(elements.found) { Text("\($0.name): \($0.text)") }
            }
            .font(.caption).foregroundStyle(.secondary)
        }
        if !refiner.note.isEmpty { Text(refiner.note).font(.caption).foregroundStyle(.secondary) }
    }

    private enum Step { case multiview, photos, ai, dense, elements }

    /// Los pasos en orden, cada uno sobre lo que deja el anterior. Si uno no puede, se sigue con lo que haya; si se cancela, se para.
    private func improve(_ steps: [Step]) {
        texture.cancel() // comparten las poses de las fotos
        let before = mesh
        Task {
            var current = before, fixed = ScanFolder(url: result.folder).elementsFixed
            for s in steps {
                let better: ScanMesh?, note: String
                if s == .elements {
                    better = await elements.correct(current, folder: result.folder)
                    note = elements.note
                    let list = elements.found.map { "\($0.name): \($0.text)" }.joined(separator: "; ")
                    ScanReport.note(result.folder, "Reconocer objetos: \(note.isEmpty ? "cancelado" : note) \(list)")
                } else {
                    better = await refiner.refine(current, folder: result.folder, engine: s == .multiview ? .multiview : s == .ai ? .network : s == .dense ? .dense : .photos)
                    note = refiner.note
                    ScanReport.note(result.folder, "\(s == .multiview ? "IA multivista" : s == .ai ? "Medir con IA y fotos" : s == .dense ? "Máxima calidad (fotogrametría)" : "Afinar"): \(note.isEmpty ? "cancelado" : note)")
                }
                if let better { (current, fixed) = (better, s == .elements) }
                if note.isEmpty { break }
            }
            guard current !== before else { texture.start(mesh: before, folder: result.folder); return }
            beforeRefining = beforeRefining ?? before
            ScanFolder(url: result.folder).markElements(fixed)
            replace(current)
        }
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
    /// Se puede abrir como malla: escaneo con LiDAR o modelo hecho solo con fotos.
    var hasMesh: Bool { hasVolume || exists("malla.ply") }
    /// Escaneado en modo objeto.
    var isObject: Bool { exists("objeto.txt") }
    /// La malla ya se ha corregido objeto a objeto.
    var elementsFixed: Bool { exists("elementos.txt") }
    func markElements(_ fixed: Bool) {
        let mark = url.appending(path: "elementos.txt")
        if fixed { try? Data("Corregido por objetos\n".utf8).write(to: mark) } else { try? FileManager.default.removeItem(at: mark) }
    }
    var recording: [URL] { ScanRecording.parts(url) }
    /// Lo que se envía para mejorar la app: el informe y las grabaciones del sensor.
    var shareData: [URL] { (exists("informe.json") ? [ScanReport.url(url)] : []) + recording }
    var thumbnail: URL { url.appending(path: "miniatura.jpg") }
    var photoModel: URL? { exists("modelo_fotos.usdz") ? url.appending(path: "modelo_fotos.usdz") : nil }
    /// El mejor modelo que se puede abrir o compartir tal cual.
    var model: URL? { photoModel ?? usdz }
    /// Nombre que le ha puesto el usuario.
    var name: String? { (try? String(contentsOf: url.appending(path: "nombre.txt"), encoding: .utf8)).flatMap { $0.isEmpty ? nil : $0 } }
    func rename(_ name: String) {
        try? name.trimmingCharacters(in: .whitespacesAndNewlines).write(to: url.appending(path: "nombre.txt"), atomically: true, encoding: .utf8)
    }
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
