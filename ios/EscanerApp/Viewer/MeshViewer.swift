import SceneKit
import SwiftUI

/// Visor 3D de la malla de Rust con SceneKit (Metal por debajo).
struct MeshViewer: UIViewRepresentable {
    let mesh: ScanMesh

    func makeUIView(context: Context) -> SCNView {
        let view = SCNView()
        view.scene = SCNScene()
        view.allowsCameraControl = true
        view.autoenablesDefaultLighting = true
        view.backgroundColor = .systemBackground
        view.antialiasingMode = .multisampling4X
        let node = SCNNode(geometry: Self.geometry(mesh))
        view.scene?.rootNode.addChildNode(node)
        return view
    }

    func updateUIView(_ uiView: SCNView, context: Context) {}

    static func geometry(_ m: ScanMesh) -> SCNGeometry {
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
        let el = SCNGeometryElement(data: Data(buffer: m.indices), primitiveType: .triangles,
            primitiveCount: m.triangleCount, bytesPerIndex: 4)
        let g = SCNGeometry(sources: [pos, nrm, col], elements: [el])
        let mat = SCNMaterial()
        mat.lightingModel = .physicallyBased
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

    init(result: ScanResult, project: ProjectController? = nil) {
        self.result = result
        self.project = project
        _mesh = State(initialValue: result.mesh)
    }

    var body: some View {
        VStack(spacing: 0) {
            MeshViewer(mesh: mesh).id(version)
            List {
                Text("\(mesh.vertexCount) vértices · \(mesh.triangleCount) triángulos" + (version > 0 ? " · editada" : ""))
                NavigationLink { MeshToolsView(mesh: $mesh, version: $version, folder: result.folder) } label: {
                    Label("Medir y recortar", systemImage: "ruler")
                }
                NavigationLink {
                    GeoreferenceView(mesh: mesh, folder: result.folder, project: project)
                } label: { Label("Georreferenciar con puntos de control", systemImage: "mappin.and.ellipse") }
                if ScanFolder(url: result.folder).hasDataset {
                    NavigationLink { SplatTrainView(scanFolder: result.folder) } label: {
                        Label("Entrenar Gaussian Splat (fotos + LiDAR)", systemImage: "sparkles")
                    }
                }
                Section("Exportar") {
                    ForEach([ScanMesh.Format.meshOBJ, .meshPLY, .pointsPLY, .gaussianPLY], id: \.rawValue) { f in
                        Button(f.label) {
                            let url = result.folder.appending(path: "export_\(f.rawValue).\(f.ext)")
                            if (try? mesh.export(to: url, format: f)) != nil { exported = [url] }
                        }
                    }
                    Button("USDZ (AR Quick Look)") {
                        let url = result.folder.appending(path: "malla.usdz")
                        let scene = SCNScene()
                        scene.rootNode.addChildNode(SCNNode(geometry: MeshViewer.geometry(mesh)))
                        if scene.write(to: url, options: nil, delegate: nil, progressHandler: nil) { exported = [url] }
                    }
                    Button("Nube LAS (coordenadas locales)") {
                        let url = result.folder.appending(path: "nube_local.las")
                        if (try? mesh.exportLAS(to: url, transform: nil, epsgHorizontal: 0, epsgVertical: 0)) != nil { exported = [url] }
                    }
                    if let url = exported.first { ShareLink("Compartir \(url.lastPathComponent)", item: url) }
                    ShareLink("Compartir carpeta del escaneo", item: result.folder)
                }
            }
            .frame(maxHeight: 340)
        }
        .navigationTitle("Resultado")
    }
}

/// Qué contiene la carpeta de un escaneo.
struct ScanFolder {
    let url: URL
    private func exists(_ p: String) -> Bool { FileManager.default.fileExists(atPath: url.appending(path: p).path) }
    var hasDataset: Bool { exists("dataset/sparse/0/images.txt") }
    var splat: URL? { exists("splat.ply") ? url.appending(path: "splat.ply") : nil }
    var hasVolume: Bool { exists("tsdf.bin") }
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
                ShareLink(item: url) { Label("Compartir carpeta", systemImage: "square.and.arrow.up") }
            }
        }
        .overlay { if scans.isEmpty { ContentUnavailableView("Sin escaneos", systemImage: "cube.transparent") } }
        .navigationTitle("Escaneos")
        .navigationDestination(item: $opened) { MeshResultView(result: $0) }
        .alert("No se pudo abrir el escaneo", isPresented: $failed) {} message: { Text("El archivo está dañado o no tiene superficie.") }
        .refreshable { scans = ScanStorage.allScans() }
    }
}
