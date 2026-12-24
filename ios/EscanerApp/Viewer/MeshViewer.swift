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
        let col = SCNGeometrySource(data: Data(buffer: m.colors), semantic: .color, vectorCount: n,
            usesFloatComponents: false, componentsPerVector: 3, bytesPerComponent: 1, dataOffset: 0, dataStride: 3)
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
    @State private var exported: [URL] = []

    var body: some View {
        VStack(spacing: 0) {
            MeshViewer(mesh: result.mesh)
            List {
                Text("\(result.mesh.vertexCount) vértices · \(result.mesh.triangleCount) triángulos")
                ForEach([ScanMesh.Format.meshOBJ, .meshPLY, .pointsPLY, .gaussianPLY], id: \.rawValue) { f in
                    Button("Exportar \(f.label)") {
                        let url = result.folder.appending(path: "export_\(f.rawValue).\(f.ext)")
                        if (try? result.mesh.export(to: url, format: f)) != nil { exported = [url] }
                    }
                }
                Button("Exportar USDZ (AR Quick Look)") {
                    let url = result.folder.appending(path: "malla.usdz")
                    let scene = SCNScene()
                    scene.rootNode.addChildNode(SCNNode(geometry: MeshViewer.geometry(result.mesh)))
                    if scene.write(to: url, options: nil, delegate: nil, progressHandler: nil) { exported = [url] }
                }
                Button("Exportar nube LAS (coordenadas locales)") {
                    let url = result.folder.appending(path: "nube_local.las")
                    if (try? result.mesh.exportLAS(to: url, transform: nil, epsgHorizontal: 0, epsgVertical: 0)) != nil { exported = [url] }
                }
                NavigationLink("Georreferenciar con puntos de control") {
                    GeoreferenceView(mesh: result.mesh, folder: result.folder, project: project)
                }
                if let url = exported.first { ShareLink("Compartir \(url.lastPathComponent)", item: url) }
                ShareLink("Compartir carpeta del escaneo", item: result.folder)
                if ScanFolder(url: result.folder).hasDataset {
                    NavigationLink("Entrenar Gaussian Splat (fotos + LiDAR)") { SplatTrainView(scanFolder: result.folder) }
                }
            }
            .frame(maxHeight: 320)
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
    var usdz: URL? { exists("modelo.usdz") ? url.appending(path: "modelo.usdz") : nil }
}

struct ScanLibraryView: View {
    @State private var scans = ScanStorage.allScans()
    var body: some View {
        List(scans, id: \.self) { url in
            let f = ScanFolder(url: url)
            Section(url.lastPathComponent) {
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
        .refreshable { scans = ScanStorage.allScans() }
    }
}
