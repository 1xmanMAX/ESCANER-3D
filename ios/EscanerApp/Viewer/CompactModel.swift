import CoreTransferable
import EscanerCore
import SceneKit
import SwiftUI
import UniformTypeIdentifiers

/// Modelo con fotos en nuestro formato, `.esc3d` (core/src/compacto.rs): ocupa unas seis veces menos que el USDZ. Para compartirlo se convierte en el momento.
enum CompactModel {
    static let fileExtension = "esc3d"

    /// Bloqueante. nil si el archivo no vale.
    static func scene(_ url: URL) -> SCNScene? {
        guard let model = url.path.withCString({ esc_modelo_abre($0) }) else { return nil }
        defer { esc_modelo_free(model) }
        var d = EscModeloDatos()
        esc_modelo_datos(model, &d)
        guard d.vertices > 2, d.triangulos > 0, let p = d.posiciones, let t = d.uv, let x = d.indices, let j = d.jpg, let picture = UIImage(data: Data(bytes: j, count: d.jpg_bytes)) else { return nil }
        let n = Int(d.vertices)
        let points = SCNGeometrySource(data: Data(bytes: p, count: n * 12), semantic: .vertex, vectorCount: n, usesFloatComponents: true, componentsPerVector: 3, bytesPerComponent: 4, dataOffset: 0, dataStride: 12)
        let uvs = SCNGeometrySource(data: Data(bytes: t, count: n * 8), semantic: .texcoord, vectorCount: n, usesFloatComponents: true, componentsPerVector: 2, bytesPerComponent: 4, dataOffset: 0, dataStride: 8)
        let faces = SCNGeometryElement(data: Data(bytes: x, count: Int(d.triangulos) * 12), primitiveType: .triangles, primitiveCount: Int(d.triangulos), bytesPerIndex: 4)
        let geometry = SCNGeometry(sources: [points, uvs], elements: [faces])
        let material = SCNMaterial()
        material.lightingModel = .constant
        material.diffuse.contents = picture
        geometry.materials = [material]
        let scene = SCNScene()
        scene.rootNode.addChildNode(SCNNode(geometry: geometry))
        return scene
    }

    /// Abre un modelo, sea de los nuestros o USDZ. Bloqueante.
    static func open(_ url: URL) -> SCNScene? {
        url.pathExtension == fileExtension ? scene(url) : try? SCNScene(url: url)
    }

    fileprivate static func converted(_ url: URL, to ext: String) throws -> URL {
        let out = FileManager.default.temporaryDirectory.appending(path: "Escaneo 3D.\(ext)")
        guard url.path.withCString({ a in out.path.withCString { esc_modelo_convierte(a, $0) } }) == 0 else { throw CocoaError(.fileWriteUnknown) }
        return out
    }
}

/// USDZ, para iPhone, iPad y Mac.
struct SharedUSDZ: Transferable {
    let url: URL
    static var transferRepresentation: some TransferRepresentation {
        FileRepresentation(exportedContentType: .usdz) { SentTransferredFile(try CompactModel.converted($0.url, to: "usdz")) }
    }
}

/// GLB, para Android, la web o Blender.
struct SharedGLB: Transferable {
    let url: URL
    static var transferRepresentation: some TransferRepresentation {
        FileRepresentation(exportedContentType: UTType(filenameExtension: "glb") ?? .data) { SentTransferredFile(try CompactModel.converted($0.url, to: "glb")) }
    }
}

/// Compartir un modelo, sea cual sea su formato.
struct ShareModel: View {
    let url: URL
    var title = "Escaneo 3D"
    /// Botón de los lados del visor.
    var side = false
    var body: some View {
        if url.pathExtension == CompactModel.fileExtension {
            Menu {
                ShareLink(item: SharedWeb(source: .file(url), title: title), preview: SharePreview(title)) { Label("Página web: se abre en cualquier sitio", systemImage: "globe") }
                ShareLink(item: SharedUSDZ(url: url), preview: SharePreview(title)) { Label("Modelo para iPhone y Mac (USDZ)", systemImage: "arkit") }
                ShareLink(item: SharedGLB(url: url), preview: SharePreview(title)) { Label("Modelo para Android o Blender (GLB)", systemImage: "cube") }
            } label: { label("Compartir el modelo") }
        } else {
            ShareLink(item: url) { label("Compartir el modelo (\(ScanStorage.sizeText(url)))") }
        }
    }
    @ViewBuilder private func label(_ text: String) -> some View {
        if side { SideLabel("Compartir", "square.and.arrow.up") } else { Label(text, systemImage: "square.and.arrow.up") }
    }
}
