import EscanerCore
import SceneKit
import simd
import UIKit

/// Lo que necesita la pantalla de una foto 3D, sea del motor que sea.
protocol PhotoStage: AnyObject {
    var scene: SCNScene { get }
    var camera: SCNNode { get }
    /// `x`, `y`: de −1 a 1, de un extremo a otro de lo que se puede ver. `zoom`: 1 = donde se hizo la foto.
    func look(_ x: Float, _ y: Float, _ zoom: Float)
}

/// Foto 3D por capas (core/src/foto_capas.rs): la foto tal cual, recortada en figura y fondo, cada uno sobre su relieve.
final class LayeredPhotoStage: PhotoStage {
    let scene = SCNScene()
    let camera = SCNNode()
    private let subject: SIMD3<Float>
    private let base: (lon: Float, lat: Float, distance: Float)
    private let turn: Float
    /// De atrás a delante, y cuánto se encoge cada una hacia la cámara: se ve igual, pero queda entera por delante de la anterior y no se cortan entre sí.
    private var layers: [(node: SCNNode, scale: Float)] = []

    /// Todo en un solo archivo.
    static func file(_ scan: URL) -> URL { scan.appending(path: "foto.foto3d") }
    static func exists(_ scan: URL) -> Bool { FileManager.default.fileExists(atPath: file(scan).path) }

    /// nil si falta algo. Lee el disco: fuera del hilo principal.
    init?(_ scan: URL) {
        guard let file = Self.file(scan).path.withCString({ esc_capas_abre($0) }) else { return nil }
        defer { esc_capas_free(file) }
        var info = EscCapasInfo()
        esc_capas_info(file, &info)
        let eye = SIMD3(info.ojo.0, info.ojo.1, info.ojo.2)
        subject = SIMD3(info.sujeto.0, info.sujeto.1, info.sujeto.2)
        // Más allá de unos 8° se estira lo que pasa por delante de otra cosa, como un brazo.
        turn = min(info.giro, 0.14)
        let d = eye - subject, r = simd_length(d)
        guard info.capas > 0, r > 0.05 else { return nil }
        base = (atan2(d.x, -d.z), asin(max(-1, min(1, d.y / r))), r)
        var before: (near: Float, scale: Float)?
        for i in 0..<info.capas {
            var layer = EscCapa()
            guard esc_capas_capa(file, i, &layer) == 1, let node = Self.node(layer) else { return nil }
            var (near, far) = (Float.infinity, Float(0))
            for v in 0..<Int(layer.vertices) {
                let l = simd_distance(SIMD3(layer.posiciones[3 * v], layer.posiciones[3 * v + 1], layer.posiciones[3 * v + 2]), eye)
                (near, far) = (min(near, l), max(far, l))
            }
            // Al girar, la cámara se acerca o se aleja algo: de ahí el margen.
            let scale = before.map { min($0.scale, $0.scale * max($0.near, 0.05) / far * 0.5) } ?? 1
            before = (near, scale)
            node.renderingOrder = Int(i)
            layers.append((node, scale))
            scene.rootNode.addChildNode(node)
        }
        scene.background.contents = UIColor.black
        // El sensor da la foto tumbada: la vertical de la pantalla es el lado de la foto que apunta hacia arriba en el mundo.
        let upright = abs(info.arriba.1) > abs(info.derecha.1)
        let lens = SCNCamera()
        lens.projectionDirection = .vertical
        // Algo más cerrado que la foto, para que al girar no asome el borde.
        lens.fieldOfView = CGFloat((upright ? info.campo.1 : info.campo.0) * 0.92 * 180 / .pi)
        (lens.zNear, lens.zFar) = (Double(0.02 * (layers.last?.scale ?? 1)), 300)
        camera.camera = lens
        scene.rootNode.addChildNode(camera)
        look(0, 0, 1)
    }

    private static func node(_ l: EscCapa) -> SCNNode? {
        guard let p = l.posiciones, let t = l.uv, let x = l.indices, l.vertices > 2, l.triangulos > 0,
              let picture = image(l) else { return nil }
        let n = Int(l.vertices)
        let points = SCNGeometrySource(data: Data(bytes: p, count: n * 12), semantic: .vertex, vectorCount: n, usesFloatComponents: true, componentsPerVector: 3, bytesPerComponent: 4, dataOffset: 0, dataStride: 12)
        let uvs = SCNGeometrySource(data: Data(bytes: t, count: n * 8), semantic: .texcoord, vectorCount: n, usesFloatComponents: true, componentsPerVector: 2, bytesPerComponent: 4, dataOffset: 0, dataStride: 8)
        let faces = SCNGeometryElement(data: Data(bytes: x, count: Int(l.triangulos) * 12), primitiveType: .triangles, primitiveCount: Int(l.triangulos), bytesPerIndex: 4)
        let geometry = SCNGeometry(sources: [points, uvs], elements: [faces])
        let m = SCNMaterial()
        m.lightingModel = .constant
        m.diffuse.contents = picture
        m.diffuse.mipFilter = .linear
        m.diffuse.maxAnisotropy = 8
        m.isDoubleSided = true
        if l.alfa != nil {
            m.blendMode = .alpha
            // Lo transparente del todo no debe tapar lo que tiene detrás en su misma capa.
            m.shaderModifiers = [.fragment: "if (_output.color.a < 0.02) { discard_fragment(); }"]
        }
        geometry.materials = [m]
        return SCNNode(geometry: geometry)
    }

    /// El color, con su transparencia ya aplicada si la tiene.
    private static func image(_ l: EscCapa) -> CGImage? {
        guard let b = l.imagen, let color = UIImage(data: Data(bytes: b, count: l.imagen_bytes))?.cgImage else { return nil }
        guard let a = l.alfa else { return color }
        guard let mask = UIImage(data: Data(bytes: a, count: l.alfa_bytes))?.cgImage, let space = CGColorSpace(name: CGColorSpace.sRGB),
              let c = CGContext(data: nil, width: color.width, height: color.height, bitsPerComponent: 8, bytesPerRow: 0, space: space, bitmapInfo: CGImageAlphaInfo.premultipliedLast.rawValue) else { return nil }
        let all = CGRect(x: 0, y: 0, width: color.width, height: color.height)
        c.clip(to: all, mask: mask)
        c.draw(color, in: all)
        return c.makeImage()
    }

    func look(_ x: Float, _ y: Float, _ zoom: Float) {
        let (cx, cy) = (max(-1, min(1, x)), max(-1, min(1, y)))
        let eye = subject + Relief.direction(base.lon + cx * turn, base.lat + cy * turn * 0.7) * base.distance * zoom
        // La cámara, en el origen, y las capas alrededor: muy encogidas, lejos del origen perderían precisión y temblarían.
        camera.simdPosition = .zero
        camera.simdLook(at: subject - eye, up: SIMD3(0, 1, 0), localFront: SIMD3(0, 0, -1))
        for l in layers {
            l.node.simdScale = SIMD3(repeating: l.scale)
            l.node.simdPosition = -eye * l.scale
        }
    }
}

/// La escena de la foto 3D de un escaneo: la nueva, por capas, o la de la 0.13.
enum PhotoStages {
    /// Lee el disco: fuera del hilo principal.
    static func open(_ scan: URL) -> PhotoStage? {
        if LayeredPhotoStage.exists(scan) { return LayeredPhotoStage(scan) }
        return Photo3D.load(scan).flatMap { Photo3DScene($0, scan) }
    }
}
