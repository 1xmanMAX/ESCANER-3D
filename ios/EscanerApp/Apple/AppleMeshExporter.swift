import ARKit
import Foundation

/// Exporta la malla de reconstrucción de escena de ARKit (`ARMeshAnchor`, iOS 13.4+) con su
/// clasificación por cara (suelo, pared, techo, mesa, asiento, ventana, puerta).
/// Sirve como comparación con nuestra malla TSDF y para separar el suelo/terreno del resto.
enum AppleMeshExporter {
    static let classNames = ["ninguna", "pared", "suelo", "techo", "mesa", "asiento", "ventana", "puerta"]

    struct Summary { var vertices = 0, faces = 0; var facesPerClass = [Int](repeating: 0, count: 8) }

    /// OBJ con un grupo por clase (`g suelo`, `g pared`, …) para filtrar fácilmente en Blender/MeshLab.
    @discardableResult
    static func export(anchors: [ARMeshAnchor], to url: URL) throws -> Summary {
        var s = Summary()
        var verts = "# Malla ARKit (ARMeshAnchor) — ESCANER-3D\n"
        var groups = [[String]](repeating: [], count: 8)
        var base = 1
        for a in anchors {
            let g = a.geometry
            let t = a.transform
            for i in 0..<g.vertices.count {
                // Formato .float3 empaquetado (12 bytes): no leer como SIMD3 (16 bytes).
                let raw = g.vertices.buffer.contents().advanced(by: g.vertices.offset + g.vertices.stride * i)
                let p = SIMD3(raw.load(as: Float.self), raw.load(fromByteOffset: 4, as: Float.self),
                              raw.load(fromByteOffset: 8, as: Float.self))
                let w = t * SIMD4(p, 1)
                verts += "v \(w.x) \(w.y) \(w.z)\n"
            }
            let faces = g.faces
            let ib = faces.buffer.contents()
            for f in 0..<faces.count {
                var idx = [Int](repeating: 0, count: 3)
                for k in 0..<3 {
                    let o = (f * 3 + k) * faces.bytesPerIndex
                    idx[k] = faces.bytesPerIndex == 4
                        ? Int(ib.load(fromByteOffset: o, as: UInt32.self))
                        : Int(ib.load(fromByteOffset: o, as: UInt16.self))
                }
                let cls = classification(g, face: f)
                groups[cls].append("f \(idx[0] + base) \(idx[1] + base) \(idx[2] + base)")
                s.facesPerClass[cls] += 1
            }
            base += g.vertices.count
            s.vertices += g.vertices.count
            s.faces += faces.count
        }
        var out = verts
        for (c, lines) in groups.enumerated() where !lines.isEmpty {
            out += "g \(classNames[c])\n" + lines.joined(separator: "\n") + "\n"
        }
        try out.write(to: url, atomically: true, encoding: .utf8)
        return s
    }

    private static func classification(_ g: ARMeshGeometry, face: Int) -> Int {
        guard let c = g.classification else { return 0 }
        let v = c.buffer.contents().advanced(by: c.offset + c.stride * face).load(as: UInt8.self)
        return Int(v) < classNames.count ? Int(v) : 0
    }
}
