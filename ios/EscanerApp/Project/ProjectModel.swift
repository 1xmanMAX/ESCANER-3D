import Foundation
import simd

/// Proyecto → jornadas → secciones (ver docs/analisis/05 §6).
///
/// - Marco del proyecto = mundo ARKit de la primera jornada.
/// - Cada jornada que se relocaliza con el ARWorldMap de la anterior comparte ese marco; si no se
///   relocaliza, tiene marco propio y se intenta situar con el registro global (`registered`).
/// - Cada sección guarda su TSDF, malla y fotos en su carpeta, en coordenadas de su jornada, y una
///   transformación sección → proyecto que calcula el grafo de poses global.
struct ProjectSection: Codable, Identifiable, Hashable {
    enum Status: String, Codable {
        case reference      // primera sección: define el marco
        case icp            // unida a otras secciones por ICP y ajustada en el grafo
        case arkit          // sin enlaces ICP: posición de ARKit
        case unaligned      // marco desconocido (jornada sin situar)
    }
    var id = UUID()
    var name: String
    var folderName: String
    var created = Date()
    /// Sección → proyecto, column-major.
    var transform: [Float] = ProjectSection.identity
    var status: Status = .arkit
    var note = ""
    /// Caja envolvente en el marco de la propia sección (permite buscar solapes sin cargar mallas).
    var localMin: [Float] = [0, 0, 0]
    var localMax: [Float] = [0, 0, 0]

    static let identity: [Float] = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]

    var matrix: simd_float4x4 {
        get { simd_float4x4(columnMajor: transform) }
        set { transform = newValue.columnMajor }
    }

    var center: SIMD3<Float> {
        SIMD3(localMin[0] + localMax[0], localMin[1] + localMax[1], localMin[2] + localMax[2]) / 2
    }

    /// Caja envolvente en el marco del proyecto con la pose actual.
    var bounds: (SIMD3<Float>, SIMD3<Float>) {
        var lo = SIMD3<Float>(repeating: .infinity), hi = SIMD3<Float>(repeating: -.infinity)
        let m = matrix
        for k in 0..<8 {
            let c = SIMD4<Float>(k & 1 == 0 ? localMin[0] : localMax[0], k & 2 == 0 ? localMin[1] : localMax[1],
                                 k & 4 == 0 ? localMin[2] : localMax[2], 1)
            let q = m * c
            lo = simd_min(lo, SIMD3(q.x, q.y, q.z))
            hi = simd_max(hi, SIMD3(q.x, q.y, q.z))
        }
        return (lo, hi)
    }

    func overlaps(_ o: ProjectSection, margin: Float = 0.2) -> Bool {
        let (a, b) = (bounds, o.bounds)
        return (0..<3).allSatisfy { a.0[$0] - margin <= b.1[$0] && b.0[$0] - margin <= a.1[$0] }
    }
}

/// Medida ICP entre dos secciones: transform = T_i⁻¹ · T_j. Se guarda para reoptimizar el grafo
/// completo cada vez que entra una sección, sin repetir los ICP anteriores.
struct SectionLoop: Codable, Hashable {
    var i: UUID
    var j: UUID
    var transform: [Float]
    var information: [Double]
    var fitness: Float
    var rmse: Float
    /// false = el grafo la descartó por contradecir a las demás.
    var active = true
}

struct Jornada: Codable, Identifiable, Hashable {
    var id = UUID()
    var number: Int
    var date = Date()
    var folderName: String
    var sections: [ProjectSection] = []
    /// Comparte el marco del proyecto (primera jornada o relocalizada).
    var inProjectFrame = true
    /// Situada después por registro global (sin relocalización de ARKit).
    var registered = false
    /// Sus secciones están en el marco del proyecto.
    var placed: Bool { inProjectFrame || registered }
    var hasWorldMap = false
    var finished = false
    /// Contador para nombres de carpeta únicos.
    var sectionCounter = 0
}

struct Project: Codable, Identifiable, Hashable {
    var id = UUID()
    var name: String
    var created = Date()
    var voxelSize: Float
    var recordKeyframes: Bool
    var jornadas: [Jornada] = []
    var loops: [SectionLoop] = []

    var sectionCount: Int { jornadas.reduce(0) { $0 + $1.sections.count } }
}

enum ProjectStore {
    static var root: URL {
        let url = URL.documentsDirectory.appending(path: "Proyectos", directoryHint: .isDirectory)
        try? FileManager.default.createDirectory(at: url, withIntermediateDirectories: true)
        return url
    }

    static func folder(_ p: Project) -> URL {
        let safe = p.name.components(separatedBy: CharacterSet.alphanumerics.inverted).filter { !$0.isEmpty }.joined(separator: "-")
        return root.appending(path: "\(safe.isEmpty ? "proyecto" : safe)-\(p.id.uuidString.prefix(8))", directoryHint: .isDirectory)
    }
    static func folder(_ p: Project, _ j: Jornada) -> URL { folder(p).appending(path: j.folderName, directoryHint: .isDirectory) }
    static func folder(_ p: Project, _ j: Jornada, _ s: ProjectSection) -> URL {
        folder(p, j).appending(path: s.folderName, directoryHint: .isDirectory)
    }
    static func worldMapURL(_ p: Project, _ j: Jornada) -> URL { folder(p, j).appending(path: "worldmap.arexperience") }

    static func save(_ p: Project) {
        let url = folder(p)
        try? FileManager.default.createDirectory(at: url, withIntermediateDirectories: true)
        let enc = JSONEncoder()
        enc.outputFormatting = [.prettyPrinted, .sortedKeys]
        enc.dateEncodingStrategy = .iso8601
        try? enc.encode(p).write(to: url.appending(path: "proyecto.json"), options: .atomic)
    }

    static func all() -> [Project] {
        let dirs = (try? FileManager.default.contentsOfDirectory(at: root, includingPropertiesForKeys: nil)) ?? []
        let dec = JSONDecoder()
        dec.dateDecodingStrategy = .iso8601
        return dirs.compactMap { try? dec.decode(Project.self, from: Data(contentsOf: $0.appending(path: "proyecto.json"))) }
            .sorted { $0.created > $1.created }
    }

    static func delete(_ p: Project) { try? FileManager.default.removeItem(at: folder(p)) }
}
