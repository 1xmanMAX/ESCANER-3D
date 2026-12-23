import Foundation
import simd

/// Proyecto → jornadas → secciones (ver docs/analisis/05 §6).
///
/// - Marco del proyecto = mundo ARKit de la primera jornada.
/// - Cada jornada que se relocaliza con el ARWorldMap de la anterior comparte ese marco; si no se
///   relocaliza, tiene marco propio y sus secciones quedan "sin alinear" con el resto (hasta que
///   exista el registro global).
/// - Cada sección guarda su TSDF, malla y fotos en su carpeta, en coordenadas de su jornada, y una
///   transformación sección → proyecto refinada por ICP contra las secciones que solapan.
struct ProjectSection: Codable, Identifiable, Hashable {
    enum Status: String, Codable {
        case reference      // primera sección: define el marco
        case icp            // pose ARKit corregida por ICP
        case arkit          // ICP no concluyente: se conserva la pose de ARKit
        case unaligned      // marco desconocido (jornada sin relocalizar)
    }
    var id = UUID()
    var name: String
    var folderName: String
    var created = Date()
    /// Sección → proyecto, column-major.
    var transform: [Float] = ProjectSection.identity
    var status: Status = .arkit
    var note = ""
    var fitness: Float?
    var rmse: Float?
    /// Corrección aplicada por ICP.
    var correctionCm: Float?
    var correctionDeg: Float?
    /// Caja envolvente en el marco del proyecto (para buscar solapes sin cargar mallas).
    var boundsMin: [Float] = [0, 0, 0]
    var boundsMax: [Float] = [0, 0, 0]

    static let identity: [Float] = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]

    var matrix: simd_float4x4 {
        get {
            let t = transform
            return simd_float4x4(columns: (SIMD4(t[0], t[1], t[2], t[3]), SIMD4(t[4], t[5], t[6], t[7]),
                                           SIMD4(t[8], t[9], t[10], t[11]), SIMD4(t[12], t[13], t[14], t[15])))
        }
        set {
            transform = [newValue.columns.0, newValue.columns.1, newValue.columns.2, newValue.columns.3]
                .flatMap { [$0.x, $0.y, $0.z, $0.w] }
        }
    }

    func overlaps(_ lo: SIMD3<Float>, _ hi: SIMD3<Float>, margin: Float = 0.3) -> Bool {
        (0..<3).allSatisfy { boundsMin[$0] - margin <= hi[$0] && lo[$0] <= boundsMax[$0] + margin }
    }
}

struct Jornada: Codable, Identifiable, Hashable {
    var id = UUID()
    var number: Int
    var date = Date()
    var folderName: String
    var sections: [ProjectSection] = []
    /// Comparte el marco del proyecto (primera jornada o relocalizada).
    var inProjectFrame = true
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
