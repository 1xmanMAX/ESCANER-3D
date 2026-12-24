import EscanerCore
import Foundation
import simd

/// Punto de control (GCP) o de comprobación: posición marcada en el escaneo + coordenadas conocidas.
struct ControlPoint: Codable, Identifiable, Hashable {
    enum Role: UInt32, Codable, CaseIterable {
        case control = 0, check = 1, disabled = 2
        var label: String { ["Control", "Comprobación", "Desactivado"][Int(rawValue)] }
    }
    var id = UUID()
    var name: String
    var role: Role = .control
    /// Mundo ARKit (m); nil hasta marcarlo en la malla.
    var local: SIMD3<Double>?
    /// En proyectos: sección a la que pertenece y posición en su marco (se mueve con ella).
    var section: UUID?
    var sectionLocal: SIMD3<Double>?
    /// Precisión de la posición en el escaneo (m); la dan los marcadores AprilTag.
    var sigma: Double?
    var east: Double?, north: Double?, height: Double?

    var survey: SIMD3<Double>? {
        guard let east, let north, let height else { return nil }
        return SIMD3(east, north, height)
    }
}

enum GeoModel: UInt32, CaseIterable, Identifiable, Codable {
    case yaw4 = 0, yawScale5 = 1, rigid6 = 2, similarity7 = 3, auto = 4
    var id: UInt32 { rawValue }
    var label: String {
        switch self {
        case .yaw4: "4 parámetros (rumbo + traslación)"
        case .yawScale5: "5 parámetros (+ escala)"
        case .rigid6: "6 parámetros (rígida 3D)"
        case .similarity7: "7 parámetros (Helmert)"
        case .auto: "Automático"
        }
    }
}

struct Accuracy {
    var count = 0
    var e = 0.0, n = 0.0, u = 0.0, h = 0.0, d3 = 0.0, max = 0.0
    init(_ s: EscAccuracyStats) {
        count = Int(s.count); e = s.rmse_e; n = s.rmse_n; u = s.rmse_u; h = s.rmse_h; d3 = s.rmse_3d; max = s.max_3d
    }
}

struct GeorefResult {
    var transform: EscGeoTransform
    var control: Accuracy, controlLOO: Accuracy, check: Accuracy
    /// Por id de punto usado.
    var residuals: [UUID: (residual: SIMD3<Double>, loo: SIMD3<Double>?, suspect: Bool)]

    var modelLabel: String { GeoModel(rawValue: transform.model)?.label ?? "?" }
    var scalePPM: Double { (transform.scale - 1) * 1e6 }

    func apply(_ local: SIMD3<Double>) -> SIMD3<Double> {
        var t = transform
        var l = [local.x, local.y, local.z], o = [0.0, 0.0, 0.0]
        esc_georef_apply(&t, &l, &o)
        return SIMD3(o[0], o[1], o[2])
    }
}

enum GeorefError: LocalizedError {
    case notEnough, degenerate, invalid
    var errorDescription: String? {
        switch self {
        case .notEnough: "Faltan puntos de control con posición y coordenadas (mínimo 2; 3 para 6/7 parámetros)."
        case .degenerate: "Los puntos de control están alineados: repártelos por la escena."
        case .invalid: "Datos no válidos."
        }
    }
}

enum Georeferencer {
    static func solve(_ points: [ControlPoint], model: GeoModel) throws -> GeorefResult {
        let usable = points.filter { $0.local != nil && $0.survey != nil }
        let gcps = usable.map { p in
            EscGcp(local: (p.local!.x, p.local!.y, p.local!.z), survey: (p.survey!.x, p.survey!.y, p.survey!.z),
                   role: p.role.rawValue)
        }
        var report = EscGeorefReport()
        var res = [EscGcpResidual](repeating: EscGcpResidual(), count: gcps.count)
        let rc = esc_georef_solve(gcps, UInt32(gcps.count), model.rawValue, &report, &res)
        switch rc {
        case 0: break
        case -1: throw GeorefError.notEnough
        case -2: throw GeorefError.degenerate
        default: throw GeorefError.invalid
        }
        var map: [UUID: (SIMD3<Double>, SIMD3<Double>?, Bool)] = [:]
        for (p, r) in zip(usable, res) {
            let loo = SIMD3(r.leave_one_out.0, r.leave_one_out.1, r.leave_one_out.2)
            map[p.id] = (SIMD3(r.residual.0, r.residual.1, r.residual.2), loo.x.isNaN ? nil : loo, r.suspect != 0)
        }
        return GeorefResult(transform: report.transform, control: Accuracy(report.control),
                            controlLOO: Accuracy(report.control_loo), check: Accuracy(report.check), residuals: map)
    }

    enum CoordinateFormat: String, CaseIterable, Identifiable {
        case projected, geographic
        var id: String { rawValue }
        var label: String { self == .projected ? "E, N, H (metros)" : "Latitud, longitud, H (grados)" }
    }

    struct ImportError: LocalizedError {
        let line: String
        var errorDescription: String? { "No se entiende o está fuera de rango: «\(line)»" }
    }

    /// Lee "nombre, a, b, H" (coma, punto y coma, tabulador o espacio; ignora una cabecera). Con latitud y
    /// longitud convierte a UTM, todos los puntos en la zona del primero, y devuelve también su EPSG.
    static func parse(_ text: String, format: CoordinateFormat, etrs89: Bool) throws -> (points: [(String, Double, Double, Double)], epsg: Int?) {
        var out: [(String, Double, Double, Double)] = []
        var zone: UInt32 = 0
        var epsg: Int?
        for (i, raw) in text.split(whereSeparator: \.isNewline).enumerated() {
            let line = raw.trimmingCharacters(in: .whitespaces)
            if line.isEmpty || line.hasPrefix("#") { continue }
            let f = line.split(whereSeparator: { ",;\t ".contains($0) }).map(String.init)
            guard f.count >= 4, let a = Double(f[1]), let b = Double(f[2]), let h = Double(f[3]) else {
                if i == 0 { continue }
                throw ImportError(line: line)
            }
            guard format == .geographic else { out.append((f[0], a, b, h)); continue }
            var u = EscUtm()
            guard esc_geo_to_utm(a, b, zone, &u) == 0 else { throw ImportError(line: line) }
            zone = u.zone
            // ETRS89 / UTM solo existe para las zonas europeas; en el resto, WGS 84.
            let europe = etrs89 && u.north != 0 && (28...38).contains(u.zone)
            epsg = epsg ?? Int(u.zone) + (europe ? 25800 : u.north != 0 ? 32600 : 32700)
            out.append((f[0], u.easting, u.northing, h))
        }
        return (out, epsg)
    }

    static func reportCSV(_ points: [ControlPoint], _ r: GeorefResult) -> String {
        func f(_ v: Double) -> String { String(format: "%.4f", v) }
        var s = "# modelo,\(r.modelLabel)\n# escala_ppm,\(String(format: "%.1f", r.scalePPM))\n"
        s += "nombre,rol,E,N,H,dE,dN,dU,d3D,loo_dE,loo_dN,loo_dU,sospechoso\n"
        for p in points {
            guard let sv = p.survey, let res = r.residuals[p.id] else { continue }
            let d = res.residual
            let loo = res.loo.map { "\(f($0.x)),\(f($0.y)),\(f($0.z))" } ?? ",,"
            s += "\(p.name.replacingOccurrences(of: ",", with: " ")),\(p.role.label),\(f(sv.x)),\(f(sv.y)),\(f(sv.z)),"
            s += "\(f(d.x)),\(f(d.y)),\(f(d.z)),\(f(simd_length(d))),\(loo),\(res.suspect ? 1 : 0)\n"
        }
        for (name, a) in [("control", r.control), ("control_validacion_cruzada", r.controlLOO), ("comprobacion", r.check)] {
            s += "# rmse_\(name),n=\(a.count),E=\(f(a.e)),N=\(f(a.n)),U=\(f(a.u)),H=\(f(a.h)),3D=\(f(a.d3)),max=\(f(a.max))\n"
        }
        return s
    }
}

extension [ControlPoint] {
    /// Incorpora los marcadores situados al escanear: completa los puntos con su número ("7",
    /// "TAG7") y añade los que falten. No toca los que el usuario ya ha situado a mano.
    mutating func merge(markers: [(marker: FoundMarker, section: ProjectSection?)]) {
        let best = Dictionary(grouping: markers) { $0.marker.id }.compactMapValues { $0.min { $0.marker.sigma < $1.marker.sigma } }
        for (id, m) in best.sorted(by: { $0.key < $1.key }) {
            var k = firstIndex { FoundMarker.id(fromName: $0.name) == id }
            if k == nil {
                append(ControlPoint(name: "TAG\(id)"))
                k = count - 1
            }
            guard let k, self[k].local == nil else { continue }
            let p = m.marker.position
            self[k].local = p
            self[k].sigma = m.marker.sigma
            if let s = m.section {
                let q = s.matrix * SIMD4<Float>(Float(p.x), Float(p.y), Float(p.z), 1)
                self[k].local = SIMD3(Double(q.x), Double(q.y), Double(q.z))
                self[k].section = s.id
                self[k].sectionLocal = p
            }
        }
    }
}

struct GeorefStore: Codable {
    var points: [ControlPoint] = []
    var model: GeoModel = .auto
    var epsgHorizontal: Int = 0
    var epsgVertical: Int = 0

    static func url(_ folder: URL) -> URL { folder.appending(path: "georef.json") }
    static func load(_ folder: URL) -> GeorefStore {
        (try? JSONDecoder().decode(GeorefStore.self, from: Data(contentsOf: url(folder)))) ?? GeorefStore()
    }
    func save(_ folder: URL) {
        let enc = JSONEncoder()
        enc.outputFormatting = [.prettyPrinted, .sortedKeys]
        try? enc.encode(self).write(to: Self.url(folder), options: .atomic)
    }
}

extension ScanMesh {
    func exportLAS(to url: URL, transform: EscGeoTransform?, epsgHorizontal: Int, epsgVertical: Int, scale: Double = 0.001) throws {
        let rc: Int32 = url.path.withCString { path in
            if var t = transform {
                return esc_mesh_export_las(handle, path, &t, scale, UInt16(epsgHorizontal), UInt16(epsgVertical))
            }
            return esc_mesh_export_las(handle, path, nil, scale, UInt16(epsgHorizontal), UInt16(epsgVertical))
        }
        if rc != 0 { throw CocoaError(.fileWriteUnknown) }
    }
}
