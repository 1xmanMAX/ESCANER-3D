import EscanerCore
import Foundation
import simd

/// Coloca las secciones de un proyecto: ICP por parejas entre las que solapan + grafo de poses
/// global (Rust). Solo carga las secciones cuya caja toca la nueva: memoria acotada en edificios.
/// Usar siempre desde la misma cola serie.
final class SectionAligner {
    private var cache: [(UUID, ScanMesh)] = []
    private let maxCached = 6

    func remember(_ mesh: ScanMesh, for id: UUID) {
        cache.removeAll { $0.0 == id }
        cache.append((id, mesh))
        if cache.count > maxCached { cache.removeFirst() }
    }

    func mesh(_ p: Project, _ j: Jornada, _ s: ProjectSection) -> ScanMesh? {
        if let m = cache.first(where: { $0.0 == s.id })?.1 { return m }
        let url = ProjectStore.folder(p, j, s).appending(path: "tsdf.bin")
        guard let m = RustScanner.load(url, voxelSize: p.voxelSize)?.extractMesh() else { return nil }
        remember(m, for: s.id)
        return m
    }

    // Límites para aceptar una medida ICP. La geometría ambigua (pasillos) no se rechaza: su
    // información ya dice en qué dirección no se puede confiar y el grafo la respeta.
    static let minFitness: Float = 0.15
    static let maxCorrectionM: Float = 0.5
    static let maxCorrectionDeg: Float = 10

    /// Procesa la sección `id`, ya añadida al proyecto.
    func add(_ id: UUID, mesh: ScanMesh, to p: inout Project) {
        guard let ji = p.jornadas.firstIndex(where: { $0.sections.contains { $0.id == id } }),
              let si = p.jornadas[ji].sections.firstIndex(where: { $0.id == id }) else { return }
        remember(mesh, for: id)
        let (lo, hi) = mesh.bounds()
        p.jornadas[ji].sections[si].localMin = [lo.x, lo.y, lo.z]
        p.jornadas[ji].sections[si].localMax = [hi.x, hi.y, hi.z]
        // Las secciones de una jornada comparten marco ARKit: heredar la corrección de la anterior.
        if si > 0 { p.jornadas[ji].sections[si].matrix = p.jornadas[ji].sections[si - 1].matrix }

        link(sections: [id], in: &p)
        optimize(&p)
        if !p.jornadas[ji].placed { place(jornada: ji, in: &p) }
        describe(&p)
    }

    /// Intenta situar una jornada sin relocalizar buscando su geometría en el resto del proyecto.
    @discardableResult
    func place(jornada ji: Int, in p: inout Project) -> Bool {
        let own = parts(p) { k, _ in k == ji }
        let rest = parts(p) { k, j in k != ji && j.placed }
        guard let source = ScanMesh.merge(own), let target = ScanMesh.merge(rest) else { return false }
        var r = EscGlobalResult()
        guard esc_global_register(source.handle, target.handle, 0.08, &r) == 0, r.reliable != 0 else { return false }
        let g = simd_float4x4(columnMajor: withUnsafeBytes(of: r.transform) { Array($0.bindMemory(to: Float.self)) })
        for k in p.jornadas[ji].sections.indices {
            p.jornadas[ji].sections[k].matrix = g * p.jornadas[ji].sections[k].matrix
        }
        p.jornadas[ji].registered = true
        link(sections: p.jornadas[ji].sections.map(\.id), in: &p)
        optimize(&p)
        return true
    }

    private func parts(_ p: Project, where keep: (Int, Jornada) -> Bool) -> [(ScanMesh, simd_float4x4)] {
        var out: [(ScanMesh, simd_float4x4)] = []
        for (k, j) in p.jornadas.enumerated() where keep(k, j) {
            for s in j.sections { if let m = mesh(p, j, s) { out.append((m, s.matrix)) } }
        }
        return out
    }

    /// Mide por ICP las secciones dadas contra todas las que solapan en su mismo marco.
    private func link(sections ids: [UUID], in p: inout Project) {
        let all = p.jornadas.enumerated().flatMap { k, j in j.sections.map { (k, j, $0) } }
        for id in ids {
            guard let (kj, jj, sj) = all.first(where: { $0.2.id == id }), let mj = mesh(p, jj, sj) else { continue }
            for (ki, ji, si) in all where si.id != id {
                guard ki == kj || (jj.placed && ji.placed), sj.overlaps(si) else { continue }
                guard !p.loops.contains(where: { Set([$0.i, $0.j]) == Set([si.id, id]) }) else { continue }
                guard let mi = mesh(p, ji, si) else { continue }
                let initial = si.matrix.inverse * sj.matrix
                guard let r = ICPResult.align(source: mj, target: mi, initial: initial, voxel: p.voxelSize) else { continue }
                // Corrección medida en el centro de la sección (y no en el origen, quizá lejano).
                let c = SIMD4<Float>(sj.center, 1)
                let shift = simd_length((r.transform - initial) * c)
                let delta = r.transform * initial.inverse
                let cosine = (delta.columns.0.x + delta.columns.1.y + delta.columns.2.z - 1) / 2
                let deg = acos(min(1, max(-1, cosine))) * 180 / .pi
                guard r.fitness >= Self.minFitness, r.rmse <= max(3 * p.voxelSize, 0.015),
                      shift <= Self.maxCorrectionM, deg <= Self.maxCorrectionDeg else { continue }
                p.loops.append(SectionLoop(i: si.id, j: id, transform: r.transform.columnMajor,
                                           information: r.information, fitness: r.fitness, rmse: r.rmse))
            }
        }
    }

    /// Reoptimiza el grafo. Las jornadas situadas van juntas; cada una de las no situadas, por
    /// separado. `gcps`: puntos de control (no de comprobación) con su sección asignada.
    func optimize(_ p: inout Project, gcps: [ControlPoint] = [], model: GeoModel = .auto) {
        var groups: [[Int]] = [p.jornadas.indices.filter { p.jornadas[$0].placed }]
        groups += p.jornadas.indices.filter { !p.jornadas[$0].placed }.map { [$0] }
        for (g, group) in groups.enumerated() {
            let refs = group.flatMap { j in p.jornadas[j].sections.indices.map { (j, $0) } }
            guard !refs.isEmpty else { continue }
            var index: [UUID: UInt32] = [:]
            var secs = refs.enumerated().map { n, ref -> EscGraphSection in
                let s = p.jornadas[ref.0].sections[ref.1]
                index[s.id] = UInt32(n)
                var out = EscGraphSection()
                let t = s.transform.map(Double.init)
                withUnsafeMutableBytes(of: &out.transform) { d in t.withUnsafeBytes { d.copyMemory(from: $0) } }
                out.center = (Double(s.center.x), Double(s.center.y), Double(s.center.z))
                out.jornada = UInt32(ref.0)
                out.in_project_frame = p.jornadas[ref.0].inProjectFrame ? 1 : 0
                return out
            }
            let used = p.loops.indices.filter { index[p.loops[$0].i] != nil && index[p.loops[$0].j] != nil }
            var loops = used.map { k -> EscGraphLoop in
                let l = p.loops[k]
                var out = EscGraphLoop()
                out.i = index[l.i]!
                out.j = index[l.j]!
                withUnsafeMutableBytes(of: &out.transform) { d in l.transform.withUnsafeBytes { d.copyMemory(from: $0) } }
                withUnsafeMutableBytes(of: &out.information) { d in l.information.withUnsafeBytes { d.copyMemory(from: $0) } }
                return out
            }
            let points: [EscGraphGcp] = g > 0 ? [] : gcps.compactMap { c in
                guard c.role == .control, let id = c.section, let n = index[id], let l = c.sectionLocal, let s = c.survey else { return nil }
                return EscGraphGcp(section: n, local: (l.x, l.y, l.z), survey: (s.x, s.y, s.z),
                                   sigma: max(0.005, c.sigma ?? 0.01))
            }
            guard esc_graph_optimize(&secs, UInt32(secs.count), &loops, UInt32(loops.count),
                                     points, UInt32(points.count), model.rawValue) == 0 else { continue }
            for (n, ref) in refs.enumerated() {
                p.jornadas[ref.0].sections[ref.1].transform = withUnsafeBytes(of: secs[n].transform) {
                    $0.bindMemory(to: Double.self).map(Float.init)
                }
            }
            for (k, l) in zip(used, loops) { p.loops[k].active = l.active != 0 }
        }
    }

    /// Estado legible de cada sección.
    func describe(_ p: inout Project) {
        let first = p.jornadas.first?.sections.first?.id
        for ji in p.jornadas.indices {
            for si in p.jornadas[ji].sections.indices {
                let s = p.jornadas[ji].sections[si]
                let mine = p.loops.filter { $0.i == s.id || $0.j == s.id }
                let good = mine.filter(\.active)
                let rejected = mine.count - good.count
                var note: String
                var status: ProjectSection.Status
                if good.isEmpty {
                    status = .arkit
                    note = "Sin solape suficiente con otras secciones: posición de ARKit"
                } else {
                    status = .icp
                    let rmse = good.map(\.rmse).reduce(0, +) / Float(good.count)
                    let fit = good.map(\.fitness).max() ?? 0
                    note = String(format: "Unida a %d sección(es), solape %.0f %%, error %.1f mm", good.count, fit * 100, rmse * 1000)
                }
                if rejected > 0 { note += " · \(rejected) enlace(s) descartado(s) por contradictorios" }
                if s.id == first {
                    status = .reference
                    note = "Referencia del proyecto" + (good.isEmpty ? "" : " · " + note)
                }
                if !p.jornadas[ji].placed {
                    status = .unaligned
                    note = "Jornada sin situar en el proyecto · " + note
                }
                p.jornadas[ji].sections[si].status = status
                p.jornadas[ji].sections[si].note = note
            }
        }
    }

    /// Asigna cada punto a la sección con la superficie más cercana, para que se mueva con ella.
    func attach(_ points: inout [ControlPoint], in p: Project) {
        for k in points.indices where points[k].section == nil {
            guard let l = points[k].local else { continue }
            let q = SIMD3<Float>(Float(l.x), Float(l.y), Float(l.z))
            var best: (Float, ProjectSection)?
            for j in p.jornadas where j.placed {
                for s in j.sections {
                    let (lo, hi) = s.bounds
                    guard (0..<3).allSatisfy({ q[$0] >= lo[$0] - 0.1 && q[$0] <= hi[$0] + 0.1 }), let m = mesh(p, j, s) else { continue }
                    let local = s.matrix.inverse * SIMD4<Float>(q, 1)
                    let d = m.distance(to: SIMD3(local.x, local.y, local.z))
                    if best == nil || d < best!.0 { best = (d, s) }
                }
            }
            if let s = best?.1 {
                let c = s.matrix.inverse * SIMD4<Float>(q, 1)
                points[k].section = s.id
                points[k].sectionLocal = SIMD3(Double(c.x), Double(c.y), Double(c.z))
            }
        }
    }

    /// Une los splats entrenados de las secciones situadas. Devuelve cuántas secciones entraron.
    func mergedSplats(_ p: Project, to out: URL) -> Int? {
        withParts(p, file: "splat.ply") { list in
            let n = out.path.withCString { esc_splat_merge(list, UInt32(list.count), $0) }
            return n > 0 ? list.count : nil
        }
    }

    /// Malla única del proyecto: funde los volúmenes de las secciones situadas (sin superficies
    /// dobles en los solapes), por teselas para acotar la memoria.
    func mergedProject(_ p: Project) -> ScanMesh? {
        withParts(p, file: "tsdf.bin") { list in
            esc_project_fuse(list, UInt32(list.count), RustScanner.params(voxelSize: p.voxelSize), 3, 0.5, 3).map { ScanMesh(handle: $0) }
        }
    }

    /// Prepara para Rust las secciones situadas que tienen `file`.
    private func withParts<T>(_ p: Project, file: String, _ body: ([EscProjectPart]) -> T?) -> T? {
        var paths: [UnsafeMutablePointer<CChar>] = []
        defer { paths.forEach { free($0) } }
        var list: [EscProjectPart] = []
        for j in p.jornadas where j.placed {
            for s in j.sections {
                let url = ProjectStore.folder(p, j, s).appending(path: file)
                guard FileManager.default.fileExists(atPath: url.path), let path = strdup(url.path) else { continue }
                paths.append(path)
                var part = EscProjectPart()
                part.path = UnsafePointer(path)
                withUnsafeMutableBytes(of: &part.transform) { d in s.transform.withUnsafeBytes { d.copyMemory(from: $0) } }
                part.min = (s.localMin[0], s.localMin[1], s.localMin[2])
                part.max = (s.localMax[0], s.localMax[1], s.localMax[2])
                list.append(part)
            }
        }
        return list.isEmpty ? nil : body(list)
    }
}

extension simd_float4x4 {
    init(columnMajor t: [Float]) {
        self.init(columns: (SIMD4(t[0], t[1], t[2], t[3]), SIMD4(t[4], t[5], t[6], t[7]),
                            SIMD4(t[8], t[9], t[10], t[11]), SIMD4(t[12], t[13], t[14], t[15])))
    }
    var columnMajor: [Float] { [columns.0, columns.1, columns.2, columns.3].flatMap { [$0.x, $0.y, $0.z, $0.w] } }
}
