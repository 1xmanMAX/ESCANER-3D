import Foundation
import simd

/// Alinea cada sección nueva contra las secciones anteriores que solapan (ICP robusto en Rust).
/// Solo se cargan las secciones cuya caja envolvente toca la nueva: memoria acotada en edificios.
final class SectionAligner {
    private var cache: [UUID: ScanMesh] = [:]
    private let maxCached = 6

    func remember(_ mesh: ScanMesh, for id: UUID) {
        if cache.count >= maxCached, let k = cache.keys.first { cache[k] = nil }
        cache[id] = mesh
    }

    func mesh(_ p: Project, _ j: Jornada, _ s: ProjectSection) -> ScanMesh? {
        if let m = cache[s.id] { return m }
        let url = ProjectStore.folder(p, j, s).appending(path: "tsdf.bin")
        guard let m = RustScanner.load(url, voxelSize: p.voxelSize)?.extractMesh() else { return nil }
        remember(m, for: s.id)
        return m
    }

    /// Límites de aceptación de la corrección ICP.
    static let minFitness: Float = 0.2
    static let maxCorrectionM: Float = 0.5
    static let maxCorrectionDeg: Float = 10

    /// Rellena transformación, estado y caja de `section` (en la jornada `ji` del proyecto).
    func align(_ mesh: ScanMesh, section: inout ProjectSection, project p: Project, jornada ji: Int) {
        let jornada = p.jornadas[ji]
        let initial = matrix_identity_float4x4 // las secciones de una jornada comparten su marco ARKit
        let (lo, hi) = mesh.bounds(initial)

        // Candidatas en el mismo marco: secciones de jornadas en el marco del proyecto, o de esta
        // misma jornada si no se relocalizó.
        var parts: [(ScanMesh, simd_float4x4)] = []
        for (k, j) in p.jornadas.enumerated() {
            let sameFrame = jornada.inProjectFrame ? j.inProjectFrame : k == ji
            guard sameFrame else { continue }
            for s in j.sections where s.id != section.id && s.overlaps(lo, hi) {
                if let m = self.mesh(p, j, s) { parts.append((m, s.matrix)) }
            }
        }

        section.matrix = initial
        defer {
            let (blo, bhi) = mesh.bounds(section.matrix)
            section.boundsMin = [blo.x, blo.y, blo.z]
            section.boundsMax = [bhi.x, bhi.y, bhi.z]
            remember(mesh, for: section.id)
        }
        let isFirst = p.jornadas.allSatisfy { $0.sections.allSatisfy { $0.id == section.id } }
        guard !parts.isEmpty else {
            if isFirst {
                section.status = .reference
                section.note = "Sección de referencia del proyecto"
            } else {
                section.status = jornada.inProjectFrame ? .arkit : .unaligned
                section.note = "Sin solape con secciones anteriores: se usa la pose de ARKit"
            }
            return
        }
        guard let target = ScanMesh.merge(parts),
              let r = ICPResult.align(source: mesh, target: target, initial: initial, voxel: p.voxelSize) else {
            section.status = jornada.inProjectFrame ? .arkit : .unaligned
            section.note = "ICP no convergió: se usa la pose de ARKit"
            return
        }
        let delta = r.transform * initial.inverse
        let cm = simd_length(SIMD3(delta.columns.3.x, delta.columns.3.y, delta.columns.3.z)) * 100
        let trace = delta.columns.0.x + delta.columns.1.y + delta.columns.2.z
        let deg = acos(min(1, max(-1, (trace - 1) / 2))) * 180 / .pi
        section.fitness = r.fitness
        section.rmse = r.rmse

        let maxRmse = max(3 * p.voxelSize, 0.01)
        let reason: String? =
            r.fitness < Self.minFitness ? String(format: "solape insuficiente (%.0f %%)", r.fitness * 100)
            : r.rmse > maxRmse ? String(format: "error residual alto (%.1f mm)", r.rmse * 1000)
            : r.degenerate ? "geometría degenerada (pasillo o pared lisa)"
            : cm > Self.maxCorrectionM * 100 || deg > Self.maxCorrectionDeg ? String(format: "corrección excesiva (%.0f cm, %.1f°)", cm, deg)
            : nil
        if let reason {
            section.status = jornada.inProjectFrame ? .arkit : .unaligned
            section.note = "ICP descartado: \(reason). Se usa la pose de ARKit."
            return
        }
        section.matrix = r.transform
        section.status = jornada.inProjectFrame ? .icp : .unaligned
        section.correctionCm = cm
        section.correctionDeg = deg
        section.note = String(format: "ICP contra %d secciones: corrección %.1f cm / %.2f°, solape %.0f %%, error %.1f mm",
                              parts.count, cm, deg, r.fitness * 100, r.rmse * 1000)
    }

    /// Malla conjunta del proyecto (solo secciones en el marco del proyecto).
    func mergedProject(_ p: Project) -> ScanMesh? {
        var parts: [(ScanMesh, simd_float4x4)] = []
        for j in p.jornadas where j.inProjectFrame {
            for s in j.sections { if let m = mesh(p, j, s) { parts.append((m, s.matrix)) } }
        }
        return ScanMesh.merge(parts)
    }
}
