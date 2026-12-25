#if DEBUG
import EscanerCore
import SwiftUI
import simd

/// Solo en compilaciones de depuración: abre una pantalla concreta con un escaneo sintético. Lo usa la
/// integración continua en el simulador (sin cámara ni LiDAR): `-demo <pantalla>`.
enum Demo {
    static let screens = ["inicio", "resultado", "distancia", "area", "volumen", "recortar", "georef", "proyectos", "proyecto",
                          "conjunto", "splat", "entrenar", "escaneos", "ajustes_ia", "comprobar", "foto", "ia", "lidar", "hibrido", "velocidad", "rapido"]

    static var screen: String? {
        let a = ProcessInfo.processInfo.arguments
        guard let i = a.firstIndex(of: "-demo"), i + 1 < a.count else { return nil }
        return a[i + 1]
    }

    /// Mesa con dos cajas en un suelo de 3×3 m, vista desde alrededor; pasa por el mismo núcleo que un escaneo.
    static func scan(offset: Float = 0) -> RustScanner {
        let scanner = RustScanner(voxelSize: 0.015)!
        let boxes: [(SIMD3<Float>, SIMD3<Float>, SIMD3<Float>)] = [
            ([-0.6, 0.70, -0.4], [0.6, 0.74, 0.4], [150, 100, 60]), ([-0.55, 0, -0.35], [-0.49, 0.70, -0.29], [120, 80, 50]),
            ([0.49, 0, -0.35], [0.55, 0.70, -0.29], [120, 80, 50]), ([-0.55, 0, 0.29], [-0.49, 0.70, 0.35], [120, 80, 50]),
            ([0.49, 0, 0.29], [0.55, 0.70, 0.35], [120, 80, 50]), ([-0.35, 0.74, -0.15], [-0.05, 0.99, 0.10], [200, 60, 50]),
            ([0.15, 0.74, -0.05], [0.35, 1.14, 0.15], [50, 110, 200]),
        ]
        let (w, h) = (160, 120)
        let k = EscIntrinsics(fx: 120, fy: 120, cx: 80, cy: 60)
        for i in 0..<24 {
            let a = Float(i) / 24 * 2 * .pi
            let eye = SIMD3<Float>(cos(a) * 1.7 + offset, i % 2 == 0 ? 1.6 : 0.9, sin(a) * 1.7)
            let z = simd_normalize(SIMD3<Float>(offset, 0.55, 0) - eye), x = simd_normalize(simd_cross(SIMD3(0, -1, 0), z)), y = simd_cross(z, x)
            var depth = [Float](repeating: 0, count: w * h), color = [UInt8](repeating: 255, count: w * h * 4)
            for p in 0..<w * h {
                let ray = SIMD3<Float>((Float(p % w) + 0.5 - k.cx) / k.fx, (Float(p / w) + 0.5 - k.cy) / k.fy, 1)
                let d = x * ray.x + y * ray.y + z * ray.z
                var t = d.y < 0 ? -eye.y / d.y : Float.infinity
                var c = SIMD3<Float>.zero
                if t.isFinite {
                    let q = eye + d * t
                    if abs(q.x) > 1.5 || abs(q.z) > 1.5 {
                        t = .infinity
                    } else {
                        c = (Int(floor(q.x * 3)) + Int(floor(q.z * 3))) % 2 == 0 ? [205, 200, 190] : [170, 165, 155]
                    }
                }
                for (lo, hi, col) in boxes {
                    let t0 = (lo - eye) / d, t1 = (hi - eye) / d
                    let near = simd_min(t0, t1).max(), far = simd_max(t0, t1).min()
                    if near < far, near > 0, near < t { t = near; c = col }
                }
                if t.isFinite { depth[p] = t }
                color[p * 4] = UInt8(c.z); color[p * 4 + 1] = UInt8(c.y); color[p * 4 + 2] = UInt8(c.x)
            }
            depth.withUnsafeBufferPointer { db in color.withUnsafeBufferPointer { cb in
                var f = EscDepthFrame()
                f.depth = db.baseAddress
                (f.width, f.height, f.depth_stride) = (UInt32(w), UInt32(h), UInt32(w * 4))
                f.intrinsics = k
                Pose.setCamToWorld(&f, simd_float4x4(columns: (SIMD4(x, 0), SIMD4(y, 0), SIMD4(z, 0), SIMD4(eye, 1))))
                (f.color.format, f.color.width, f.color.height) = (UInt32(ESC_COLOR_BGRA8), UInt32(w), UInt32(h))
                f.color.plane0 = cb.baseAddress
                f.color.plane0_stride = UInt32(w * 4)
                esc_scanner_integrate(scanner.pointer, &f)
            } }
        }
        return scanner
    }

    /// Escaneo guardado como si la app se hubiera cerrado a medias: solo el volumen.
    static func folder() -> URL {
        let url = ScanStorage.root.appending(path: "demo-interrumpido", directoryHint: .isDirectory)
        try? FileManager.default.removeItem(at: url)
        try? FileManager.default.createDirectory(at: url, withIntermediateDirectories: true)
        try? scan().save(to: url.appending(path: "tsdf.bin"))
        return url
    }

    static func project() -> Project {
        var p = Project(name: "Demo", voxelSize: 0.015, recordKeyframes: true)
        p.id = UUID(uuidString: "00000000-0000-0000-0000-0000000000AA")!
        ProjectStore.delete(p)
        var j = Jornada(number: 1, folderName: "jornada-01")
        for n in 1...2 {
            let s = ProjectSection(name: "J1·S\(n)", folderName: "seccion-0\(n)")
            let scanner = scan(offset: Float(n - 1) * 0.2), mesh = scanner.extractMesh()!
            p.jornadas = [j]
            let dir = ProjectStore.folder(p, j, s)
            try? FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
            try? scanner.save(to: dir.appending(path: "tsdf.bin"))
            j.sections.append(s)
            j.sectionCounter = n
            p.jornadas = [j]
            SectionAligner().add(s.id, mesh: mesh, to: &p)
            j = p.jornadas[0]
        }
        ProjectStore.save(p)
        return p
    }
}

struct DemoView: View {
    let screen: String
    @State private var folder: URL?
    @State private var mesh: ScanMesh?
    @State private var project: ProjectController?
    @State private var splat: URL?
    @State private var version = 0

    var body: some View {
        NavigationStack {
            if screen == "inicio" { ContentView() } else if folder == nil { ProgressView("Preparando la demostración…") } else { content }
        }
        .task {
            guard screen != "inicio" else { return }
            let url = Demo.folder()
            if screen == "escaneos" { folder = url; return }
            // Por el mismo camino que «Recuperar escaneo interrumpido».
            mesh = ScanFolder(url: url).loadMesh()
            if ["proyecto", "proyectos", "conjunto"].contains(screen) { project = ProjectController(Demo.project()) }
            if screen == "conjunto" { mesh = await project?.mergedMesh() }
            if screen == "splat", let mesh {
                let out = url.appending(path: "splat.ply")
                try? mesh.export(to: out, format: .gaussianPLY)
                splat = out
            }
            folder = url
        }
    }

    @ViewBuilder private var content: some View {
        if let folder {
            switch screen {
            case "escaneos": ScanLibraryView()
            case "proyectos": ProjectListView()
            case "ajustes_ia": AISettingsView()
            case "comprobar": LiDARCheckView()
            case "rapido": QuickScanView()
            case "lidar": LiDARScanView(recordKeyframes: false)
            case "hibrido": LiDARScanView(recordKeyframes: true)
            case "velocidad": SpeedTestView()
            case "foto": PhotoScanView()
            case "ia": AIGenerateView()
            case "entrenar": SplatTrainView(scanFolder: folder)
            default:
                if let project, screen == "proyecto" {
                    ProjectDetailView(controller: project)
                } else if let splat {
                    SplatViewerScreen(url: splat)
                } else if let mesh {
                    meshScreen(mesh, folder)
                } else {
                    Text("ERROR: sin malla")
                }
            }
        }
    }

    @ViewBuilder private func meshScreen(_ mesh: ScanMesh, _ folder: URL) -> some View {
        let binding = Binding(get: { self.mesh ?? mesh }, set: { self.mesh = $0 })
        let top: [SIMD3<Float>] = [[-0.6, 0.74, -0.4], [0.6, 0.74, -0.4], [0.6, 0.74, 0.4], [-0.6, 0.74, 0.4]]
        switch screen {
        case "distancia": MeshToolsView(mesh: binding, version: $version, folder: folder, tool: .distance, points: Array(top.prefix(2)))
        case "area": MeshToolsView(mesh: binding, version: $version, folder: folder, tool: .area, points: top)
        case "volumen": MeshToolsView(mesh: binding, version: $version, folder: folder, tool: .volume)
        case "recortar": MeshToolsView(mesh: binding, version: $version, folder: folder, tool: .crop)
        case "georef": GeoreferenceView(mesh: mesh, folder: folder)
        default: MeshResultView(result: ScanResult(mesh: mesh, folder: folder), project: project)
        }
    }
}
#endif
