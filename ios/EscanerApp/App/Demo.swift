#if DEBUG
import CoreImage
import EscanerCore
import SwiftUI
import simd

/// Solo en compilaciones de depuración: abre una pantalla concreta con un escaneo sintético. Lo usa la
/// integración continua en el simulador (sin cámara ni LiDAR): `-demo <pantalla>`.
enum Demo {
    static let screens = ["inicio", "metodos", "ajustes", "laboratorio", "informe", "experimento", "miniatura", "objeto", "resultado", "distancia", "area", "volumen", "recortar", "georef", "proyectos", "proyecto",
                          "conjunto", "splat", "paseo", "reabrir", "entrenar", "escaneos", "ajustes_ia", "comprobar", "foto", "ia", "lidar", "hibrido", "velocidad", "rapido", "textura", "recorrido", "foto3d", "capturar_recorrido", "capturar_foto3d", "dos_camaras"]

    static var screen: String? {
        let a = ProcessInfo.processInfo.arguments
        guard let i = a.firstIndex(of: "-demo"), i + 1 < a.count else { return nil }
        return a[i + 1]
    }

    /// Mesa con dos cajas en un suelo de 3×3 m, vista `i` de `n` alrededor.
    static func view(_ i: Int, of n: Int, w: Int, h: Int, offset: Float) -> (depth: [Float], color: [UInt8], k: EscIntrinsics, pose: simd_float4x4) {
        let boxes: [(SIMD3<Float>, SIMD3<Float>, SIMD3<Float>)] = [
            ([-0.6, 0.70, -0.4], [0.6, 0.74, 0.4], [150, 100, 60]), ([-0.55, 0, -0.35], [-0.49, 0.70, -0.29], [120, 80, 50]),
            ([0.49, 0, -0.35], [0.55, 0.70, -0.29], [120, 80, 50]), ([-0.55, 0, 0.29], [-0.49, 0.70, 0.35], [120, 80, 50]),
            ([0.49, 0, 0.29], [0.55, 0.70, 0.35], [120, 80, 50]), ([-0.35, 0.74, -0.15], [-0.05, 0.99, 0.10], [200, 60, 50]),
            ([0.15, 0.74, -0.05], [0.35, 1.14, 0.15], [50, 110, 200]),
        ]
        let f = Float(w) * 0.75
        let k = EscIntrinsics(fx: f, fy: f, cx: Float(w) / 2, cy: Float(h) / 2)
        let a = Float(i) / Float(n) * 2 * .pi
        let eye = SIMD3<Float>(cos(a) * 1.7 + offset, i % 4 < 2 ? 1.6 : 0.9, sin(a) * 1.7)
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
                if near < far, near > 0, near < t {
                    t = near
                    // Rayas de 1 cm: solo se ven si las fotos llegan a la malla.
                    let q = eye + d * t
                    c = Int(floor((q.x + q.y + q.z) * 50)) % 2 == 0 ? col : col * 0.6
                }
            }
            if t.isFinite { depth[p] = t }
            color[p * 4] = UInt8(c.z); color[p * 4 + 1] = UInt8(c.y); color[p * 4 + 2] = UInt8(c.x)
        }
        return (depth, color, k, simd_float4x4(columns: (SIMD4(x, 0), SIMD4(y, 0), SIMD4(z, 0), SIMD4(eye, 1))))
    }

    /// Escaneo de esa escena por el mismo núcleo que uno real.
    static func scan(offset: Float = 0) -> RustScanner {
        let scanner = RustScanner(voxelSize: 0.015)!
        let (w, h) = (160, 120)
        for i in 0..<24 {
            let v = view(i, of: 24, w: w, h: h, offset: offset)
            v.depth.withUnsafeBufferPointer { db in v.color.withUnsafeBufferPointer { cb in
                var f = EscDepthFrame()
                f.depth = db.baseAddress
                (f.width, f.height, f.depth_stride) = (UInt32(w), UInt32(h), UInt32(w * 4))
                f.intrinsics = v.k
                Pose.setCamToWorld(&f, v.pose)
                (f.color.format, f.color.width, f.color.height) = (UInt32(ESC_COLOR_BGRA8), UInt32(w), UInt32(h))
                f.color.plane0 = cb.baseAddress
                f.color.plane0_stride = UInt32(w * 4)
                esc_scanner_integrate(scanner.pointer, &f)
            } }
        }
        return scanner
    }

    /// Fotos de la misma escena, escritas como las del escáner (JPEG de iOS + poses COLMAP). Prueba el camino de la textura.
    /// `every`: una de cada tantas vistas de la vuelta de `of`; con pocas y juntas, un arco como el de una foto 3D.
    static func photos(_ dataset: URL, count n: Int = 12, every: Int = 2, of turn: Int = 24) {
        let (w, h) = (320, 240), ci = CIContext()
        let images = dataset.appending(path: "images", directoryHint: .isDirectory), sparse = dataset.appending(path: "sparse/0", directoryHint: .isDirectory)
        for d in [images, sparse] { try? FileManager.default.createDirectory(at: d, withIntermediateDirectories: true) }
        var cameras = "", poses = ""
        for i in 0..<n {
            let v = view(i * every, of: turn, w: w, h: h, offset: 0), name = String(format: "%05d.jpg", i)
            let bytes = Data(v.color)
            let image = CIImage(bitmapData: bytes, bytesPerRow: w * 4, size: CGSize(width: w, height: h), format: .BGRA8, colorSpace: CGColorSpace(name: CGColorSpace.sRGB))
            try? ci.writeJPEGRepresentation(of: image, to: images.appending(path: name), colorSpace: CGColorSpace(name: CGColorSpace.sRGB)!,
                                            options: [kCGImageDestinationLossyCompressionQuality as CIImageRepresentationOption: 0.92])
            let m = v.pose.inverse, q = simd_quatf(simd_float3x3(SIMD3(m.columns.0.x, m.columns.0.y, m.columns.0.z), SIMD3(m.columns.1.x, m.columns.1.y, m.columns.1.z), SIMD3(m.columns.2.x, m.columns.2.y, m.columns.2.z)))
            let t = m.columns.3
            cameras += "\(i + 1) PINHOLE \(w) \(h) \(v.k.fx) \(v.k.fy) \(v.k.cx) \(v.k.cy)\n"
            poses += "\(i + 1) \(q.real) \(q.imag.x) \(q.imag.y) \(q.imag.z) \(t.x) \(t.y) \(t.z) \(i + 1) \(name)\n\n"
        }
        try? cameras.write(to: sparse.appending(path: "cameras.txt"), atomically: true, encoding: .utf8)
        try? poses.write(to: sparse.appending(path: "images.txt"), atomically: true, encoding: .utf8)
    }

    /// Escaneo guardado como si la app se hubiera cerrado a medias: solo el volumen.
    static func folder() -> URL {
        let url = ScanStorage.root.appending(path: "demo-interrumpido", directoryHint: .isDirectory)
        try? FileManager.default.removeItem(at: url)
        try? FileManager.default.createDirectory(at: url, withIntermediateDirectories: true)
        try? scan().save(to: url.appending(path: "tsdf.bin"))
        return url
    }

    static func report() -> ScanReport {
        ScanReport(mode: "dense", object: true, voxelMM: 5, seconds: 48, frames: 610, photos: 34, warnings: ["Muévete más despacio": 0.18], maxDriftMM: 12,
                   covered: 0.7, triangles: 48_210, looseParts: 6, events: ["Fotos sobre el modelo: 34 de 34 fotos usadas"])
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
            if screen == "inicio" { ContentView() } else if screen == "metodos" { MethodsView() } else if screen == "ajustes" { SettingsView() }
            else if screen == "laboratorio" { LaboratoryView() } else if screen == "experimento" { ExperimentView(experiment: .improve) } else if folder == nil { ProgressView("Preparando la demostración…") } else { content }
        }
        .task {
            guard !["inicio", "metodos", "ajustes", "laboratorio", "experimento"].contains(screen) else { return }
            let url = Demo.folder()
            if screen == "escaneos" {
                // Uno terminado, con su miniatura e informe, y otro interrumpido.
                let done = ScanStorage.root.appending(path: "hibrido-demo", directoryHint: .isDirectory)
                try? FileManager.default.removeItem(at: done)
                try? FileManager.default.copyItem(at: url, to: done)
                _ = ScanFolder(url: done).loadMesh()
                ScanFolder(url: done).rename("Mesa con dos cajas")
                Demo.report().save(done)
                folder = url
                return
            }
            Demo.report().save(url)
            // Por el mismo camino que «Recuperar escaneo interrumpido».
            if ["textura", "recorrido", "reabrir"].contains(screen) { Demo.photos(url.appending(path: "dataset")) }
            if screen == "foto3d" { Demo.photos(url.appending(path: "dataset"), every: 1, of: 90) }
            mesh = ScanFolder(url: url).loadMesh()
            if screen == "recorrido" || screen == "foto3d", let mesh {
                let maker = PanoramaMaker()
                if !(await maker.make(screen == "foto3d" ? .photo : .tour, mesh: mesh, folder: url)) { print("ERROR: \(maker.failure ?? "cancelado")") }
            }
            if screen == "reabrir", let mesh {
                // Poner las fotos, entrar a mitad, salir y volver a entrar, a mitad y ya hecho: tiene que hacerse una sola vez.
                let count = { ScanReport.load(url)?.events.filter { $0.hasPrefix("Fotos sobre el modelo") }.count ?? 0 }
                let before = count() // el informe de ejemplo ya trae una
                let reopen = {
                    folder = nil
                    try? await Task.sleep(for: .seconds(1))
                    self.mesh = await Task.detached { ScanFolder(url: url).loadMesh() }.value
                    folder = url
                }
                let first = PhotoTexture()
                first.start(mesh: mesh, folder: url)
                await reopen()
                await reopen()
                for _ in 0..<60 where count() == before { try? await Task.sleep(for: .seconds(1)) }
                let once = count() - before
                await reopen()
                try? await Task.sleep(for: .seconds(15))
                print("REABRIR: \(once) al entrar dos veces a mitad, \(count() - before) tras volver a entrar ya hecho")
                fflush(stdout)
                return
            }
            if ["proyecto", "proyectos", "conjunto"].contains(screen) { project = ProjectController(Demo.project()) }
            if screen == "conjunto" { mesh = await project?.mergedMesh() }
            if screen == "splat" || screen == "paseo", let mesh {
                if screen == "paseo" { Demo.photos(url.appending(path: "dataset"), count: 24, every: 1) }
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
            case "escaneos": LibraryView()
            case "informe": ScanReportView(folder: folder)
            case "proyectos": ProjectListView()
            case "ajustes_ia": AISettingsView()
            case "comprobar": LiDARCheckView()
            case "rapido": QuickScanView()
            case "recorrido": TourScreen(folder: folder)
            case "foto3d": Photo3DScreen(folder: folder)
            case "capturar_recorrido": TourCaptureView()
            case "capturar_foto3d": Photo3DCaptureView()
            case "dos_camaras": DualTestView()
            case "escanear_dos": DualScanView()
            case "objeto_como": ObjectScanChooser()
            case "lidar": LiDARScanView(recordKeyframes: false, object: true)
            case "hibrido": LiDARScanView(recordKeyframes: true, object: true)
            case "velocidad": SpeedTestView()
            case "miniatura": MiniatureDemo()
            case "foto": PhotoScanView()
            case "motores": PhotoEngineTestView()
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
        case "objeto": MeshToolsView(mesh: binding, version: $version, folder: folder, tool: .object, pickAtStart: [0.25, 1.14, 0.05])
        case "editar": MeshEditorView(mesh: mesh, focus: nil, startTouch: [0.25, 1.14, 0.05]) { new, _ in self.mesh = new }
        case "georef": GeoreferenceView(mesh: mesh, folder: folder)
        default: MeshResultView(result: ScanResult(mesh: mesh, folder: folder), project: project)
        }
    }
}
#endif
