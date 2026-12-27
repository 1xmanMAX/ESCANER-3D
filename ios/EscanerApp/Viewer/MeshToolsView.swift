import EscanerCore
import SceneKit
import SwiftUI
import simd

/// Medir (distancias, áreas, volúmenes) y recortar la malla. Sus coordenadas están en metros, con y vertical.
struct MeshToolsView: View {
    enum Tool: String, CaseIterable, Identifiable {
        case distance, area, volume, crop, object
        var id: String { rawValue }
        var label: String {
            switch self {
            case .distance: "Distancia"
            case .area: "Área"
            case .volume: "Volumen"
            case .crop: "Recortar"
            case .object: "Objeto"
            }
        }
    }

    @Binding var mesh: ScanMesh
    @Binding var version: Int
    let folder: URL
    @State var tool = Tool.distance
    @State var points: [SIMD3<Float>] = []
    /// Al darle el tamaño de verdad: cuánto, antes y después.
    var resized: ((Float, ScanMesh, ScanMesh) -> Void)?
    @State private var real = ""
    @State private var resizing = false
    /// Para la captura de pantalla de las pruebas: toque simulado al abrir.
    var pickAtStart: SIMD3<Float>?
    @State private var history: [ScanMesh] = []
    @State private var note = ""
    // Caja de recorte: giro y límites como fracción de la malla en los ejes de la caja.
    @State private var yaw: Float = 0
    @State private var low = SIMD3<Float>(repeating: 0)
    @State private var high = SIMD3<Float>(repeating: 1)
    @State private var bounds: (lo: SIMD3<Float>, hi: SIMD3<Float>) = (.zero, .one)
    // Volumen: altura de la base y resultado.
    @State private var base: Float = 0
    @State private var volume = EscVolume()
    // Quedarse solo con un objeto: lo que se ha encontrado al tocarlo.
    @State private var picked: ScanMesh?
    @State private var searching = false
    @State private var pickedAt: SIMD3<Float>?
    @State private var excluded: [SIMD3<Float>] = []
    @State private var progress = 0.0

    var body: some View {
        VStack(spacing: 0) {
            ToolSceneView(mesh: mesh, points: shownPoints, closed: tool == .area, box: tool == .crop ? box : nil,
                          plane: tool == .volume ? (base, bounds.lo, bounds.hi) : nil, highlight: tool == .object ? picked : nil, onTap: tap)
                .id(history.count)
                .overlay(alignment: .top) {
                    Text(hint).font(.caption).multilineTextAlignment(.center).padding(6).background(.thinMaterial, in: RoundedRectangle(cornerRadius: 10)).padding(8)
                }
            VStack(spacing: 10) {
                Picker("Herramienta", selection: $tool) { ForEach(Tool.allCases) { Text($0.label).tag($0) } }.pickerStyle(.segmented)
                switch tool {
                case .distance: distancePanel
                case .area: areaPanel
                case .volume: volumePanel
                case .crop: cropPanel
                case .object: objectPanel
                }
                if !note.isEmpty { Text(note).font(.caption).foregroundStyle(.secondary) }
            }
            .padding()
        }
        .navigationTitle("Medir y recortar")
        .navigationBarTitleDisplayMode(.inline)
        .onAppear { refreshBounds(); base = mesh.baseHeight; updateVolume(); if let pickAtStart, picked == nil { pick(pickAtStart) } }
        .onChange(of: tool) { note = ""; picked = nil; excluded = []; if tool == .volume { updateVolume() } }
        .onChange(of: yaw) { refreshBounds() }
    }

    private var hint: String {
        switch tool {
        case .distance: "Toca dos o más puntos de la malla"
        case .area: "Toca las esquinas de la superficie, en orden"
        case .volume: "Toca el suelo o la base desde la que medir"
        case .crop: "Ajusta la caja; lo de fuera se puede quitar"
        case .object: picked == nil ? "Toca el objeto con el que te quieres quedar" : usesPhotos ? "En naranja, lo que se conservará. Si sobra algo, tócalo." : "En naranja, lo que se conservará"
        }
    }

    private var shownPoints: [SIMD3<Float>] { tool == .distance || tool == .area ? points : [] }

    private func tap(_ p: SIMD3<Float>) {
        switch tool {
        case .distance, .area: points.append(p)
        case .volume: base = p.y; updateVolume()
        case .crop: break
        case .object:
            // Con algo ya elegido, otro toque dice «esto no».
            if picked != nil, let at = pickedAt, usesPhotos { excluded.append(p); pick(at) } else { pick(p) }
        }
    }

    /// Separa el objeto tocado de lo que lo sostiene.
    private func pick(_ p: SIMD3<Float>) {
        guard !searching else { return }
        searching = true
        note = ""
        (pickedAt, progress) = (p, 0)
        let (exclude, withPhotos, folder) = (excluded, usesPhotos, folder)
        let (m, voxel) = (mesh, ScanFolder(url: folder).isObject ? 0.005 : ScanSettings.shared.quality.voxelSize)
        Task {
            let found = await Task.detached { () -> ScanMesh? in
                if withPhotos, let scan = RustScanner.load(folder.appending(path: "tsdf.bin"), voxelSize: 0),
                   let o = try? ObjectSegmenter.voted(in: m, tap: p, exclude: exclude, scan: scan, dataset: folder.appending(path: "dataset"),
                                                      progress: { v in Task { @MainActor in progress = v } }) { return o }
                return ObjectSegmenter.byShape(in: m, tap: p, voxel: voxel)
            }.value
            searching = false
            picked = found
            if found == nil { note = "No lo distingo de lo que toca. Prueba a tocar más arriba, o usa «Recortar»." }
        }
    }

    private var usesPhotos: Bool { ObjectSegmenter.isAvailable && ScanFolder(url: folder).hasDataset && ScanFolder(url: folder).hasVolume }

    @ViewBuilder private var objectPanel: some View {
        if searching {
            if progress > 0 { ProgressView("Mirando las fotos…", value: progress) } else { ProgressView("Buscando el objeto…") }
        } else if let picked {
            HStack {
                Button("Elegir otro") { self.picked = nil; excluded = [] }.buttonStyle(.bordered)
                Button("Quedarme solo con esto") {
                    self.picked = nil
                    excluded = []
                    apply(picked)
                    note = "Hecho. El escaneo original se conserva."
                }
                .buttonStyle(.borderedProminent)
            }
        }
        if !history.isEmpty, picked == nil { undoButton }
    }

    private var undoButton: some View {
        Button("Deshacer") {
            mesh = history.removeLast()
            finishEdit()
        }
        .font(.callout)
    }

    private var pointButtons: some View {
        HStack {
            Button("Quitar último") { points.removeLast() }.disabled(points.isEmpty)
            Spacer()
            Button("Borrar todo") { points = [] }.disabled(points.isEmpty)
        }
        .font(.callout)
    }

    @ViewBuilder private var distancePanel: some View {
        let steps = zip(points, points.dropFirst())
        let total = steps.map { simd_distance($0, $1) }.reduce(0, +)
        if points.count >= 2 {
            let d = points[points.count - 1] - points[points.count - 2]
            LabeledContent(points.count > 2 ? "Último tramo" : "Distancia") { Text(metres(simd_length(d))).font(.title3.bold().monospacedDigit()) }
            LabeledContent("Horizontal · Desnivel", value: "\(metres(simd_length(SIMD2(d.x, d.z)))) · \(metres(abs(d.y)))")
            if points.count > 2 { LabeledContent("Recorrido total", value: metres(total)) }
        }
        // Con fotos no se sabe el tamaño: hace falta una distancia conocida.
        if points.count == 2, folder.lastPathComponent.hasPrefix("fotos") {
            HStack {
                TextField("Mide de verdad", text: $real).keyboardType(.decimalPad).textFieldStyle(.roundedBorder)
                Text("cm")
                Button("Ajustar el tamaño") { resize() }.buttonStyle(.borderedProminent).disabled(resizing || realCM == nil)
            }
            Text("Elige una distancia larga y toca bien los dos extremos: el error se reparte por todo el modelo.").font(.caption).foregroundStyle(.secondary)
        }
        pointButtons
    }

    private var realCM: Float? { Float(real.replacingOccurrences(of: ",", with: ".")).flatMap { $0 > 0.1 && $0 < 100_000 ? $0 : nil } }

    /// Todo a la vez: la malla, las copias guardadas y los sitios de las cámaras.
    private func resize() {
        guard let cm = realCM, points.count == 2 else { return }
        let d = simd_distance(points[0], points[1])
        guard d > 1e-5 else { return }
        let (k, old, folder) = (cm / 100 / d, mesh, folder)
        resizing = true
        Task {
            let new = await Task.detached(priority: .userInitiated) { () -> ScanMesh? in
                guard let new = old.scaled(by: k) else { return nil }
                let dataset = folder.appending(path: "dataset"), first = folder.appending(path: "malla.ply")
                if let photos = KeyframeRecorder.read(dataset) {
                    let moved = photos.map { p -> KeyframeRecorder.Keyframe in
                        var m = p.camToWorld
                        m.columns.3 = SIMD4(m.columns.3.x * k, m.columns.3.y * k, m.columns.3.z * k, 1)
                        return .init(name: p.name, camToWorld: m, fx: p.fx, fy: p.fy, cx: p.cx, cy: p.cy, width: p.width, height: p.height)
                    }
                    guard (try? KeyframeRecorder.write(moved, to: dataset)) != nil else { return nil }
                    for f in ["sparse/0/images_densa.txt", "sparse/0/images_arkit.txt"] { try? FileManager.default.removeItem(at: dataset.appending(path: f)) }
                    try? new.export(to: dataset.appending(path: "init.ply"), format: .gaussianPLY)
                }
                if let m = ScanMesh.load(first)?.scaled(by: k) { try? m.export(to: first, format: .meshPLY) }
                let cloud = folder.appending(path: "puntos.ply")
                if FileManager.default.fileExists(atPath: cloud.path) { try? new.export(to: cloud, format: .pointsPLY) }
                return new
            }.value
            resizing = false
            guard let new else { note = "No se ha podido cambiar el tamaño."; return }
            ScanReport.note(folder, String(format: "Tamaño real puesto por el usuario: ×%.4f, con una distancia de %.1f cm", k, cm))
            resized?(k, old, new)
            history = [] // eran del otro tamaño
            mesh = new
            real = ""
            finishEdit()
            note = "Hecho: el modelo ya tiene su tamaño real."
        }
    }

    @ViewBuilder private var areaPanel: some View {
        if points.count >= 3 {
            LabeledContent("Área") { Text(String(format: "%.3f m²", polygonArea)).font(.title3.bold().monospacedDigit()) }
            LabeledContent("Perímetro", value: metres(zip(points, points.dropFirst() + [points[0]]).map { simd_distance($0, $1) }.reduce(0, +)))
        }
        pointButtons
    }

    private var polygonArea: Float {
        var n = SIMD3<Float>.zero
        for i in 1..<max(points.count - 1, 1) { n += simd_cross(points[i] - points[0], points[i + 1] - points[0]) }
        return simd_length(n) / 2
    }

    @ViewBuilder private var volumePanel: some View {
        LabeledContent("Sobre la base") { Text(cubic(volume.above)).font(.title3.bold().monospacedDigit()) }
        if volume.below > 0.0001 { LabeledContent("Por debajo de la base", value: cubic(volume.below)) }
        LabeledContent("Superficie de la malla", value: String(format: "%.2f m²", volume.surface))
        Slider(value: $base, in: bounds.lo.y...max(bounds.hi.y, bounds.lo.y + 0.01)) { editing in if !editing { updateVolume() } }
        Text("Mide toda la malla que se ve: recorta antes lo que no quieras contar. La malla debe llegar hasta la base por todo el borde, y lo que no se escaneó por debajo (una mesa, por ejemplo) cuenta como macizo.")
            .font(.caption).foregroundStyle(.secondary)
    }

    @ViewBuilder private var cropPanel: some View {
        rangeRow("Ancho", 0)
        rangeRow("Alto", 1)
        rangeRow("Fondo", 2)
        HStack {
            Text("Giro").frame(width: 50, alignment: .leading)
            Slider(value: $yaw, in: 0...(.pi / 2))
            Text("\(Int((yaw * 180 / .pi).rounded()))°").font(.caption.monospacedDigit()).frame(width: 40)
        }
        HStack {
            Button("Quitar lo de fuera") { crop(keepInside: true) }.buttonStyle(.borderedProminent)
            Button("Quitar lo de dentro") { crop(keepInside: false) }.buttonStyle(.bordered)
        }
        HStack {
            Button("Quitar trozos sueltos") {
                guard let (m, n) = mesh.withoutLooseParts(fraction: 0.02) else { return }
                if n > 0 { apply(m) }
                note = n == 0 ? "No hay trozos sueltos" : "Quitados \(n) trozos sueltos"
            }
            Spacer()
            undoButton.disabled(history.isEmpty)
        }
        .font(.callout)
    }

    private func rangeRow(_ title: String, _ k: Int) -> some View {
        HStack {
            Text(title).frame(width: 50, alignment: .leading)
            Slider(value: Binding(get: { low[k] }, set: { low[k] = min($0, high[k] - 0.01) }), in: 0...1)
            Slider(value: Binding(get: { high[k] }, set: { high[k] = max($0, low[k] + 0.01) }), in: 0...1)
            Text(metres((high[k] - low[k]) * (bounds.hi[k] - bounds.lo[k]))).font(.caption.monospacedDigit()).frame(width: 62)
        }
    }

    /// Centro (mundo) y medias medidas de la caja.
    private var box: (center: SIMD3<Float>, half: SIMD3<Float>, yaw: Float) {
        let size = bounds.hi - bounds.lo
        // Un poco de holgura: con los límites al máximo debe entrar la malla entera.
        let a = bounds.lo + low * size - 0.001, b = bounds.lo + high * size + 0.001
        return (simd_quatf(angle: yaw, axis: SIMD3(0, 1, 0)).act((a + b) / 2), (b - a) / 2, yaw)
    }

    private func crop(keepInside: Bool) {
        let b = box
        guard let m = mesh.cropped(center: b.center, half: b.half, yaw: b.yaw, keepInside: keepInside) else {
            note = "No quedaría nada: ajusta la caja"
            return
        }
        apply(m)
        note = "Recortado"
    }

    private func apply(_ m: ScanMesh) {
        history.append(mesh)
        if history.count > 5 { history.removeFirst() }
        mesh = m
        finishEdit()
    }

    /// El escaneo original no se toca: la versión editada va en su propio archivo.
    private func finishEdit() {
        version += 1
        points = []
        low = .zero
        high = .one
        refreshBounds()
        updateVolume()
        let (m, url) = (mesh, folder.appending(path: "malla_editada.ply"))
        Task.detached { try? m.export(to: url, format: .meshPLY) }
    }

    private func refreshBounds() { bounds = mesh.bounds(simd_float4x4(simd_quatf(angle: -yaw, axis: SIMD3(0, 1, 0)))) }
    private func updateVolume() { volume = mesh.volume(base: base) }
    private func metres(_ v: Float) -> String { v < 1 ? String(format: "%.1f cm", v * 100) : String(format: "%.3f m", v) }
    private func cubic(_ v: Double) -> String { v < 0.1 ? String(format: "%.2f litros", v * 1000) : String(format: "%.3f m³", v) }
}

/// Malla con puntos, líneas, caja de recorte y plano de base.
struct ToolSceneView: UIViewRepresentable {
    let mesh: ScanMesh
    let points: [SIMD3<Float>]
    let closed: Bool
    let box: (center: SIMD3<Float>, half: SIMD3<Float>, yaw: Float)?
    let plane: (y: Float, lo: SIMD3<Float>, hi: SIMD3<Float>)?
    /// Se enseña en naranja y lo demás, apagado.
    var highlight: ScanMesh?
    let onTap: (SIMD3<Float>) -> Void

    func makeCoordinator() -> Coordinator { Coordinator(onTap: onTap) }

    func makeUIView(context: Context) -> SCNView {
        let view = SCNView()
        view.scene = SCNScene()
        view.allowsCameraControl = true
        view.autoenablesDefaultLighting = true
        view.backgroundColor = .systemBackground
        view.antialiasingMode = .multisampling4X
        let node = SCNNode(geometry: MeshViewer.geometry(mesh))
        node.name = "mesh"
        view.scene?.rootNode.addChildNode(node)
        view.scene?.rootNode.addChildNode(context.coordinator.overlay)
        let (lo, hi) = mesh.bounds()
        context.coordinator.scale = max(simd_length(hi - lo), 0.05)
        view.addGestureRecognizer(UITapGestureRecognizer(target: context.coordinator, action: #selector(Coordinator.tap(_:))))
        return view
    }

    func updateUIView(_ view: SCNView, context: Context) {
        let c = context.coordinator
        c.onTap = onTap
        if c.highlighted !== highlight {
            c.highlighted = highlight
            c.highlightNode?.removeFromParentNode()
            c.highlightNode = highlight.map { m in
                let g = MeshViewer.geometry(m)
                g.firstMaterial?.multiply.contents = UIColor(red: 1, green: 0.75, blue: 0.4, alpha: 1)
                g.firstMaterial?.emission.contents = UIColor(red: 0.45, green: 0.2, blue: 0, alpha: 1)
                g.firstMaterial?.readsFromDepthBuffer = true
                let n = SCNNode(geometry: g)
                n.renderingOrder = 1
                view.scene?.rootNode.addChildNode(n)
                return n
            }
            view.scene?.rootNode.childNode(withName: "mesh", recursively: false)?.opacity = highlight == nil ? 1 : 0.25
        }
        c.overlay.childNodes.forEach { $0.removeFromParentNode() }
        let r = CGFloat(c.scale) * 0.004
        for p in points { c.overlay.addChildNode(c.node(SCNSphere(radius: r * 1.8), .systemRed, at: p)) }
        var lines = Array(zip(points, points.dropFirst()))
        if closed, points.count > 2 { lines.append((points[points.count - 1], points[0])) }
        for (a, b) in lines { c.overlay.addChildNode(c.line(a, b, r * 0.7, .systemYellow)) }
        if let box {
            let q = simd_quatf(angle: box.yaw, axis: SIMD3(0, 1, 0))
            let corner = { (k: Int) -> SIMD3<Float> in
                box.center + q.act(box.half * SIMD3(k & 1 == 0 ? -1 : 1, k & 2 == 0 ? -1 : 1, k & 4 == 0 ? -1 : 1))
            }
            for k in 0..<8 { for bit in [1, 2, 4] where k & bit == 0 { c.overlay.addChildNode(c.line(corner(k), corner(k | bit), r * 0.5, .systemOrange)) } }
        }
        if let plane {
            let g = SCNPlane(width: CGFloat(plane.hi.x - plane.lo.x) * 1.2, height: CGFloat(plane.hi.z - plane.lo.z) * 1.2)
            let n = c.node(g, UIColor.systemBlue.withAlphaComponent(0.35), at: SIMD3((plane.lo.x + plane.hi.x) / 2, plane.y, (plane.lo.z + plane.hi.z) / 2))
            g.firstMaterial?.isDoubleSided = true
            n.eulerAngles.x = -.pi / 2
            c.overlay.addChildNode(n)
        }
    }

    final class Coordinator: NSObject {
        var onTap: (SIMD3<Float>) -> Void
        var highlighted: ScanMesh?
        var highlightNode: SCNNode?
        var scale: Float = 1
        let overlay = SCNNode()
        init(onTap: @escaping (SIMD3<Float>) -> Void) { self.onTap = onTap }

        func node(_ g: SCNGeometry, _ color: UIColor, at p: SIMD3<Float>) -> SCNNode {
            g.firstMaterial?.diffuse.contents = color
            g.firstMaterial?.lightingModel = .constant
            let n = SCNNode(geometry: g)
            n.simdPosition = p
            return n
        }

        func line(_ a: SIMD3<Float>, _ b: SIMD3<Float>, _ radius: CGFloat, _ color: UIColor) -> SCNNode {
            let n = node(SCNCylinder(radius: radius, height: CGFloat(max(simd_distance(a, b), 1e-5))), color, at: (a + b) / 2)
            n.geometry?.firstMaterial?.readsFromDepthBuffer = false
            n.renderingOrder = 10
            let d = b - a
            if simd_length(d) > 1e-5 { n.simdOrientation = simd_quatf(from: SIMD3(0, 1, 0), to: simd_normalize(d)) }
            return n
        }

        @objc func tap(_ g: UITapGestureRecognizer) {
            guard let view = g.view as? SCNView else { return }
            let hits = view.hitTest(g.location(in: view), options: [.searchMode: SCNHitTestSearchMode.all.rawValue])
            guard let hit = hits.first(where: { $0.node.name == "mesh" }) else { return }
            onTap(hit.simdWorldCoordinates)
        }
    }
}
