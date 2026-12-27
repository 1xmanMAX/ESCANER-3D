import EscanerCore
import SceneKit
import SwiftUI
import simd

/// Un cambio de la malla, para repetirlo en el modelo con fotos cuando ya no quedan las fotos.
struct MeshEdit {
    enum Kind { case cut, clean, close, scale(Float) }
    let kind: Kind
    let before: ScanMesh, after: ScanMesh

    /// Todos, en orden, desde `original`. false si no se puede: entonces `model` no se toca. Bloqueante.
    static func replay(_ edits: [MeshEdit], from original: URL, to model: URL) -> Bool {
        let work = model.deletingLastPathComponent().appending(path: "editando.esc3d"), fm = FileManager.default
        try? fm.removeItem(at: work)
        defer { try? fm.removeItem(at: work) }
        guard (try? fm.copyItem(at: original, to: work)) != nil else { return false }
        for e in edits {
            let code = work.path.withCString { p in
                switch e.kind {
                case .cut: esc_modelo_recorta(p, e.after.handle, 0.015, p, nil, nil, 0)
                case .scale(let k): esc_modelo_escala(p, k, p, nil, 0)
                case .clean: esc_modelo_mueve(p, e.before.handle, e.after.handle, p, nil, 0)
                case .close: esc_modelo_cierra(p, e.before.handle, e.after.handle, p, nil, 0)
                }
            }
            // Sin alisar o con un agujero abierto, el modelo sigue valiendo; con lo borrado o con otro tamaño, no.
            if code != 0 {
                switch e.kind {
                case .cut, .scale: return false
                case .clean, .close: break
                }
            }
        }
        return (try? fm.replaceItemAt(model, withItemAt: work)) != nil
    }
}

/// Quitar lo que sobra, alisar y cerrar agujeros, a pantalla completa. Lo marcado se ve en naranja antes de borrarlo, y todo se puede deshacer (core/include/limpieza.h).
struct MeshEditorView: View {
    enum Tool: Equatable { case look, touch, lasso, holes }
    /// Al pulsar «Listo», si ha cambiado algo.
    let done: (ScanMesh, [MeshEdit]) -> Void
    /// Cerca de donde se escaneaba: lo que hay alrededor es lo importante.
    let focus: SIMD3<Float>?
    /// En objetos lo delgado casi siempre es de verdad.
    let object: Bool
    @State private var mesh: ScanMesh
    @State private var marks: [UInt8]
    @State private var marked = 0
    @State private var tool = Tool.look
    @State private var history: [MeshEdit] = []
    @State private var holes: Holes?
    /// Lo que quizá sobre, sin marcar: de qué trozo es cada triángulo (0 = de ninguno). Se ve en azul y se toca para marcarlo entero.
    @State private var doubts: [UInt32] = []
    /// Hasta qué tamaño se proponen (m).
    @State private var span: Float = 0.12
    /// Marcas anteriores de esta malla.
    @State private var earlier: [[UInt8]] = []
    @State private var through = false
    @State private var size: Float = 0.55
    @State private var touched: SIMD3<Float>?
    @State private var before: [UInt8] = []
    @State private var note = ""
    @State private var working = ""
    @State private var chrome = true
    @State private var leaving = false
    @Environment(\.dismiss) private var dismiss

    /// Solo para las capturas: un toque ya hecho al abrir.
    private let startTouch: SIMD3<Float>?

    init(mesh: ScanMesh, focus: SIMD3<Float>?, object: Bool = false, startTouch: SIMD3<Float>? = nil, done: @escaping (ScanMesh, [MeshEdit]) -> Void) {
        self.done = done
        self.focus = focus
        self.object = object
        self.startTouch = startTouch
        _mesh = State(initialValue: mesh)
        _marks = State(initialValue: [UInt8](repeating: 0, count: mesh.triangleCount))
    }

    var body: some View {
        FullScreenViewer(title: "Editar", chrome: $chrome, handlesTaps: true) {
            EditorScene(mesh: mesh, marks: marks, stamp: marked &+ earlier.count &* 1_000_003 &+ (doubts.isEmpty ? 0 : 500_009), holes: holes, doubts: doubts, tool: tool, touch: touch, lasso: lasso, hole: toggle) { chrome.toggle() }
        } left: {
            toolButton(.look, "Mover", "hand.draw")
            toolButton(.touch, "Tocar", "hand.tap")
            toolButton(.lasso, "Rodear", "lasso")
        } right: {
            Button { suggest() } label: { SideLabel("Sobrantes", "wand.and.stars") }.accessibilityHint("Propone motas, trozos sueltos y lo que se ha visto por un hueco")
            Button { clean() } label: { SideLabel("Limpiar", "sparkles") }.accessibilityHint("Alisa el ruido de la superficie sin redondear los cantos")
            Button { findHoles() } label: { SideLabel("Agujeros", "bandage", selected: tool == .holes) }.accessibilityHint("Propone cerrar los agujeros pequeños")
            if let holes, holes.count > 0 { Button { close() } label: { SideLabel("Cerrar", "checkmark", selected: true) } }
            if marked > 0 { Button { remove() } label: { SideLabel("Borrar", "trash", selected: true) } }
            if !history.isEmpty || !earlier.isEmpty { Button { undo() } label: { SideLabel("Deshacer", "arrow.uturn.backward") } }
        } bottom: { bottomBar }
        .buttonStyle(.plain)
        .disabled(!working.isEmpty)
        .navigationBarBackButtonHidden(!history.isEmpty)
        .toolbar {
            if !history.isEmpty {
                ToolbarItem(placement: .cancellationAction) { Button("Cancelar") { leaving = true } }
                ToolbarItem(placement: .confirmationAction) { Button("Listo") { done(mesh, history); dismiss() } }
            }
        }
        .confirmationDialog("¿Descartar los cambios?", isPresented: $leaving, titleVisibility: .visible) { Button("Descartar", role: .destructive) { dismiss() } }
        .onChange(of: tool) {
            touched = nil
            if tool != .holes { holes = nil }
        }
        .task {
            guard let startTouch, touched == nil, history.isEmpty else { return }
            tool = .touch
            try? await Task.sleep(for: .seconds(1))
            touch(startTouch, .max)
        }
    }

    private func toolButton(_ t: Tool, _ text: String, _ symbol: String) -> some View {
        Button { tool = t; note = "" } label: { SideLabel(text, symbol, selected: tool == t) }
    }

    @ViewBuilder private var bottomBar: some View {
        if !working.isEmpty {
            HStack { ProgressView(); Text(working).font(.callout) }.padding(12).background(.regularMaterial, in: Capsule())
        } else if chrome {
            VStack(spacing: 8) {
                if tool == .touch, touched != nil {
                    HStack {
                        Text("Menos").font(.caption)
                        Slider(value: $size, in: 0...1) { Text("Cuánto se marca") } onEditingChanged: { if !$0, let touched { mark(at: touched) } }
                        Text("Más").font(.caption)
                    }
                } else if tool == .holes {
                    HStack {
                        Text("5 cm").font(.caption)
                        Slider(value: $span, in: 0.05...0.2) { Text("Hasta qué tamaño") } onEditingChanged: { if !$0 { findHoles() } }
                        Text("20 cm").font(.caption)
                    }
                } else if tool == .lasso {
                    Toggle("Marcar también lo que queda detrás", isOn: $through).font(.callout)
                }
                Text(message).font(.footnote).multilineTextAlignment(.center)
                if marked > 0 { Button("Quitar las marcas") { save(); setMarks([UInt8](repeating: 0, count: mesh.triangleCount)) }.font(.footnote).buttonStyle(.borderless) }
            }
            .padding(12)
            .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 16))
        }
    }

    private var message: String {
        if !note.isEmpty { return note }
        if let holes {
            return holes.items.isEmpty ? "No hay agujeros de hasta \(Int(span * 100)) cm que cerrar." : "\(holes.count) de \(holes.items.count) agujeros marcados. Toca uno para ponerlo o quitarlo, y pulsa «Cerrar»."
        }
        if marked > 0 { return "En naranja, lo que se borrará (\(marked * 200 < mesh.triangleCount ? "menos del 1" : String(100 * marked / max(mesh.triangleCount, 1))) % de la malla)." + (tool == .touch ? " Con el deslizador coges más o menos." : "") }
        switch tool {
        case .look: return "Pulsa «Sobrantes» para que la app busque lo que se coló, o elige «Tocar» o «Rodear»."
        case .touch: return "Toca el trozo que quieras quitar."
        case .holes: return "Mira qué agujeros se pueden cerrar."
        case .lasso: return "Rodea con el dedo lo que quieras quitar."
        }
    }

    // MARK: - Marcas

    private func setMarks(_ m: [UInt8]) { (marks, marked) = (m, m.reduce(0) { $0 + Int($1) }) }
    private func save() {
        earlier.append(marks)
        if earlier.count > 20 { earlier.removeFirst() }
    }

    private func touch(_ p: SIMD3<Float>, _ triangle: Int) {
        note = ""
        save()
        // Un trozo dudoso se marca o se quita entero.
        if triangle < doubts.count, doubts[triangle] > 0 {
            let piece = doubts[triangle], on: UInt8 = marks[triangle] == 0 ? 1 : 0
            var m = marks
            for (i, d) in doubts.enumerated() where d == piece { m[i] = on }
            touched = nil
            setMarks(m)
            return
        }
        (before, touched) = (marks, p)
        mark(at: p)
    }

    /// Sobre lo que había antes de este toque: así el deslizador amplía y encoge.
    private func mark(at p: SIMD3<Float>) {
        var m = before
        let n = esc_mesh_trozo(mesh.handle, [p.x, p.y, p.z], size, 1, &m)
        if n < 0 { note = "Ahí no hay nada." } else { setMarks(m) }
    }

    private func lasso(_ polygon: [SIMD2<Float>], _ viewProjection: simd_float4x4) {
        note = ""
        var m = marks
        let flat = polygon.flatMap { [$0.x, $0.y] }
        let n = withUnsafeBytes(of: viewProjection) { v in
            esc_mesh_lazo(mesh.handle, v.bindMemory(to: Float.self).baseAddress, flat, UInt32(polygon.count), through ? 0 : 1, 1, &m)
        }
        guard n > 0 else { note = "Dentro no hay nada."; return }
        save()
        setMarks(m)
    }

    private func suggest() {
        let current = mesh, now = marks, near = focus.map { [$0.x, $0.y, $0.z] }, object = object
        run("Buscando lo que sobra…") { () -> ([UInt8], [UInt32], String) in
            var piece = [UInt32](repeating: 0, count: current.triangleCount), found = [EscSobra](repeating: EscSobra(), count: 512)
            let n: Int = if let near { Int(esc_mesh_sobrantes(current.handle, near, &piece, &found, UInt32(found.count))) } else { Int(esc_mesh_sobrantes(current.handle, nil, &piece, &found, UInt32(found.count))) }
            guard n > 0 else { return (now, [], "No parece que sobre nada.") }
            let chosen = (0..<n).map { found[$0].seguro >= 0.5 }, unsure = (0..<n).map { !chosen[$0] && !(object && Int(found[$0].motivo) == Int(ESC_SOBRA_HILACHA)) }
            var m = now
            for (i, p) in piece.enumerated() where p > 0 {
                if Int(p) <= n, chosen[Int(p) - 1] { m[i] = 1 }
                if Int(p) > n || !unsure[Int(p) - 1] { piece[i] = 0 }
            }
            let far = (0..<n).filter { chosen[$0] && Int(found[$0].motivo) == Int(ESC_SOBRA_LEJOS) }.count, count = chosen.count { $0 }, maybe = unsure.count { $0 }
            return (m, piece, count == 0 ? maybe == 0 ? "No parece que sobre nada." : "Nada claro. En azul, \(maybe) trozos dudosos: toca los que sobren."
                : "Marcados \(count) trozos" + (far > 0 ? ", \(far) vistos de lejos o por un hueco" : "") + ". Repásalos y pulsa «Borrar»." + (maybe > 0 ? " En azul, \(maybe) dudosos: toca los que sobren." : ""))
        } then: { m, unsure, text in
            save()
            setMarks(m)
            doubts = unsure
            if unsure.contains(where: { $0 > 0 }) { tool = .touch }
            note = text
        }
    }

    // MARK: - Cambios

    private func remove() {
        let (current, now) = (mesh, marks)
        run("Borrando…") { now.withUnsafeBufferPointer { esc_mesh_quita(current.handle, $0.baseAddress) }.map { ScanMesh(handle: $0) } } then: { new in
            guard let new else { note = "No se puede borrar todo."; return }
            replace(new, .cut)
            note = ""
        }
    }

    private func clean() {
        let current = mesh
        run("Limpiando el ruido…") { () -> (ScanMesh?, EscLimpiaInforme) in
            var info = EscLimpiaInforme()
            return (esc_mesh_limpia(current.handle, 0.5, &info).map { ScanMesh(handle: $0) }, info)
        } then: { new, info in
            guard let new else { note = "Esta superficie ya está limpia."; return }
            replace(new, .clean)
            note = String(format: "Superficie alisada: se ha movido %.1f mm, y como mucho %.1f.", info.movido * 1000, info.maximo * 1000)
        }
    }

    // MARK: - Agujeros

    /// Propuestos por la app: un parche por agujero, y cuáles se van a cerrar.
    final class Holes {
        let items: [EscHueco]
        /// Todos los parches en una malla, y de qué agujero es cada triángulo (desde 1).
        let patches: ScanMesh?
        let owner: [UInt32]
        let span: Float
        let chosen: [UInt8]
        var count: Int { chosen.reduce(0) { $0 + Int($1) } }
        init(items: [EscHueco], patches: ScanMesh?, owner: [UInt32], span: Float, chosen: [UInt8]) { (self.items, self.patches, self.owner, self.span, self.chosen) = (items, patches, owner, span, chosen) }
        func toggling(_ i: Int) -> Holes {
            var c = chosen
            c[i] = 1 - c[i]
            return Holes(items: items, patches: patches, owner: owner, span: span, chosen: c)
        }
    }

    private func findHoles() {
        if marked > 0 { save(); setMarks([UInt8](repeating: 0, count: mesh.triangleCount)) }
        (tool, note) = (.holes, "")
        let (current, span) = (mesh, span)
        run("Buscando agujeros…") { () -> Holes in
            var found = [EscHueco](repeating: EscHueco(), count: 2000), patches: OpaquePointer?, owner: UnsafeMutablePointer<UInt32>?
            let n = max(0, Int(esc_mesh_huecos(current.handle, span, &found, UInt32(found.count), &patches, &owner)))
            defer { esc_huecos_free(owner) }
            let mesh = patches.map { ScanMesh(handle: $0) }, items = Array(found.prefix(n))
            let of = owner.map { Array(UnsafeBufferPointer(start: $0, count: mesh?.triangleCount ?? 0)) } ?? []
            return Holes(items: items, patches: mesh, owner: of, span: span, chosen: items.map { $0.seguro >= 0.5 ? 1 : 0 })
        } then: { if tool == .holes { holes = $0 } }
    }

    private func toggle(_ triangle: Int) {
        guard let h = holes, triangle < h.owner.count, h.owner[triangle] > 0, Int(h.owner[triangle]) <= h.items.count else { return }
        holes = h.toggling(Int(h.owner[triangle]) - 1)
    }

    private func close() {
        guard let h = holes else { return }
        let current = mesh
        run("Cerrando…") { esc_mesh_cierra(current.handle, h.span, h.chosen, UInt32(h.chosen.count)).map { ScanMesh(handle: $0) } } then: { new in
            guard let new else { note = "No se ha podido cerrar ninguno."; return }
            replace(new, .close)
            tool = .look
            note = "Cerrados \(h.count) agujeros."
        }
    }

    private func replace(_ new: ScanMesh, _ kind: MeshEdit.Kind) {
        history.append(MeshEdit(kind: kind, before: mesh, after: new))
        mesh = new
        holes = nil
        doubts = []
        earlier = []
        touched = nil
        setMarks([UInt8](repeating: 0, count: new.triangleCount))
    }

    private func undo() {
        note = ""
        touched = nil
        holes = nil
        if tool == .holes { tool = .look }
        if let m = earlier.popLast() { setMarks(m); return }
        guard let old = history.popLast() else { return }
        mesh = old.before
        doubts = []
        setMarks([UInt8](repeating: 0, count: mesh.triangleCount))
    }

    private func run<T>(_ text: String, _ work: @escaping () -> T, then: @escaping (T) -> Void) {
        guard working.isEmpty else { return }
        working = text
        Task {
            let r = await Task.detached(priority: .userInitiated, operation: work).value
            working = ""
            then(r)
        }
    }
}

/// La malla, lo marcado encima en naranja, y el dedo según la herramienta.
private struct EditorScene: UIViewRepresentable {
    let mesh: ScanMesh
    let marks: [UInt8]
    /// Cambia cuando cambian las marcas.
    let stamp: Int
    let holes: MeshEditorView.Holes?
    let doubts: [UInt32]
    let tool: MeshEditorView.Tool
    let touch: (SIMD3<Float>, Int) -> Void
    let lasso: ([SIMD2<Float>], simd_float4x4) -> Void
    let hole: (Int) -> Void
    let tapped: () -> Void

    func makeCoordinator() -> Coordinator { Coordinator() }

    func makeUIView(context: Context) -> SCNView {
        let view = SCNView()
        view.scene = SCNScene()
        view.allowsCameraControl = true
        view.autoenablesDefaultLighting = true
        view.backgroundColor = .systemBackground
        view.antialiasingMode = .multisampling4X
        let node = SCNNode()
        node.name = "mesh"
        view.scene?.rootNode.addChildNode(node)
        let c = context.coordinator
        c.node = node
        view.addGestureRecognizer(UITapGestureRecognizer(target: c, action: #selector(Coordinator.tap)))
        let draw = UIPanGestureRecognizer(target: c, action: #selector(Coordinator.draw))
        draw.maximumNumberOfTouches = 1
        view.addGestureRecognizer(draw)
        c.drawing = draw
        c.line.strokeColor = UIColor.systemOrange.cgColor
        c.line.fillColor = UIColor.systemOrange.withAlphaComponent(0.15).cgColor
        c.line.lineWidth = 3
        view.layer.addSublayer(c.line)
        return view
    }

    func updateUIView(_ view: SCNView, context: Context) {
        let c = context.coordinator
        (c.tool, c.touch, c.lasso, c.hole, c.tapped) = (tool, touch, lasso, hole, tapped)
        // Tras cada cambio, la misma vista: sin perder desde dónde se miraba.
        if c.shown !== mesh {
            (c.shown, c.stamp) = (mesh, -1)
            c.node?.geometry = MeshViewer.geometry(mesh)
        }
        showHoles(view, c)
        // Al rodear, el dedo dibuja en vez de girar.
        view.allowsCameraControl = tool != .lasso
        c.drawing?.isEnabled = tool == .lasso
        guard c.stamp != stamp else { return }
        c.stamp = stamp
        c.orange?.removeFromParentNode()
        c.orange = nil
        c.blue?.removeFromParentNode()
        c.blue = nil
        guard let base = c.node?.geometry else { return }
        let all = mesh.indices
        var chosen: [UInt32] = []
        for (t, m) in marks.enumerated() where m != 0 && t * 3 + 2 < all.count { chosen += [all[t * 3], all[t * 3 + 1], all[t * 3 + 2]] }
        var unsure: [UInt32] = []
        for (t, d) in doubts.enumerated() where d != 0 && t < marks.count && marks[t] == 0 { unsure += [all[t * 3], all[t * 3 + 1], all[t * 3 + 2]] }
        if !unsure.isEmpty {
            let n = SCNNode(geometry: SCNGeometry(sources: base.sources(for: .vertex), elements: [Self.piece(unsure)]))
            n.geometry?.materials = [Self.flat(.systemBlue)]
            n.renderingOrder = 5
            view.scene?.rootNode.addChildNode(n)
            c.blue = n
        }
        guard !chosen.isEmpty else { return }
        let n = SCNNode(geometry: SCNGeometry(sources: base.sources(for: .vertex), elements: [Self.piece(chosen)]))
        n.geometry?.materials = [Self.flat(.systemOrange)]
        // Encima de la malla, que ocupa el mismo sitio.
        n.renderingOrder = 5
        view.scene?.rootNode.addChildNode(n)
        c.orange = n
    }

    private static func piece(_ indices: [UInt32]) -> SCNGeometryElement { SCNGeometryElement(indices: indices, primitiveType: .triangles) }
    private static func flat(_ color: UIColor) -> SCNMaterial {
        let m = SCNMaterial()
        m.lightingModel = .constant
        m.diffuse.contents = color
        m.isDoubleSided = true
        m.transparency = 0.8
        return m
    }

    /// Los parches: en naranja los que se van a cerrar, y en azul los dudosos.
    private func showHoles(_ view: SCNView, _ c: Coordinator) {
        guard c.holes !== holes else { return }
        c.holes = holes
        c.patches?.removeFromParentNode()
        c.patches = nil
        guard let holes, let mesh = holes.patches else { return }
        let all = mesh.indices, base = MeshViewer.geometry(mesh).sources(for: .vertex), parent = SCNNode()
        for (on, color) in [(true, UIColor.systemOrange), (false, .systemBlue)] {
            var list: [UInt32] = [], from: [Int] = []
            for (t, o) in holes.owner.enumerated() where o > 0 && Int(o) <= holes.chosen.count && (holes.chosen[Int(o) - 1] == 1) == on {
                list += [all[t * 3], all[t * 3 + 1], all[t * 3 + 2]]
                from.append(t)
            }
            guard !list.isEmpty else { continue }
            let n = SCNNode(geometry: SCNGeometry(sources: base, elements: [Self.piece(list)]))
            n.geometry?.materials = [Self.flat(color)]
            n.renderingOrder = 5
            n.name = on ? "on" : "off"
            c.triangles[n.name!] = from
            parent.addChildNode(n)
        }
        view.scene?.rootNode.addChildNode(parent)
        c.patches = parent
    }

    @MainActor final class Coordinator: NSObject {
        var tool = MeshEditorView.Tool.look
        var touch: (SIMD3<Float>, Int) -> Void = { _, _ in }
        var lasso: ([SIMD2<Float>], simd_float4x4) -> Void = { _, _ in }
        var hole: (Int) -> Void = { _ in }
        var tapped: () -> Void = {}
        var stamp = -1
        var node: SCNNode?
        var shown: ScanMesh?
        var holes: MeshEditorView.Holes?
        var patches: SCNNode?
        /// Triángulo de los parches que corresponde a cada uno de los dibujados.
        var triangles: [String: [Int]] = [:]
        var orange: SCNNode?
        var blue: SCNNode?
        weak var drawing: UIPanGestureRecognizer?
        let line = CAShapeLayer()
        private var points: [CGPoint] = []

        @objc func tap(_ g: UITapGestureRecognizer) {
            guard let view = g.view as? SCNView else { return }
            guard tool == .touch || tool == .holes else { tapped(); return }
            let hits = view.hitTest(g.location(in: view), options: [.searchMode: SCNHitTestSearchMode.all.rawValue, .backFaceCulling: false])
            if tool == .holes {
                if let hit = hits.first(where: { $0.node.name == "on" || $0.node.name == "off" }), let from = triangles[hit.node.name!], hit.faceIndex < from.count { hole(from[hit.faceIndex]) } else { tapped() }
                return
            }
            if let hit = hits.first(where: { $0.node.name == "mesh" }) { touch(hit.simdWorldCoordinates, hit.faceIndex) } else { tapped() }
        }

        @objc func draw(_ g: UIPanGestureRecognizer) {
            guard let view = g.view as? SCNView else { return }
            let p = g.location(in: view)
            switch g.state {
            case .began: points = [p]
            case .changed: if let l = points.last, hypot(l.x - p.x, l.y - p.y) > 3 { points.append(p) }
            default:
                line.path = nil
                let (size, all) = (view.bounds.size, points)
                points = []
                guard g.state == .ended, all.count > 4, let eye = view.pointOfView?.presentation, let camera = eye.camera else { return }
                let projection = simd_float4x4(camera.projectionTransform(withViewportSize: size))
                lasso(all.map { SIMD2(Float($0.x / size.width), Float($0.y / size.height)) }, projection * eye.simdWorldTransform.inverse)
                return
            }
            let path = UIBezierPath()
            points.enumerated().forEach { $0.offset == 0 ? path.move(to: $0.element) : path.addLine(to: $0.element) }
            path.close()
            line.path = path.cgPath
        }
    }
}
