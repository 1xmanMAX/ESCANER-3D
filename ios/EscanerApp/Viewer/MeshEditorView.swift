import EscanerCore
import SceneKit
import SwiftUI
import simd

/// Quitar lo que sobra, a pantalla completa. Lo marcado se ve en naranja antes de borrarlo, y todo se puede deshacer (core/include/limpieza.h).
struct MeshEditorView: View {
    enum Tool: Equatable { case look, touch, lasso }
    /// Al pulsar «Listo», si ha cambiado algo.
    /// La segunda malla es la misma sin quitarle el ruido: con las dos, el modelo con fotos se mueve igual.
    let done: (ScanMesh, ScanMesh) -> Void
    /// Cerca de donde se escaneaba: lo que hay alrededor es lo importante.
    let focus: SIMD3<Float>?
    @State private var mesh: ScanMesh
    @State private var rough: ScanMesh
    @State private var marks: [UInt8]
    @State private var marked = 0
    @State private var tool = Tool.look
    @State private var history: [(mesh: ScanMesh, rough: ScanMesh)] = []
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

    init(mesh: ScanMesh, focus: SIMD3<Float>?, startTouch: SIMD3<Float>? = nil, done: @escaping (ScanMesh, ScanMesh) -> Void) {
        self.done = done
        self.focus = focus
        self.startTouch = startTouch
        _mesh = State(initialValue: mesh)
        _rough = State(initialValue: mesh)
        _marks = State(initialValue: [UInt8](repeating: 0, count: mesh.triangleCount))
    }

    var body: some View {
        FullScreenViewer(title: "Editar", chrome: $chrome, handlesTaps: true) {
            EditorScene(mesh: mesh, marks: marks, stamp: marked &+ earlier.count &* 1_000_003, tool: tool, touch: touch, lasso: lasso) { chrome.toggle() }.id(ObjectIdentifier(mesh))
        } left: {
            toolButton(.look, "Mover", "hand.draw")
            toolButton(.touch, "Tocar", "hand.tap")
            toolButton(.lasso, "Rodear", "lasso")
        } right: {
            Button { suggest() } label: { SideLabel("Sobrantes", "wand.and.stars") }.accessibilityHint("Propone motas, trozos sueltos y lo que se ha visto por un hueco")
            Button { clean() } label: { SideLabel("Limpiar", "sparkles") }.accessibilityHint("Alisa el ruido de la superficie sin redondear los cantos")
            if marked > 0 { Button { remove() } label: { SideLabel("Borrar", "trash", selected: true) } }
            if !history.isEmpty || !earlier.isEmpty { Button { undo() } label: { SideLabel("Deshacer", "arrow.uturn.backward") } }
        } bottom: { bottomBar }
        .buttonStyle(.plain)
        .disabled(!working.isEmpty)
        .navigationBarBackButtonHidden(!history.isEmpty)
        .toolbar {
            if !history.isEmpty {
                ToolbarItem(placement: .cancellationAction) { Button("Cancelar") { leaving = true } }
                ToolbarItem(placement: .confirmationAction) { Button("Listo") { done(mesh, rough); dismiss() } }
            }
        }
        .confirmationDialog("¿Descartar los cambios?", isPresented: $leaving, titleVisibility: .visible) { Button("Descartar", role: .destructive) { dismiss() } }
        .onChange(of: tool) { touched = nil }
        .task {
            guard let startTouch, touched == nil, history.isEmpty else { return }
            tool = .touch
            try? await Task.sleep(for: .seconds(1))
            touch(startTouch)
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
        if marked > 0 { return "En naranja, lo que se borrará (\(marked * 200 < mesh.triangleCount ? "menos del 1" : String(100 * marked / max(mesh.triangleCount, 1))) % de la malla)." + (tool == .touch ? " Con el deslizador coges más o menos." : "") }
        switch tool {
        case .look: return "Pulsa «Sobrantes» para que la app busque lo que se coló, o elige «Tocar» o «Rodear»."
        case .touch: return "Toca el trozo que quieras quitar."
        case .lasso: return "Rodea con el dedo lo que quieras quitar."
        }
    }

    // MARK: - Marcas

    private func setMarks(_ m: [UInt8]) { (marks, marked) = (m, m.reduce(0) { $0 + Int($1) }) }
    private func save() {
        earlier.append(marks)
        if earlier.count > 20 { earlier.removeFirst() }
    }

    private func touch(_ p: SIMD3<Float>) {
        note = ""
        save()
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
        let current = mesh, now = marks, near = focus.map { [$0.x, $0.y, $0.z] }
        run("Buscando lo que sobra…") { () -> ([UInt8], String) in
            var piece = [UInt32](repeating: 0, count: current.triangleCount), found = [EscSobra](repeating: EscSobra(), count: 512)
            let n: Int = if let near { Int(esc_mesh_sobrantes(current.handle, near, &piece, &found, UInt32(found.count))) } else { Int(esc_mesh_sobrantes(current.handle, nil, &piece, &found, UInt32(found.count))) }
            guard n > 0 else { return (now, "No parece que sobre nada.") }
            let chosen = (0..<n).map { found[$0].seguro >= 0.5 }
            var m = now
            for (i, p) in piece.enumerated() where p > 0 && Int(p) <= n && chosen[Int(p) - 1] { m[i] = 1 }
            let far = (0..<n).filter { chosen[$0] && Int(found[$0].motivo) == Int(ESC_SOBRA_LEJOS) }.count, count = chosen.count { $0 }
            return (m, count == 0 ? "Hay \(n) trozos dudosos, pero ninguno claro: tócalos tú si sobran."
                : "Marcados \(count) trozos" + (far > 0 ? ", \(far) vistos de lejos o por un hueco" : "") + ". Repásalos y pulsa «Borrar».")
        } then: { m, text in
            save()
            setMarks(m)
            note = text
        }
    }

    // MARK: - Cambios

    private func remove() {
        let (current, base, now) = (mesh, rough, marks)
        run("Borrando…") { () -> (ScanMesh, ScanMesh)? in
            func cut(_ m: ScanMesh) -> ScanMesh? { now.withUnsafeBufferPointer { esc_mesh_quita(m.handle, $0.baseAddress) }.map { ScanMesh(handle: $0) } }
            guard let new = cut(current) else { return nil }
            return (new, current === base ? new : cut(base) ?? new)
        } then: { new in
            guard let new else { note = "No se puede borrar todo."; return }
            replace(new.0, rough: new.1)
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
            replace(new, rough: rough)
            note = String(format: "Superficie alisada: se ha movido %.1f mm, y como mucho %.1f.", info.movido * 1000, info.maximo * 1000)
        }
    }

    private func replace(_ new: ScanMesh, rough base: ScanMesh) {
        history.append((mesh, rough))
        (mesh, rough) = (new, base)
        earlier = []
        touched = nil
        setMarks([UInt8](repeating: 0, count: new.triangleCount))
    }

    private func undo() {
        note = ""
        touched = nil
        if let m = earlier.popLast() { setMarks(m); return }
        guard let old = history.popLast() else { return }
        (mesh, rough) = old
        setMarks([UInt8](repeating: 0, count: old.mesh.triangleCount))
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
    let tool: MeshEditorView.Tool
    let touch: (SIMD3<Float>) -> Void
    let lasso: ([SIMD2<Float>], simd_float4x4) -> Void
    let tapped: () -> Void

    func makeCoordinator() -> Coordinator { Coordinator() }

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
        let c = context.coordinator
        c.base = node.geometry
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
        (c.tool, c.touch, c.lasso, c.tapped) = (tool, touch, lasso, tapped)
        // Al rodear, el dedo dibuja en vez de girar.
        view.allowsCameraControl = tool != .lasso
        c.drawing?.isEnabled = tool == .lasso
        guard c.stamp != stamp else { return }
        c.stamp = stamp
        c.orange?.removeFromParentNode()
        c.orange = nil
        guard let base = c.base else { return }
        let all = mesh.indices
        var chosen: [UInt32] = []
        for (t, m) in marks.enumerated() where m != 0 && t * 3 + 2 < all.count { chosen += [all[t * 3], all[t * 3 + 1], all[t * 3 + 2]] }
        guard !chosen.isEmpty else { return }
        let g = SCNGeometry(sources: base.sources(for: .vertex), elements: [SCNGeometryElement(indices: chosen, primitiveType: .triangles)])
        let m = SCNMaterial()
        m.lightingModel = .constant
        m.diffuse.contents = UIColor.systemOrange
        m.isDoubleSided = true
        m.transparency = 0.8
        g.materials = [m]
        let n = SCNNode(geometry: g)
        // Encima de la malla, que ocupa el mismo sitio.
        m.readsFromDepthBuffer = true
        n.renderingOrder = 5
        view.scene?.rootNode.addChildNode(n)
        c.orange = n
    }

    @MainActor final class Coordinator: NSObject {
        var tool = MeshEditorView.Tool.look
        var touch: (SIMD3<Float>) -> Void = { _ in }
        var lasso: ([SIMD2<Float>], simd_float4x4) -> Void = { _, _ in }
        var tapped: () -> Void = {}
        var stamp = 0
        var base: SCNGeometry?
        var orange: SCNNode?
        weak var drawing: UIPanGestureRecognizer?
        let line = CAShapeLayer()
        private var points: [CGPoint] = []

        @objc func tap(_ g: UITapGestureRecognizer) {
            guard let view = g.view as? SCNView else { return }
            guard tool == .touch else { tapped(); return }
            let hits = view.hitTest(g.location(in: view), options: [.searchMode: SCNHitTestSearchMode.all.rawValue, .backFaceCulling: false])
            if let hit = hits.first(where: { $0.node.name == "mesh" }) { touch(hit.simdWorldCoordinates) } else { tapped() }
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
