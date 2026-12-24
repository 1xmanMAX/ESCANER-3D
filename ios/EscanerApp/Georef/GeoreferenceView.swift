import SceneKit
import SwiftUI
import simd

/// Malla con toque para marcar puntos de control. La malla está en coordenadas del mundo ARKit,
/// así que el punto tocado (hitTest) es directamente la posición local del GCP.
struct PointPickerView: UIViewRepresentable {
    let mesh: ScanMesh
    let points: [ControlPoint]
    var onPick: (SIMD3<Double>) -> Void

    func makeCoordinator() -> Coordinator { Coordinator(onPick: onPick) }

    func makeUIView(context: Context) -> SCNView {
        let view = SCNView()
        view.scene = SCNScene()
        view.allowsCameraControl = true
        view.autoenablesDefaultLighting = true
        view.backgroundColor = .systemBackground
        let meshNode = SCNNode(geometry: MeshViewer.geometry(mesh))
        meshNode.name = "mesh"
        view.scene?.rootNode.addChildNode(meshNode)
        view.scene?.rootNode.addChildNode(context.coordinator.markers)
        view.addGestureRecognizer(UITapGestureRecognizer(target: context.coordinator, action: #selector(Coordinator.tap(_:))))
        return view
    }

    func updateUIView(_ view: SCNView, context: Context) {
        context.coordinator.onPick = onPick
        let root = context.coordinator.markers
        root.childNodes.forEach { $0.removeFromParentNode() }
        for p in points {
            guard let l = p.local else { continue }
            let s = SCNSphere(radius: 0.015)
            s.firstMaterial?.diffuse.contents = p.role == .control ? UIColor.systemRed : UIColor.systemBlue
            s.firstMaterial?.readsFromDepthBuffer = false // visible a través de la malla
            let n = SCNNode(geometry: s)
            n.position = SCNVector3(Float(l.x), Float(l.y), Float(l.z))
            n.renderingOrder = 10
            let label = SCNText(string: p.name, extrusionDepth: 0)
            label.font = .systemFont(ofSize: 0.6)
            let ln = SCNNode(geometry: label)
            ln.scale = SCNVector3(0.05, 0.05, 0.05)
            ln.position = SCNVector3(0.02, 0.02, 0)
            ln.constraints = [SCNBillboardConstraint()]
            n.addChildNode(ln)
            root.addChildNode(n)
        }
    }

    final class Coordinator: NSObject {
        var onPick: (SIMD3<Double>) -> Void
        let markers = SCNNode()
        init(onPick: @escaping (SIMD3<Double>) -> Void) { self.onPick = onPick }

        @objc func tap(_ g: UITapGestureRecognizer) {
            guard let view = g.view as? SCNView else { return }
            let hits = view.hitTest(g.location(in: view), options: [.searchMode: SCNHitTestSearchMode.closest.rawValue])
            guard let hit = hits.first(where: { $0.node.name == "mesh" }) else { return }
            let w = hit.worldCoordinates
            onPick(SIMD3(Double(w.x), Double(w.y), Double(w.z)))
        }
    }
}

struct GeoreferenceView: View {
    @State private var mesh: ScanMesh
    @State private var meshVersion = 0
    @State private var adjusting = false
    let folder: URL
    let project: ProjectController?
    private let markers: [(marker: FoundMarker, section: ProjectSection?)]
    @State private var store: GeorefStore
    @State private var selected: UUID?
    @State private var result: GeorefResult?
    @State private var error: String?
    @State private var importText = ""
    @State private var importFormat = Georeferencer.CoordinateFormat.projected
    @State private var importETRS89 = true
    @State private var importError: String?
    @State private var showImport = false
    @State private var exported: [URL] = []

    init(mesh: ScanMesh, folder: URL, project: ProjectController? = nil) {
        _mesh = State(initialValue: mesh)
        self.folder = folder
        self.project = project
        var s = GeorefStore.load(folder)
        if let project { s.points = project.relocated(s.points) }
        markers = project?.markers() ?? FoundMarker.load(folder).map { ($0, nil) }
        s.points.merge(markers: markers)
        _store = State(initialValue: s)
    }

    var body: some View {
        VStack(spacing: 0) {
            PointPickerView(mesh: mesh, points: store.points) { local in
                if let id = selected, let i = store.points.firstIndex(where: { $0.id == id }) {
                    store.points[i].local = local
                    store.points[i].section = nil // se vuelve a asignar al ajustar
                    store.points[i].sectionLocal = nil
                    store.points[i].sigma = nil
                } else {
                    store.points.append(ControlPoint(name: "P\(store.points.count + 1)", local: local))
                    selected = store.points.last?.id
                }
                changed()
            }
            .id(meshVersion)
            .overlay(alignment: .top) {
                Text(selectedName.map { "Toca la malla para situar \($0)" } ?? "Toca la malla para añadir un punto")
                    .font(.caption).padding(6).background(.thinMaterial, in: Capsule()).padding(8)
            }
            Form {
                pointsSection
                solveSection
                if let r = result { resultSections(r) }
            }
            .frame(maxHeight: 420)
        }
        .navigationTitle("Georreferenciar")
        .toolbar { Button("Importar coordenadas") { showImport = true } }
        .sheet(isPresented: $showImport) { importSheet }
        .onDisappear { store.save(folder) }
    }

    private var selectedName: String? { store.points.first { $0.id == selected }?.name }

    private var pointsSection: some View {
        Section {
            ForEach($store.points) { $p in
                VStack(alignment: .leading, spacing: 6) {
                    HStack {
                        TextField("Nombre", text: $p.name).font(.headline)
                        Spacer()
                        Image(systemName: p.local == nil ? "mappin.slash" : "mappin.and.ellipse")
                            .foregroundStyle(p.local == nil ? .orange : .green)
                        if let r = result?.residuals[p.id] {
                            Text(String(format: "%.1f cm", simd_length(r.loo ?? r.residual) * 100))
                                .font(.caption.monospacedDigit())
                                .foregroundStyle(r.suspect ? .red : .secondary)
                        }
                    }
                    HStack {
                        coordField("E", $p.east)
                        coordField("N", $p.north)
                        coordField("H", $p.height)
                    }
                    Picker("Rol", selection: $p.role) {
                        ForEach(ControlPoint.Role.allCases, id: \.self) { Text($0.label).tag($0) }
                    }
                    .pickerStyle(.segmented)
                }
                .padding(.vertical, 2)
                .listRowBackground(selected == p.id ? Color.accentColor.opacity(0.12) : nil)
                .contentShape(Rectangle())
                .onTapGesture { selected = (selected == p.id) ? nil : p.id }
            }
            .onDelete { store.points.remove(atOffsets: $0); changed() }
        } header: {
            Text("Puntos (\(store.points.count))")
        } footer: {
            Text("Selecciona un punto y toca la malla para situarlo. Los marcadores AprilTag vistos al escanear se sitúan solos (nombre = su número). Los de comprobación no entran en el ajuste: miden la precisión real.")
        }
    }

    private func coordField(_ label: String, _ v: Binding<Double?>) -> some View {
        TextField(label, value: v, format: .number.precision(.fractionLength(0...4)).grouping(.never))
            .keyboardType(.numbersAndPunctuation)
            .font(.caption.monospacedDigit())
            .textFieldStyle(.roundedBorder)
            .onSubmit(changed)
    }

    private var solveSection: some View {
        Section("Ajuste") {
            Picker("Modelo", selection: $store.model) {
                ForEach(GeoModel.allCases) { Text($0.label).tag($0) }
            }
            Group {
                LabeledContent("EPSG horizontal (p. ej. 25830)") {
                    TextField("0", value: $store.epsgHorizontal, format: .number.grouping(.never)).multilineTextAlignment(.trailing)
                }
                LabeledContent("EPSG vertical (0 = ninguno)") {
                    TextField("0", value: $store.epsgVertical, format: .number.grouping(.never)).multilineTextAlignment(.trailing)
                }
            }
            .keyboardType(.numberPad)
            Button("Calcular", action: changed)
            if let error { Text(error).foregroundStyle(.red).font(.callout) }
        }
    }

    @ViewBuilder private func resultSections(_ r: GeorefResult) -> some View {
        Section("Precisión") {
            LabeledContent("Modelo", value: r.modelLabel)
            LabeledContent("Escala", value: String(format: "%+.1f ppm", r.scalePPM))
            accuracyRow("Comprobación (real)", r.check)
            accuracyRow("Control, validación cruzada", r.controlLOO)
            accuracyRow("Control, ajuste (optimista)", r.control)
            if r.residuals.values.contains(where: \.suspect) {
                Label("Hay puntos sospechosos (en rojo): revisa sus coordenadas o su posición en la malla.",
                      systemImage: "exclamationmark.triangle").foregroundStyle(.red)
            }
        }
        if let project {
            Section {
                Button {
                    adjusting = true
                    Task {
                        let (points, merged) = await project.adjust(points: store.points, model: store.model)
                        store.points = points
                        if let merged { mesh = merged; meshVersion += 1 }
                        adjusting = false
                        changed()
                    }
                } label: {
                    HStack {
                        Text("Repartir la corrección entre las secciones")
                        if adjusting { Spacer(); ProgressView() }
                    }
                }
                .disabled(adjusting || r.control.count < 3)
            } footer: {
                Text("Mueve cada sección (no solo el conjunto) para encajar en los puntos de control: corrige la deriva acumulada. Compara después el error de comprobación.")
            }
        }
        Section("Exportar") {
            Button("Nube LAS georreferenciada + informe CSV") { export(r) }
            ForEach(exported, id: \.self) { ShareLink("Compartir \($0.lastPathComponent)", item: $0) }
        }
    }

    private func accuracyRow(_ title: String, _ a: Accuracy) -> some View {
        LabeledContent(title) {
            if a.count == 0 {
                Text("—")
            } else {
                Text(String(format: "H %.1f · V %.1f · 3D %.1f cm (n=%d)", a.h * 100, a.u * 100, a.d3 * 100, a.count))
                    .font(.caption.monospacedDigit())
            }
        }
    }

    private var importSheet: some View {
        NavigationStack {
            Form {
                Section {
                    Picker("Formato", selection: $importFormat) {
                        ForEach(Georeferencer.CoordinateFormat.allCases) { Text($0.label).tag($0) }
                    }
                    if importFormat == .geographic {
                        Picker("Datum de las coordenadas", selection: $importETRS89) {
                            Text("ETRS89 (Europa: RTK, IGN)").tag(true)
                            Text("WGS 84 (GPS)").tag(false)
                        }
                    }
                } footer: {
                    if importFormat == .geographic {
                        Text("Se convierten a UTM. Grados decimales con punto (40.41682, -3.70379); la longitud oeste es negativa. La altura H se deja como la escribas: elipsoidal u ortométrica, pero la misma en todos los puntos. El GPS del móvil falla varios metros: usa un receptor RTK o puntos de un levantamiento.")
                    }
                }
                Section {
                    TextEditor(text: $importText).font(.body.monospaced()).frame(minHeight: 200)
                    if let importError { Text(importError).foregroundStyle(.red) }
                } footer: {
                    Text("Una línea por punto: nombre y tres números. Los nombres existentes se actualizan; los nuevos se añaden y luego se sitúan en la malla.")
                }
            }
            .navigationTitle("Importar coordenadas")
            .toolbar {
                Button("Importar") {
                    let imported: (points: [(String, Double, Double, Double)], epsg: Int?)
                    do { imported = try Georeferencer.parse(importText, format: importFormat, etrs89: importETRS89) } catch {
                        importError = error.localizedDescription
                        return
                    }
                    importError = nil
                    if let epsg = imported.epsg { store.epsgHorizontal = epsg }
                    for (name, e, n, h) in imported.points {
                        if let i = store.points.firstIndex(where: { $0.name == name }) {
                            store.points[i].east = e; store.points[i].north = n; store.points[i].height = h
                        } else {
                            store.points.append(ControlPoint(name: name, east: e, north: n, height: h))
                        }
                    }
                    store.points.merge(markers: markers)
                    showImport = false
                    changed()
                }
            }
        }
    }

    private func changed() {
        store.save(folder)
        do {
            result = try Georeferencer.solve(store.points, model: store.model)
            error = nil
        } catch {
            result = nil
            self.error = error.localizedDescription
        }
    }

    private func export(_ r: GeorefResult) {
        let las = folder.appending(path: "nube_georreferenciada.las")
        let csv = folder.appending(path: "informe_gcp.csv")
        do {
            try mesh.exportLAS(to: las, transform: r.transform, epsgHorizontal: store.epsgHorizontal, epsgVertical: store.epsgVertical)
            try Georeferencer.reportCSV(store.points, r).write(to: csv, atomically: true, encoding: .utf8)
            exported = [las, csv]
        } catch {
            self.error = "No se pudo exportar: \(error.localizedDescription)"
        }
    }
}
