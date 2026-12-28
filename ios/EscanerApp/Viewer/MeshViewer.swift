import EscanerCore
import SceneKit
import SwiftUI

/// Visor 3D de la malla de Rust con SceneKit (Metal por debajo).
struct MeshViewer: UIViewRepresentable {
    let mesh: ScanMesh
    var points = false

    func makeUIView(context: Context) -> SCNView {
        let view = SCNView()
        view.scene = SCNScene()
        view.allowsCameraControl = true
        view.autoenablesDefaultLighting = true
        view.backgroundColor = .systemBackground
        view.antialiasingMode = .multisampling4X
        let node = SCNNode(geometry: Self.geometry(mesh, points: points))
        view.scene?.rootNode.addChildNode(node)
        return view
    }

    func updateUIView(_ uiView: SCNView, context: Context) {}

    static func geometry(_ m: ScanMesh, points: Bool = false) -> SCNGeometry {
        let n = m.vertexCount
        let pos = SCNGeometrySource(data: Data(buffer: m.positions), semantic: .vertex, vectorCount: n,
            usesFloatComponents: true, componentsPerVector: 3, bytesPerComponent: 4, dataOffset: 0, dataStride: 12)
        let nrm = SCNGeometrySource(data: Data(buffer: m.normals), semantic: .normal, vectorCount: n,
            usesFloatComponents: true, componentsPerVector: 3, bytesPerComponent: 4, dataOffset: 0, dataStride: 12)
        // SceneKit no normaliza los colores de 8 bits (salen saturados) y los espera en espacio lineal.
        let linear = (0..<256).map { v -> Float in
            let c = Float(v) / 255
            return c <= 0.04045 ? c / 12.92 : pow((c + 0.055) / 1.055, 2.4)
        }
        let rgb = m.colors.map { linear[Int($0)] }
        let col = SCNGeometrySource(data: rgb.withUnsafeBufferPointer { Data(buffer: $0) }, semantic: .color, vectorCount: n,
            usesFloatComponents: true, componentsPerVector: 3, bytesPerComponent: 4, dataOffset: 0, dataStride: 12)
        let el: SCNGeometryElement
        if points {
            el = SCNGeometryElement(data: (0..<UInt32(n)).map { $0 }.withUnsafeBufferPointer { Data(buffer: $0) },
                                    primitiveType: .point, primitiveCount: n, bytesPerIndex: 4)
            el.pointSize = 6
            el.minimumPointScreenSpaceRadius = 1.5
            el.maximumPointScreenSpaceRadius = 6
        } else {
            el = SCNGeometryElement(data: Data(buffer: m.indices), primitiveType: .triangles, primitiveCount: m.triangleCount, bytesPerIndex: 4)
        }
        let g = SCNGeometry(sources: [pos, nrm, col], elements: [el])
        let mat = SCNMaterial()
        mat.lightingModel = points ? .constant : .physicallyBased
        mat.roughness.contents = 0.8
        mat.isDoubleSided = true
        g.materials = [mat]
        return g
    }
}

struct MeshResultView: View {
    let result: ScanResult
    /// Solo al ver un proyecto completo: permite repartir la corrección de los puntos de control.
    var project: ProjectController?
    /// Recién escaneado: la mejora empieza sola. Al abrirlo desde la biblioteca, no.
    let isNew: Bool
    @State private var mesh: ScanMesh
    @State private var version = 0
    @State private var exported: [URL] = []
    private enum Look: Hashable { case photos, mesh, points }
    @State private var look = Look.mesh
    @State private var texture = PhotoTexture()
    /// Versión aplanada y simplificada de `mesh`: la que se enseña y se exporta si está activada.
    @State private var light: ScanMesh?
    /// Versión de la malla para la que se hizo (o se está haciendo) la textura.
    @State private var texturedVersion = -1
    @State private var folderSize = "…"
    @State private var sharing = false
    @State private var refiner = ShapeRefiner()
    @State private var elements = ElementCorrector()
    /// La malla de antes de mejorar, para volver atrás.
    @State private var beforeRefining: ScanMesh?
    @State private var improving = false
    /// Se ha pedido parar la mejora.
    @State private var stopped = false
    /// La mejora automática ya ha empezado una vez.
    @State private var autoTried = false
    /// Qué parte de la barra ocupa el paso en curso.
    @State private var stepRange = 0.0...1.0
    @State private var outcome = ""
    /// Se ha salido de la pantalla: lo que acabe después no se guarda.
    @State private var gone = false
    @State private var showReport = false
    @State private var showOptions = false
    @State private var finalizing = false
    /// Versión de la malla a la que corresponde el modelo con fotos guardado, cuando ya no hay fotos con las que rehacerlo.
    @State private var trimmed = 0
    /// Lo hecho en «Editar» desde que se abrió, para repetirlo en ese modelo.
    @State private var edits: [MeshEdit] = []
    @State private var finalProblem = ""
    @State private var savings = 0
    @State private var chrome = true
    private enum Destination: Hashable { case tools, editor, splat, scene, georeference }
    @State private var destination: Destination?

    init(result: ScanResult, project: ProjectController? = nil, isNew: Bool = false) {
        self.result = result
        self.project = project
        self.isNew = isNew
        _mesh = State(initialValue: result.mesh)
    }

    var body: some View {
        FullScreenViewer(title: ScanFolder(url: result.folder).name ?? "Resultado", chrome: $chrome) {
            if look == .photos, case .ready(let url) = texture.state {
                TexturedViewer(url: url).id(version)
            } else if look == .photos, let url = appleModel {
                TexturedViewer(url: url).id(trimmed)
            } else {
                MeshViewer(mesh: look == .mesh ? output : mesh, points: look == .points).id("\(version)-\(look)-\(light == nil)")
            }
        } left: {
            if hasPhotos { lookButton(.photos, "Fotos", "photo") }
            lookButton(.mesh, "Forma", "cube")
            lookButton(.points, "Puntos", "circle.grid.3x3")
            if ScanFolder(url: result.folder).splat != nil {
                Button { destination = .scene } label: { SideLabel("Escena", "sparkles") }.disabled(improving)
            }
        } right: {
            shareButton
            Button { destination = .editor } label: { SideLabel("Editar", "wand.and.rays") }.disabled(improving).accessibilityHint("Quitar lo que sobra")
            Button { destination = .tools } label: { SideLabel("Medir", "ruler") }.disabled(improving)
            if hasDataset, !improving, !bestSteps.isEmpty, canRefit || !ScanFolder(url: result.folder).improved {
                Button { improve(bestSteps) } label: { SideLabel("Mejorar", "wand.and.stars") }
            }
            Button { showReport = true } label: { SideLabel("Informe", "checklist", badge: ScanReport.load(result.folder)?.problems.count ?? 0) }
            Button { showOptions = true } label: { SideLabel("Más", "ellipsis") }
        } bottom: {
            statusBar
        }
        .buttonStyle(.plain)
        .navigationDestination(item: $destination) { d in
            switch d {
            case .tools: Lazy { MeshToolsView(mesh: $mesh, version: $version, folder: result.folder, resized: { k, old, new in
                edits.append(MeshEdit(kind: .scale(k), before: old, after: new))
                beforeRefining = nil // era del otro tamaño
            }) }
            case .editor: Lazy { MeshEditorView(mesh: mesh, focus: FinalVersion.focus(result.folder), object: ScanFolder(url: result.folder).isObject) { new, steps in
                edits += steps
                replace(new)
            } }
            case .splat: Lazy { SplatTrainView(scanFolder: result.folder) }
            case .scene: if let s = ScanFolder(url: result.folder).splat { Lazy { SplatViewerScreen(url: s) } }
            case .georeference: Lazy { GeoreferenceView(mesh: mesh, folder: result.folder, project: project) }
            }
        }
        .sheet(isPresented: $showOptions) {
            NavigationStack {
                List {
                    if hasDataset, !improving { qualitySection }
                    Section("Avanzado") { advancedRows }
                    Section("Otros formatos") { formatRows }
                    if case .ready = texture.state, texturedVersion == version, !improving, project == nil { finalSection }
                }
                .navigationTitle("Más opciones")
                .navigationBarTitleDisplayMode(.inline)
                .toolbar { ToolbarItem(placement: .confirmationAction) { Button("Cerrar") { showOptions = false } } }
            }
            .presentationDetents([.medium, .large])
        }
        .sheet(isPresented: $showReport) {
            // Encima, sin salir de aquí: así la mejora sigue mientras se lee.
            NavigationStack {
                ScanReportView(folder: result.folder)
                    .toolbar { ToolbarItem(placement: .confirmationAction) { Button("Cerrar") { showReport = false } } }
            }
        }
        .task(id: version) {
            guard !improving else { return }
            exported = [] // eran de la malla de antes
            look = look == .photos ? .mesh : look
            if texturedVersion != version { light = nil }
            if isNew, !autoTried, project == nil, hasDataset, !ScanFolder(url: result.folder).improved, !bestSteps.isEmpty {
                autoTried = true
                improve(bestSteps, rest: true) // las fotos se ponen al acabar: a la vez no cabrían en memoria
            } else {
                await dress()
            }
        }
        .onAppear { gone = false }
        .onDisappear {
            // Al entrenar o medir, que no compitan por la memoria; las fotos se reanudan al volver.
            gone = true
            stopImproving()
            // Poner las fotos se hace una sola vez: sigue mientras se mide o se vuelve a la biblioteca. Entrenar una escena sí necesita la memoria.
            if destination == .splat || project != nil { texture.cancel() }
            if destination == nil { try? FileManager.default.removeItem(at: result.folder.appending(path: "modelo_antes.esc3d")) }
            UIApplication.shared.isIdleTimerDisabled = false
        }
        .onChange(of: texture.state) {
            // Con la pantalla bloqueada, iOS para el trabajo.
            if case .running = texture.state { UIApplication.shared.isIdleTimerDisabled = !gone } else if !improving { UIApplication.shared.isIdleTimerDisabled = false }
            switch texture.state {
            case .ready:
                look = .photos
            default: break
            }
        }
    }

    /// Con fotos es como se aprecia el detalle: se hace solo. Tras cambiar la malla hay que repetirlo.
    private func dress() async {
        if version != trimmed, !hasDataset, let model = ScanFolder(url: result.folder).photoModel, model.pathExtension == CompactModel.fileExtension {
            // Si se ha vuelto atrás, solo hasta ahí; si se ha recortado con «Medir», un corte más.
            if let i = edits.lastIndex(where: { $0.after === mesh }) { edits.removeSubrange((i + 1)...) } else if mesh === result.mesh { edits = [] } else { edits.append(MeshEdit(kind: .cut, before: mesh, after: mesh)) }
            let (v, original, steps) = (version, result.folder.appending(path: "modelo_antes.esc3d"), edits)
            let ok = await Task.detached { () -> Bool in
                // Siempre desde el modelo entero: así «Deshacer» también lo recupera.
                if !FileManager.default.fileExists(atPath: original.path) { try? FileManager.default.copyItem(at: model, to: original) }
                return MeshEdit.replay(steps, from: original, to: model)
            }.value
            if ok { trimmed = v } else { outcome = "No se ha podido recortar el modelo con fotos: se queda el de antes." }
            drawThumbnail()
        }
        ScanRecording.tidy(result.folder) // la mejora ya la ha usado
        if appleModel != nil { look = .photos }
        if case .ready = texture.state, texturedVersion == version { look = .photos; return }
        if case .running = texture.state, texturedVersion == version {
            // Se vuelve de medir: sigue con la misma.
        } else {
            // Al abrir: puede seguir en marcha de antes, o estar ya hecho.
            if version == 0, texturedVersion == -1, project == nil, hasDataset {
                if let live = PhotoTexture.running(result.folder) { (texture, texturedVersion) = (live, 0) } else if texture.reuse(result.folder) { texturedVersion = 0 }
            }
            // Parada: se entrenó una escena o se abrió la cámara.
            if texturedVersion != version || texture.state == .idle {
                texture.cancel() // la que estuviera a medias era de la malla sin editar
                if hasDataset { texturedVersion = version; texture.start(mesh: mesh, folder: result.folder, final: isNew && project == nil) }
            } else if case .ready = texture.state { look = .photos }
        }
        folderSize = await Task.detached { [folder = result.folder] in ScanStorage.sizeText(folder) }.value
        if ScanSettings.shared.lightModels {
            let (m, f) = (mesh, ScanFolder(url: result.folder))
            light = await Task.detached { m.lightened(textured: false, object: f.isObject, elementsFixed: f.elementsFixed) }.value
        }
    }

    private var output: ScanMesh { light ?? mesh }
    private var hasDataset: Bool { ScanFolder(url: result.folder).hasDataset }

    /// Fotogrametría sin poses propias: el color es el que trae el modelo de Apple, mientras no se edite la malla.
    private var appleModel: URL? {
        let f = ScanFolder(url: result.folder)
        guard !f.hasDataset else { return nil }
        // Con las fotos ya borradas, a cada cambio de la malla se recorta el modelo que quedó.
        if let m = f.photoModel, m.pathExtension == CompactModel.fileExtension { return version == trimmed ? m : nil }
        return version == 0 ? f.photoModel ?? f.usdz : nil
    }

    /// Para la biblioteca.
    private func drawThumbnail() {
        let (m, folder) = (mesh, result.folder)
        Task.detached(priority: .utility) { autoreleasepool { _ = Thumbnail.make(folder, mesh: m) } }
    }

    /// Quedarse solo con el resultado.
    private var finalSection: some View {
        Section {
            Button { finalizing = true } label: { Label("Guardar solo la versión final", systemImage: "archivebox") }
                .task { savings = await Task.detached { [folder = result.folder] in FinalVersion.savings(folder) }.value }
            if !finalProblem.isEmpty { Text(finalProblem).font(.caption).foregroundStyle(.red) }
        } footer: { if savings > 0 { Text("Libera \(ByteCountFormatter.string(fromByteCount: Int64(savings), countStyle: .file)).") } }
        .confirmationDialog("¿Guardar solo la versión final?", isPresented: $finalizing, titleVisibility: .visible) {
            Button("Borrar lo demás", role: .destructive) { keepFinal() }
        } message: { Text("Podrás verlo, medirlo y compartirlo igual. No podrás volver a mejorarlo, añadirle datos ni crear una escena con sus fotos.") }
    }

    private func keepFinal() {
        let (full, small, folder) = (mesh, output, result.folder)
        FinalVersion.unschedule(folder)
        Task {
            let problem = await Task.detached { FinalVersion.keepOnly(folder, full: full, light: small) }.value
            finalProblem = problem ?? ""
            guard problem == nil else { return }
            ScanReport.note(folder, "Guardada solo la versión final")
            showOptions = false
            // Lo que se ve ya sale del archivo final.
            (version, light, look) = (0, nil, .photos)
            mesh = small
        }
    }

    // MARK: - Botones

    private var title: String { ScanFolder(url: result.folder).name ?? "Escaneo 3D" }
    private var hasPhotos: Bool { if case .ready = texture.state { return true } else { return appleModel != nil } }

    private func lookButton(_ l: Look, _ text: String, _ symbol: String) -> some View {
        Button { look = l } label: { SideLabel(text, symbol, selected: look == l) }
    }

    @ViewBuilder private var shareButton: some View {
        if case .ready(let url) = texture.state {
            ShareModel(url: url, title: title, side: true)
        } else if let url = appleModel {
            ShareModel(url: url, title: title, side: true)
        } else if !hasDataset {
            ShareLink(item: SharedWeb(source: .mesh(output), title: title), preview: SharePreview(title)) { SideLabel("Compartir", "square.and.arrow.up") }
        }
    }

    /// Lo que se está haciendo ahora. No se esconde con los botones.
    @ViewBuilder private var statusBar: some View {
        if improving {
            WorkBar(title: "Mejorando la calidad…", detail: stage, value: improvement, stopping: stopped) { stopImproving() }
        } else if case .running(let v) = texture.state {
            WorkBar(title: "Poniendo las fotos sobre el modelo…", value: v)
        } else if case .failed(let message) = texture.state {
            HStack {
                Text("No se pudieron poner las fotos: \(message)").font(.caption).foregroundStyle(.red)
                Button("Reintentar") { texture.start(mesh: mesh, folder: result.folder, final: isNew && project == nil) }.buttonStyle(.bordered)
            }
            .padding(12)
            .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 16))
        } else if !outcome.isEmpty, chrome {
            Text(outcome).font(.footnote).multilineTextAlignment(.center).padding(10).background(.regularMaterial, in: RoundedRectangle(cornerRadius: 14))
        }
    }

    /// Cierra las opciones y abre otra pantalla: así, al entrar en ella se suelta la memoria de esta.
    private func open(_ d: Destination) {
        showOptions = false
        destination = d
    }

    @ViewBuilder private var qualitySection: some View {
        let improved = ScanFolder(url: result.folder).improved
        if !outcome.isEmpty || improved || !bestSteps.isEmpty {
            Section {
                if !outcome.isEmpty { Text(outcome).font(.callout) }
                if beforeRefining != nil || improved {
                    Button { showOptions = false; revert() } label: { Label("Volver a la forma anterior", systemImage: "arrow.uturn.backward") }
                }
                if !improved, !bestSteps.isEmpty {
                    Button { improve(bestSteps) } label: { Label("Mejorar la calidad", systemImage: "wand.and.stars") }
    Text(ScanFolder(url: result.folder).isObject ? "Corrige la posición de lo escaneado y afina la forma con las fotos. Se puede deshacer." : "Corrige la posición de lo escaneado. Se puede deshacer.").font(.caption).foregroundStyle(.secondary)
                }
            }
        }
    }

    @ViewBuilder private var advancedRows: some View {
        if hasDataset {
            Group {
                engineRows
                Button { open(.splat) } label: { Label("Crear escena con calidad de foto", systemImage: "sparkles") }
                if case .ready = texture.state {
                    Button {
                        showOptions = false
                        look = .mesh
                        texturedVersion = version
                        texture.start(mesh: mesh, folder: result.folder)
                    } label: { Label("Volver a poner las fotos", systemImage: "photo.on.rectangle.angled") }
                }
            }
            .disabled(improving)
        }
        Button { open(.georeference) } label: { Label("Situar con puntos de control", systemImage: "mappin.and.ellipse") }
            .disabled(improving)
        if !refiner.note.isEmpty { Text(refiner.note).font(.caption).foregroundStyle(.secondary) }
        if !elements.note.isEmpty {
            VStack(alignment: .leading, spacing: 3) {
                Text(elements.note)
                ForEach(elements.found) { Text("\($0.name): \($0.text)") }
            }
            .font(.caption).foregroundStyle(.secondary)
        }
    }

    /// Los motores de mejora, de uno en uno.
    @ViewBuilder private var engineRows: some View {
        let ai = ScanSettings.shared.improveWithAI && ScanFolder(url: result.folder).isObject && DepthEnhancer.kind(voxelSize: 0.005) != nil
        let objects = ElementCorrector.modelURL != nil
        if ScanFolder(url: result.folder).improved, !bestSteps.isEmpty {
            Button { improve(bestSteps) } label: { Label("Repetir la mejora", systemImage: "arrow.clockwise") }
        }
        Button { improve([.dense]) } label: { Label("Comparar todas las fotos entre sí", systemImage: "camera.metering.matrix") }
        if !ScanFolder(url: result.folder).isObject {
            Text("En una habitación suele dar peor forma que el LiDAR solo, y tarda. Es para objetos.").font(.caption).foregroundStyle(.secondary)
        }
        if ScanSettings.shared.multiview, MultiviewNetwork.best() != nil {
            Button { improve([.multiview]) } label: { Label("Rehacer con la IA multivista", systemImage: "sparkles.rectangle.stack") }
        }
        if ai {
            Button { improve(objects ? [.ai, .elements] : [.ai]) } label: { Label("Volver a medir con IA y fotos", systemImage: "brain") }
        }
        Button { improve([.photos]) } label: { Label("Afinar con las fotos", systemImage: "wand.and.rays") }
        if objects {
            Button { improve([.elements]) } label: { Label("Reconocer objetos y corregirlos", systemImage: "rectangle.3.group") }
        }
    }

    @ViewBuilder private var formatRows: some View {
        Text("\(output.triangleCount) triángulos" + (light == nil ? "" : " (de \(mesh.triangleCount))") + (version > 0 ? " · editada" : "")).font(.caption).foregroundStyle(.secondary)
        if case .ready(let url) = texture.state {
            ShareLink("Con fotos, para iPhone y Mac (USDZ)", item: SharedUSDZ(url: url), preview: SharePreview("Escaneo 3D"))
            ShareLink("Con fotos, para Android o Blender (GLB)", item: SharedGLB(url: url), preview: SharePreview("Escaneo 3D"))
            if !texture.note.isEmpty { Text(texture.note).font(.caption).foregroundStyle(.secondary) }
        }
        Button(action: makeUSDZ) { HStack { Label("Modelo sin fotos (USDZ)", systemImage: "square.and.arrow.up"); if sharing { Spacer(); ProgressView() } } }.disabled(sharing)
        ForEach([ScanMesh.Format.meshOBJ, .meshPLY, .pointsPLY, .gaussianPLY], id: \.rawValue) { f in
            Button(f.label) {
                let url = result.folder.appending(path: "export_\(f.rawValue).\(f.ext)")
                if (try? (f == .meshOBJ || f == .meshPLY ? output : mesh).export(to: url, format: f)) != nil { exported = [url] }
            }
        }
        Button("Nube LAS (coordenadas locales)") {
            let url = result.folder.appending(path: "nube_local.las")
            if (try? mesh.exportLAS(to: url, transform: nil, epsgHorizontal: 0, epsgVertical: 0)) != nil { exported = [url] }
        }
        if let url = exported.first { ShareLink("Compartir \(url.lastPathComponent) (\(ScanStorage.sizeText(url)))", item: url) }
        ShareLink("Todos los datos: fotos, volumen… (\(folderSize))", item: result.folder)
    }

    private func makeUSDZ() {
        sharing = true
        let (m, url) = (output, result.folder.appending(path: "modelo_3d.usdz"))
        Task {
            let ok = await Task.detached { () -> Bool in
                let scene = SCNScene()
                scene.rootNode.addChildNode(SCNNode(geometry: MeshViewer.geometry(m)))
                return scene.write(to: url, options: nil, delegate: nil, progressHandler: nil)
            }.value
            sharing = false
            if ok { exported = [url] }
        }
    }

    // MARK: - Mejora

    private enum Step { case refit, multiview, photos, ai, dense, elements }

    private var canRefit: Bool { ScanRefit.possible(result.folder) }

    /// Lo que mejor resultado da de lo que hay puesto en esta versión.
    private var bestSteps: [Step] {
        // En una habitación manda el LiDAR y las fotos ponen el color: rehacer la forma con ellas dejaba paredes dobles y ruido.
        var steps: [Step] = canRefit ? [.refit] : []
        guard ScanFolder(url: result.folder).isObject else { return steps }
        if ScanSettings.shared.denseEngine { steps.append(.dense) }
        if ScanSettings.shared.fixElements, ElementCorrector.modelURL != nil { steps.append(.elements) }
        return steps
    }

    private var improvement: Double {
        let v = min(1, max(0, refiner.progress ?? elements.progress ?? 0))
        return stepRange.lowerBound + v * (stepRange.upperBound - stepRange.lowerBound)
    }

    private var stage: String { refiner.progress != nil ? refiner.stage : elements.progress != nil ? "Reconociendo los objetos…" : "" }

    private func stopImproving() {
        stopped = true
        refiner.cancel()
        elements.cancel()
    }

    /// Los pasos en orden, cada uno sobre lo que deja el anterior. Si uno no puede, se sigue con lo que haya; si se cancela, se para.
    /// `rest`: esperar un momento a que el escaneo suelte la cámara y la memoria.
    private func improve(_ steps: [Step], rest: Bool = false) {
        guard !improving, !steps.isEmpty else { return }
        showOptions = false
        (improving, stopped, outcome) = (true, false, "")
        stepRange = 0.0...1.0
        let before = mesh
        Task {
            if rest { try? await Task.sleep(for: .seconds(1)) }
            await texture.stop() // comparten las poses de las fotos y la memoria
            if !gone { UIApplication.shared.isIdleTimerDisabled = true }
            var current = before, fixed = ScanFolder(url: result.folder).elementsFixed
            var steps = steps, faces: [EscCara] = [], corrected: ScanMesh?, moved = ""
            // Primero, por dónde se movió el iPhone: todo lo demás parte de ahí.
            if steps.first == .refit {
                steps.removeFirst()
                stepRange = steps.isEmpty ? 0.0...1.0 : 0.0...0.15
                let from = current
                let made = await StepMeter.measure("Corregir la posición", result.folder) { await refiner.refit(from, folder: result.folder) }
                ScanReport.note(result.folder, "Corregir la posición: \(refiner.note.isEmpty ? "cancelado" : refiner.note)")
                if refiner.note.isEmpty { stopped = true }
                if let made { (current, moved, fixed) = (made, refiner.note, false) }
            }
            let base = current, first = stepRange.upperBound < 1 ? stepRange.upperBound : 0
            // Las pantallas se reconocen mejor en lo que midió el LiDAR, y las fotos no miden lo liso y negro: primero se buscan ahí sus caras
            // planas y luego se ponen en la malla de las fotos (cinco de cinco monitores reales planos; al revés, uno).
            if steps == [.dense, .elements] {
                stepRange = first...(first + 0.12)
                let flat = stopped ? nil : await StepMeter.measure("Reconocer objetos", result.folder) { await elements.correct(base, folder: result.folder) }
                if !elements.note.isEmpty { ScanReport.note(result.folder, "Buscar pantallas y tapas: \(elements.note)") }
                if flat != nil, !elements.faces.isEmpty { (faces, steps, corrected) = (elements.faces, [.dense], flat) }
            }
            let start = stepRange.upperBound < 1 ? stepRange.upperBound : 0
            for (i, s) in steps.enumerated() {
                if stopped { break }
                // Reconocer objetos es lo corto.
                stepRange = steps.count == 1 ? start...1.0 : i == 0 ? start...0.85 : 0.85...1.0
                let better: ScanMesh?, note: String, from = current
                if s == .elements {
                    better = await StepMeter.measure("Reconocer objetos", result.folder) { await elements.correct(from, folder: result.folder) }
                    note = elements.note
                    let list = elements.found.map { "\($0.name): \($0.text)" }.joined(separator: "; ")
                    ScanReport.note(result.folder, "Reconocer objetos: \(note.isEmpty ? "cancelado" : note) \(list)")
                } else {
                    better = await StepMeter.measure("Medir con las fotos (\(s))", result.folder) {
                        await refiner.refine(from, folder: result.folder, engine: s == .multiview ? .multiview : s == .ai ? .network : s == .dense ? .dense : .photos)
                    }
                    note = refiner.note
                    ScanReport.note(result.folder, "\(s == .multiview ? "IA multivista" : s == .ai ? "Medir con IA y fotos" : s == .dense ? "Máxima calidad (fotogrametría)" : "Afinar"): \(note.isEmpty ? "cancelado" : note)")
                }
                if let better { (current, fixed) = (better, s == .elements) }
                if better != nil, s == .dense, !faces.isEmpty {
                    let (made, flat) = (current, faces)
                    if let placed = await Task.detached(operation: { made.placing(flat) }).value { (current, fixed) = (placed, true) }
                }
                if note.isEmpty { stopped = true }
            }
            // Si las fotos no han dado para más, al menos las pantallas quedan planas.
            if current === base, !stopped, let corrected { (current, fixed) = (corrected, true) }
            improving = false
            guard !gone else { return }
            UIApplication.shared.isIdleTimerDisabled = false
            guard current !== before else {
                outcome = stopped ? "Has parado la mejora. Se queda la forma que había." : "Las fotos no han mejorado la forma. Se queda la que había."
                await dress()
                return
            }
            outcome = stopped ? "Has parado la mejora. Se queda lo hecho hasta ese momento." : moved.isEmpty ? "Calidad mejorada con las fotos." : moved
            beforeRefining = beforeRefining ?? before
            ScanFolder(url: result.folder).markElements(fixed)
            ScanFolder(url: result.folder).markImproved(true)
            replace(current)
        }
    }

    /// A la malla de antes de mejorar o, si se ha abierto desde la biblioteca, a la del escaneo.
    private func revert() {
        let (old, folder) = (beforeRefining, result.folder)
        Task {
            var found = old
            if found == nil { found = await Task.detached { ScanMesh.load(folder.appending(path: "malla.ply")) }.value }
            guard let original = found, !improving, !gone else { return }
            ScanRefit.undo(folder)
            ScanFolder(url: folder).markElements(false)
            ScanFolder(url: folder).markImproved(false)
            (beforeRefining, outcome) = (nil, "")
            replace(original)
        }
    }

    /// Como en «Medir y recortar»: el escaneo original no se toca.
    private func replace(_ m: ScanMesh) {
        mesh = m
        version += 1
        let url = result.folder.appending(path: "malla_editada.ply")
        Task.detached { try? m.export(to: url, format: .meshPLY) }
    }
}

/// Qué contiene la carpeta de un escaneo.
struct ScanFolder {
    let url: URL
    private func exists(_ p: String) -> Bool { FileManager.default.fileExists(atPath: url.appending(path: p).path) }
    var hasDataset: Bool { exists("dataset/sparse/0/images.txt") }
    var splat: URL? { exists("splat.ply") ? url.appending(path: "splat.ply") : nil }
    var hasVolume: Bool { exists("tsdf.bin") }
    /// Terminados y listos para verse. Si se quedaron a medias, se abren como un escaneo normal.
    var isTour: Bool { exists("recorrido/recorrido.json") }
    var isPhoto3D: Bool { exists("foto.foto3d") || exists("foto3d/foto3d.json") }
    /// Se puede abrir como malla: escaneo con LiDAR o modelo hecho solo con fotos.
    var hasMesh: Bool { hasVolume || exists("malla.ply") }
    /// Escaneado en modo objeto.
    var isObject: Bool { exists("objeto.txt") }
    /// La malla ya se ha corregido objeto a objeto.
    var elementsFixed: Bool { exists("elementos.txt") }
    func markElements(_ fixed: Bool) {
        let mark = url.appending(path: "elementos.txt")
        if fixed { try? Data("Corregido por objetos\n".utf8).write(to: mark) } else { try? FileManager.default.removeItem(at: mark) }
    }
    /// Ya se ha hecho la mejora con las fotos.
    var improved: Bool { exists("mejorado.txt") }
    func markImproved(_ done: Bool) {
        let mark = url.appending(path: "mejorado.txt")
        if done { try? Data("Mejorado con las fotos\n".utf8).write(to: mark) } else { try? FileManager.default.removeItem(at: mark) }
    }
    var recording: [URL] { ScanRecording.parts(url) }
    /// Lo que se envía para mejorar la app: el informe y las grabaciones del sensor.
    var shareData: [URL] { (exists("informe.json") ? [ScanReport.url(url)] : []) + recording }
    var thumbnail: URL { url.appending(path: "miniatura.jpg") }
    var photoModel: URL? { [CompactModel.fileExtension, "usdz"].map { "modelo_fotos.\($0)" }.first(where: exists).map { url.appending(path: $0) } }
    /// El mejor modelo que se puede abrir o compartir tal cual.
    var model: URL? { photoModel ?? usdz }
    /// Nombre que le ha puesto el usuario.
    var name: String? { (try? String(contentsOf: url.appending(path: "nombre.txt"), encoding: .utf8)).flatMap { $0.isEmpty ? nil : $0 } }
    func rename(_ name: String) {
        try? name.trimmingCharacters(in: .whitespacesAndNewlines).write(to: url.appending(path: "nombre.txt"), atomically: true, encoding: .utf8)
    }
    /// Quedó a medias (la app se cerró escaneando): hay volumen guardado, pero no malla.
    var interrupted: Bool { hasVolume && !exists("malla.ply") }

    /// Malla guardada: la editada si la hay; si no, la del volumen. Bloqueante.
    func loadMesh() -> ScanMesh? {
        if let m = ScanMesh.load(url.appending(path: "malla_editada.ply")) { return m }
        if let m = ScanMesh.load(url.appending(path: "malla.ply")) { return m }
        guard let scan = RustScanner.load(url.appending(path: "tsdf.bin"), voxelSize: 0), let m = scan.extractMesh() else { return nil }
        // Completar lo que faltó por guardar.
        try? m.export(to: url.appending(path: "malla.ply"), format: .meshPLY)
        try? m.export(to: url.appending(path: "puntos.ply"), format: .pointsPLY)
        if hasDataset { try? m.export(to: url.appending(path: "dataset/init.ply"), format: .gaussianPLY) }
        return m
    }
    var usdz: URL? { exists("modelo.usdz") ? url.appending(path: "modelo.usdz") : nil }
}
