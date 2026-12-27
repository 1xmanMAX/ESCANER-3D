import ARKit
import SwiftUI

/// Estado compartido de un proyecto abierto. La alineación corre en una cola propia.
@Observable
final class ProjectController {
    var project: Project
    var aligning = 0
    var lastNote = ""
    let aligner = SectionAligner()
    private let queue = DispatchQueue(label: "escaner.alineacion", qos: .userInitiated)

    init(_ p: Project) { project = p }
    var folder: URL { ProjectStore.folder(project) }
    func save() { ProjectStore.save(project) }

    /// Nueva jornada: si la anterior guardó su mapa, se intentará relocalizar en él.
    func startJornada() -> Int {
        let n = project.jornadas.count + 1
        project.jornadas.append(Jornada(number: n, folderName: String(format: "jornada-%02d", n)))
        save()
        return project.jornadas.count - 1
    }

    func previousWorldMap(before ji: Int) -> ARWorldMap? {
        guard ji > 0 else { return nil }
        for k in stride(from: ji - 1, through: 0, by: -1) where project.jornadas[k].hasWorldMap && project.jornadas[k].inProjectFrame {
            if let m = LiDARScanSession.loadWorldMap(ProjectStore.worldMapURL(project, project.jornadas[k])) { return m }
        }
        return nil
    }

    func newSectionFolder(_ ji: Int) -> (ProjectSection, URL) {
        project.jornadas[ji].sectionCounter += 1
        let n = project.jornadas[ji].sectionCounter
        let s = ProjectSection(name: "J\(project.jornadas[ji].number)·S\(n)", folderName: String(format: "seccion-%02d", n))
        let url = ProjectStore.folder(project, project.jornadas[ji], s)
        try? FileManager.default.createDirectory(at: url, withIntermediateDirectories: true)
        return (s, url)
    }

    /// Secciones con volumen guardado que no llegaron a registrarse porque la app se cerró escaneando.
    func interruptedSections() -> [(jornada: Int, section: ProjectSection)] {
        project.jornadas.indices.flatMap { ji -> [(Int, ProjectSection)] in
            let j = project.jornadas[ji]
            guard j.sectionCounter > 0 else { return [] }
            return (1...j.sectionCounter).compactMap { n in
                let s = ProjectSection(name: "J\(j.number)·S\(n)", folderName: String(format: "seccion-%02d", n))
                guard !j.sections.contains(where: { $0.folderName == s.folderName }),
                      ScanFolder(url: ProjectStore.folder(project, j, s)).hasVolume else { return nil }
                return (ji, s)
            }
        }
    }

    func recoverInterrupted() async {
        for (ji, s) in interruptedSections() {
            let folder = ScanFolder(url: ProjectStore.folder(project, project.jornadas[ji], s))
            if let mesh = await Task.detached(operation: { folder.loadMesh() }).value { addSection(s, mesh: mesh, jornada: ji) }
        }
    }

    /// Registra una sección cerrada y recoloca el proyecto en segundo plano.
    func addSection(_ s: ProjectSection, mesh: ScanMesh, jornada ji: Int) {
        project.jornadas[ji].sections.append(s)
        save()
        run { aligner, p in aligner.add(s.id, mesh: mesh, to: &p) } then: { [self] in
            if let sec = project.jornadas[ji].sections.first(where: { $0.id == s.id }) { lastNote = "\(sec.name): \(sec.note)" }
        }
    }

    func retryPlacement(_ jornada: UUID) {
        run { aligner, p in
            guard let k = p.jornadas.firstIndex(where: { $0.id == jornada }) else { return }
            aligner.place(jornada: k, in: &p)
            aligner.describe(&p)
        } then: { [self] in
            let ok = project.jornadas.first { $0.id == jornada }?.registered ?? false
            lastNote = ok ? "Jornada situada en el proyecto"
                : "No se encontró una posición fiable: escanea una zona ya cubierta por otra jornada"
        }
    }

    /// Ajuste global con puntos de control: reparte la deriva entre las secciones.
    func adjust(points: [ControlPoint], model: GeoModel) async -> ([ControlPoint], ScanMesh?) {
        await withCheckedContinuation { cont in
            var out = points
            var merged: ScanMesh?
            run { aligner, p in
                aligner.attach(&out, in: p)
                aligner.optimize(&p, gcps: out, model: model)
                aligner.describe(&p)
                merged = aligner.mergedProject(p)
            } then: { [self] in cont.resume(returning: (relocated(out), merged)) }
        }
    }

    /// Marcadores de todas las secciones situadas.
    func markers() -> [(marker: FoundMarker, section: ProjectSection?)] {
        project.jornadas.filter(\.placed).flatMap { j in
            j.sections.flatMap { s in FoundMarker.load(ProjectStore.folder(project, j, s)).map { ($0, s) } }
        }
    }

    /// Posición actual en el proyecto de los puntos ya asignados a una sección.
    func relocated(_ points: [ControlPoint]) -> [ControlPoint] {
        let sections = Dictionary(uniqueKeysWithValues: project.jornadas.flatMap(\.sections).map { ($0.id, $0.matrix) })
        return points.map { p in
            var p = p
            if let id = p.section, let l = p.sectionLocal, let m = sections[id] {
                let q = m * SIMD4<Float>(Float(l.x), Float(l.y), Float(l.z), 1)
                p.local = SIMD3(Double(q.x), Double(q.y), Double(q.z))
            }
            return p
        }
    }

    /// Ejecuta `work` en la cola de alineación con el proyecto actual y aplica solo lo que esa cola
    /// calcula (poses, notas, enlaces): entre tanto la app puede haber añadido secciones.
    private func run(_ work: @escaping (SectionAligner, inout Project) -> Void, then done: @escaping () -> Void) {
        aligning += 1
        queue.async { [self] in
            var p = DispatchQueue.main.sync { project }
            work(aligner, &p)
            let result = p
            DispatchQueue.main.async { [self] in
                for j in result.jornadas {
                    guard let k = project.jornadas.firstIndex(where: { $0.id == j.id }) else { continue }
                    project.jornadas[k].registered = j.registered
                    for s in j.sections {
                        if let n = project.jornadas[k].sections.firstIndex(where: { $0.id == s.id }) { project.jornadas[k].sections[n] = s }
                    }
                }
                project.loops = result.loops
                aligning -= 1
                save()
                done()
            }
        }
    }

    /// Prepara una jornada de escaneo (fuera de `View.init`, que SwiftUI puede repetir).
    func makeRun() -> JornadaRun {
        let ji = startJornada()
        let (s, url) = newSectionFolder(ji)
        let map = previousWorldMap(before: ji)
        // Sin mapa anterior (y no es la primera jornada): marco propio desde el principio.
        if ji > 0, map == nil { project.jornadas[ji].inProjectFrame = false }
        save()
        let session = LiDARScanSession(voxelSize: project.voxelSize, recordKeyframes: project.recordKeyframes,
                                       folder: url, worldMap: map)
        return JornadaRun(jornada: ji, session: session, firstSection: s)
    }

    func hasSplat(_ j: Jornada, _ s: ProjectSection) -> Bool {
        FileManager.default.fileExists(atPath: ProjectStore.folder(project, j, s).appending(path: "splat.ply").path)
    }
    func hasPhotos(_ j: Jornada, _ s: ProjectSection) -> Bool { ScanFolder(url: ProjectStore.folder(project, j, s)).hasDataset }

    /// Une los splats de las secciones ya entrenadas. Devuelve el archivo y cuántas entraron.
    func mergedSplats() async -> (URL, Int)? {
        let (p, out) = (project, folder.appending(path: "proyecto_splats.ply"))
        return await withCheckedContinuation { cont in
            queue.async { [self] in cont.resume(returning: aligner.mergedSplats(p, to: out).map { (out, $0) }) }
        }
    }

    func mergedMesh() async -> ScanMesh? {
        let p = project
        return await withCheckedContinuation { cont in
            queue.async { [self] in cont.resume(returning: aligner.mergedProject(p)) }
        }
    }
}

struct JornadaRun: Identifiable, Hashable {
    let id = UUID()
    let jornada: Int
    let session: LiDARScanSession
    let firstSection: ProjectSection
    static func == (a: Self, b: Self) -> Bool { a.id == b.id }
    func hash(into h: inout Hasher) { h.combine(id) }
}

struct ProjectListView: View {
    @State private var projects = ProjectStore.all()
    @State private var showNew = false
    @State private var name = ""
    @State private var withPhotos = true
    @State private var quality = ScanSettings.shared.quality

    var body: some View {
        List {
            ForEach(projects) { p in
                NavigationLink {
                    ProjectDetailView(controller: ProjectController(p))
                } label: {
                    VStack(alignment: .leading) {
                        Text(p.name).font(.headline)
                        Text("\(p.jornadas.count) jornadas · \(p.sectionCount) secciones · vóxel \(String(format: "%.1f", p.voxelSize * 1000)) mm")
                            .font(.caption).foregroundStyle(.secondary)
                    }
                }
            }
            .onDelete { idx in
                idx.map { projects[$0] }.forEach(ProjectStore.delete)
                projects.remove(atOffsets: idx)
            }
        }
        .overlay {
            if projects.isEmpty {
                ContentUnavailableView("Sin proyectos", systemImage: "building.2",
                    description: Text("Un proyecto agrupa varias secciones y jornadas alineadas en un mismo sistema de coordenadas: habitaciones, plantas, edificios."))
            }
        }
        .navigationTitle("Proyectos")
        .toolbar { Button("Nuevo", systemImage: "plus") { showNew = true } }
        .onAppear { projects = ProjectStore.all() }
        .sheet(isPresented: $showNew) {
            NavigationStack {
                Form {
                    TextField("Nombre (p. ej. Casa calle Mayor)", text: $name)
                    Picker("Resolución", selection: $quality) {
                        ForEach(ScanQuality.allCases) { Text($0.label).tag($0) }
                    }
                    Toggle("Guardar fotos (para el color y la escena)", isOn: $withPhotos)
                }
                .navigationTitle("Nuevo proyecto")
                .toolbar {
                    Button("Crear") {
                        let p = Project(name: name.isEmpty ? "Proyecto" : name, voxelSize: quality.voxelSize, recordKeyframes: withPhotos)
                        ProjectStore.save(p)
                        projects = ProjectStore.all()
                        name = ""
                        showNew = false
                    }
                }
            }
        }
    }
}

struct ProjectDetailView: View {
    @State var controller: ProjectController
    @State private var scanning: JornadaRun?
    @State private var merged: ScanResult?
    @State private var loading = false
    @State private var joining = false
    @State private var recovering = false
    @State private var splats: URL?
    @State private var splatNote: String?

    var body: some View {
        List {
            if controller.aligning > 0 {
                Label("Ajustando el proyecto…", systemImage: "arrow.triangle.2.circlepath")
            } else if !controller.lastNote.isEmpty {
                Text(controller.lastNote).font(.caption).foregroundStyle(.secondary)
            }
            if scanning == nil, !controller.interruptedSections().isEmpty {
                Button("Recuperar \(controller.interruptedSections().count) sección(es) interrumpida(s)", systemImage: "arrow.counterclockwise") {
                    recovering = true
                    Task { await controller.recoverInterrupted(); recovering = false }
                }
                .disabled(recovering)
            }
            ForEach(controller.project.jornadas) { j in
                Section {
                    ForEach(j.sections) { s in
                        sectionRow(s)
                        if controller.hasPhotos(j, s) {
                            NavigationLink(controller.hasSplat(j, s) ? "Splat de \(s.name): entrenado · repetir" : "Entrenar el splat de \(s.name)") {
                                SplatTrainView(scanFolder: ProjectStore.folder(controller.project, j, s))
                            }
                            .font(.callout)
                        }
                    }
                    if j.sections.isEmpty { Text("Sin secciones").foregroundStyle(.secondary) }
                } header: {
                    Text("Jornada \(j.number) · \(j.date.formatted(date: .abbreviated, time: .shortened))")
                } footer: {
                    if !j.placed {
                        VStack(alignment: .leading) {
                            Text("Esta jornada no se relocalizó y aún no se ha podido situar: no entra en el conjunto. Necesita ver alguna zona ya escaneada en otra jornada.")
                            Button("Buscar su posición en el proyecto") { controller.retryPlacement(j.id) }
                                .disabled(controller.aligning > 0 || j.sections.isEmpty)
                        }
                    } else if j.registered {
                        Text("Situada por su geometría (sin relocalización de ARKit).")
                    } else if j.hasWorldMap {
                        Text("Mapa ARKit guardado: la siguiente jornada podrá continuar en el mismo sistema de coordenadas.")
                    }
                }
            }
            Section {
                Button("Nueva jornada de escaneo", systemImage: "plus.viewfinder") {
                    scanning = controller.makeRun()
                }
                Button {
                    loading = true
                    Task {
                        if let m = await controller.mergedMesh() {
                            merged = ScanResult(mesh: m, folder: controller.folder)
                        }
                        loading = false
                    }
                } label: {
                    HStack {
                        Label("Ver y exportar el proyecto completo", systemImage: "cube")
                        if loading { Spacer(); ProgressView() }
                    }
                }
                .disabled(controller.project.sectionCount == 0 || loading)
                if controller.project.jornadas.contains(where: { j in j.placed && j.sections.contains { controller.hasSplat(j, $0) } }) {
                    Button {
                        joining = true
                        Task {
                            let r = await controller.mergedSplats()
                            joining = false
                            splats = r?.0
                            splatNote = r.map { "\($0.1) de \(controller.project.sectionCount) secciones con splat entrenado" }
                                ?? "No se pudieron unir: entrena todas las secciones con la misma calidad."
                        }
                    } label: {
                        HStack {
                            Label("Unir los splats de las secciones", systemImage: "sparkles")
                            if joining { Spacer(); ProgressView() }
                        }
                    }
                    .disabled(joining)
                    if let splatNote { Text(splatNote).font(.caption).foregroundStyle(.secondary) }
                    if let splats { NavigationLink("Ver el proyecto en splats") { SplatViewerScreen(url: splats) } }
                }
            } footer: {
                Text("Desde el conjunto se puede georreferenciar con puntos de control y exportar LAS, PLY, OBJ y USDZ.")
            }
        }
        .navigationTitle(controller.project.name)
        .navigationDestination(item: $scanning) { run in ProjectScanView(controller: controller, run: run) }
        .navigationDestination(item: $merged) { r in MeshResultView(result: r, project: controller) }
    }

    private func sectionRow(_ s: ProjectSection) -> some View {
        let (icon, color): (String, Color) = switch s.status {
        case .reference: ("scope", .blue)
        case .icp: ("checkmark.seal.fill", .green)
        case .arkit: ("location.fill", .orange)
        case .unaligned: ("exclamationmark.triangle.fill", .red)
        }
        return Label {
            VStack(alignment: .leading, spacing: 2) {
                Text(s.name).font(.headline)
                Text(s.note).font(.caption).foregroundStyle(.secondary)
            }
        } icon: { Image(systemName: icon).foregroundStyle(color) }
    }
}

struct ProjectScanView: View {
    let controller: ProjectController
    let jornada: Int
    @State private var session: LiDARScanSession
    @State private var section: ProjectSection
    @State private var busy = false
    @State private var waitingSince = Date()
    @Environment(\.dismiss) private var dismiss

    init(controller: ProjectController, run: JornadaRun) {
        self.controller = controller
        jornada = run.jornada
        _session = State(initialValue: run.session)
        _section = State(initialValue: run.firstSection)
    }

    var body: some View {
        ZStack(alignment: .bottom) {
            ARPreview(session: session.arSession).ignoresSafeArea()
            VStack(spacing: 10) {
                if !session.relocalized {
                    VStack(spacing: 6) {
                        Text("Relocalizando con el mapa de la jornada anterior. Apunta a una zona ya escaneada.")
                            .multilineTextAlignment(.center)
                        TimelineView(.periodic(from: .now, by: 1)) { ctx in
                            if ctx.date.timeIntervalSince(waitingSince) > 20 {
                                Button("Continuar sin relocalizar") {
                                    session.abandonRelocalization()
                                    controller.project.jornadas[jornada].inProjectFrame = false
                                    controller.save()
                                }
                                .buttonStyle(.bordered)
                            }
                        }
                    }
                    .padding(10).background(.thinMaterial, in: RoundedRectangle(cornerRadius: 12))
                } else if !session.trackingMessage.isEmpty {
                    Text(session.trackingMessage).padding(8).background(.thinMaterial, in: Capsule())
                }
                if let reason = session.stopReason {
                    Text(reason).font(.callout.bold()).foregroundStyle(.white).padding(10).background(.red, in: RoundedRectangle(cornerRadius: 10))
                } else if !session.advice.isEmpty {
                    Text(session.advice).padding(8).background(.yellow.opacity(0.85), in: Capsule()).foregroundStyle(.black)
                }
                LivePreviewView(live: session.live)
                if !controller.lastNote.isEmpty {
                    Text(controller.lastNote).font(.caption).padding(8)
                        .background(.thinMaterial, in: RoundedRectangle(cornerRadius: 10))
                }
                HStack(spacing: 14) {
                    stat("Sección", section.name)
                    stat("Frames", "\(session.framesIntegrated)")
                    stat("Memoria", String(format: "%.0f MB", session.memoryMB))
                    if session.markerCount > 0 { stat("Marcadores", "\(session.markerCount)") }
                    stat("Mapa", mappingLabel)
                }
                .padding(10)
                .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 12))
                HStack(spacing: 16) {
                    Button("Nueva sección") { Task { await newSection() } }
                        .buttonStyle(.bordered)
                        .disabled(busy || session.framesIntegrated == 0)
                    Button {
                        Task { await finishJornada() }
                    } label: {
                        if busy { ProgressView() } else { Text("Terminar jornada") }
                    }
                    .buttonStyle(.borderedProminent)
                    .disabled(busy)
                }
            }
            .padding(.bottom, 30)
        }
        .navigationTitle("Jornada \(controller.project.jornadas[jornada].number)")
        .navigationBarTitleDisplayMode(.inline)
        .navigationBarBackButtonHidden(busy)
        .onAppear { waitingSince = .now; session.start() }
        .onDisappear { session.stop() }
    }

    private var mappingLabel: String {
        switch session.mappingStatus {
        case .mapped: "Completo"
        case .extending: "Ampliando"
        case .limited: "Limitado"
        default: "—"
        }
    }

    private func stat(_ title: String, _ value: String) -> some View {
        VStack {
            Text(value).font(.headline.monospacedDigit())
            Text(title).font(.caption2).foregroundStyle(.secondary)
        }
    }

    /// Cierra la sección actual (se alinea en segundo plano) y abre otra en el mismo marco ARKit.
    /// Consejo de uso: empezar la nueva sección mirando parte de la anterior (solape para ICP).
    private func newSection() async {
        busy = true
        let old = ProjectStore.folder(controller.project, controller.project.jornadas[jornada], section)
        let (next, url) = controller.newSectionFolder(jornada)
        if let mesh = await session.closeSection(next: url) {
            controller.addSection(section, mesh: mesh, jornada: jornada)
        } else {
            try? FileManager.default.removeItem(at: old) // sección vacía: no se registra
        }
        section = next
        busy = false
    }

    private func finishJornada() async {
        busy = true
        if session.framesIntegrated > 0, let mesh = await session.closeSection(next: nil) {
            controller.addSection(section, mesh: mesh, jornada: jornada)
        }
        let j = controller.project.jornadas[jornada]
        if j.inProjectFrame, session.relocalized {
            let ok = await session.saveWorldMap(to: ProjectStore.worldMapURL(controller.project, j))
            controller.project.jornadas[jornada].hasWorldMap = ok
        }
        controller.project.jornadas[jornada].finished = true
        controller.save()
        session.stop()
        busy = false
        dismiss()
    }
}
