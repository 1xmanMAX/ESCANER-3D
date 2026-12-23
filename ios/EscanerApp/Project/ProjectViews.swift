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

    /// Registra una sección cerrada y la alinea en segundo plano.
    func addSection(_ s: ProjectSection, mesh: ScanMesh, jornada ji: Int) {
        project.jornadas[ji].sections.append(s)
        save()
        aligning += 1
        let snapshot = project
        queue.async { [self] in
            var sec = s
            aligner.align(mesh, section: &sec, project: snapshot, jornada: ji)
            DispatchQueue.main.async { [self] in
                if let k = project.jornadas[ji].sections.firstIndex(where: { $0.id == sec.id }) {
                    project.jornadas[ji].sections[k] = sec
                }
                lastNote = "\(sec.name): \(sec.note)"
                aligning -= 1
                save()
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
                    Toggle("Guardar fotos (para Gaussian Splatting)", isOn: $withPhotos)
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

    var body: some View {
        List {
            if controller.aligning > 0 {
                Label("Alineando \(controller.aligning) sección(es)…", systemImage: "arrow.triangle.2.circlepath")
            }
            ForEach(controller.project.jornadas) { j in
                Section {
                    ForEach(j.sections) { s in sectionRow(s) }
                    if j.sections.isEmpty { Text("Sin secciones").foregroundStyle(.secondary) }
                } header: {
                    Text("Jornada \(j.number) · \(j.date.formatted(date: .abbreviated, time: .shortened))")
                } footer: {
                    if !j.inProjectFrame {
                        Text("Esta jornada no se relocalizó en el mapa anterior: tiene su propio sistema de coordenadas y no entra en el conjunto.")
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
            } footer: {
                Text("Desde el conjunto se puede georreferenciar con puntos de control y exportar LAS, PLY, OBJ y USDZ.")
            }
        }
        .navigationTitle(controller.project.name)
        .navigationDestination(item: $scanning) { run in ProjectScanView(controller: controller, run: run) }
        .navigationDestination(item: $merged) { r in MeshResultView(result: r) }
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
                if !controller.lastNote.isEmpty {
                    Text(controller.lastNote).font(.caption).padding(8)
                        .background(.thinMaterial, in: RoundedRectangle(cornerRadius: 10))
                }
                HStack(spacing: 14) {
                    stat("Sección", section.name)
                    stat("Frames", "\(session.framesIntegrated)")
                    stat("Memoria", String(format: "%.0f MB", session.memoryMB))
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
