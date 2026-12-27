import ARKit
import EscanerCore
import PhotosUI
import SwiftUI

/// Modo «Solo fotos»: hacerlas con la app o traerlas, y reconstruir en el iPhone sin usar el LiDAR.
struct PhotoScanView: View {
    @State private var object = true
    @State private var items: [PhotosPickerItem] = []
    @State private var capturing = false
    @State private var status = ""
    @State private var progress: Double?
    @State private var failure: String?
    @State private var result: ScanResult?
    @State private var job: Task<Void, Never>?

    var body: some View {
        List {
            if let progress {
                Section {
                    VStack(alignment: .leading, spacing: 10) {
                        Text(status)
                        ProgressView(value: progress)
                        Text("No bloquees el iPhone. Puede tardar varios minutos.").font(.caption).foregroundStyle(.secondary)
                    }
                    Button("Cancelar", role: .destructive) { job?.cancel() }
                }
            } else {
                Section("¿Qué vas a escanear?") {
                    Picker("Qué vas a escanear", selection: $object) {
                        Text("Un objeto").tag(true)
                        Text("Un espacio").tag(false)
                    }
                    .pickerStyle(.segmented)
                }
                Section {
                    Button { capturing = true } label: { Label("Hacer fotos ahora", systemImage: "camera.fill").font(.headline) }
                        .disabled(!ARWorldTrackingConfiguration.isSupported)
                } footer: { Text("Rodea lo que quieras escanear. La app dispara sola, te enseña qué lados faltan y saca las medidas del movimiento del iPhone. Son aproximadas: para medir, usa «Escanear un objeto».") }
                Section {
                    PhotosPicker(selection: $items, maxSelectionCount: 200, matching: .any(of: [.videos, .images])) { Label("Traer fotos o un vídeo", systemImage: "photo.on.rectangle") }
                } footer: { Text(object ? "De 30 a 60 fotos del mismo objeto desde todos los lados, o un vídeo rodeándolo despacio. El tamaño real se pone después, en «Medir»."
                    : "Graba un vídeo de hasta minuto y medio, despacio y sin saltos, y que siempre se vean muebles, cuadros o esquinas. Las paredes y los techos lisos no salen solo con fotos: para eso, «Escanear un espacio».") }
            }
            if progress == nil {
                Section {
                    NavigationLink { Lazy { PhotoEngineTestView() } } label: { Label("Probar otros motores", systemImage: "testtube.2") }
                } footer: { Text("Las mismas fotos con cada motor, para comparar tiempo, memoria y resultado.") }
            }
            if let failure { Section { Label(failure, systemImage: "exclamationmark.triangle").foregroundStyle(.orange) } }
            Section("Para que salga bien") {
                Label("Luz repartida y sin sombras duras", systemImage: "sun.max")
                Label("Dos vueltas: una a su altura y otra desde arriba", systemImage: "arrow.triangle.2.circlepath")
                Label("Lo liso, brillante o transparente sale mejor con «Escanear un objeto»", systemImage: "exclamationmark.circle")
            }
            .font(.callout)
        }
        .navigationTitle("Solo fotos")
        .navigationBarTitleDisplayMode(.inline)
        .navigationDestination(item: $result) { MeshResultView(result: $0, isNew: true) }
        .onChange(of: object, initial: true) { _, isObject in ScanSettings.shared.objectMode = isObject }
        .fullScreenCover(isPresented: $capturing) {
            PhotoCaptureView { folder, count in
                capturing = false
                if let folder { begin { try await build(folder, arkit: true, ordered: true, photos: count) } }
            }
        }
        .onChange(of: items) { _, new in
            guard !new.isEmpty else { return }
            items = []
            begin { try await bring(new) }
        }
        .onDisappear { if result == nil { job?.cancel() } }
    }

    private func begin(_ work: @escaping () async throws -> Void) {
        (failure, progress, status) = (nil, 0, "Preparando…")
        UIApplication.shared.isIdleTimerDisabled = true
        job = Task {
            do { try await work() } catch is CancellationError {} catch { failure = error.localizedDescription }
            progress = nil
            UIApplication.shared.isIdleTimerDisabled = false
        }
    }

    private func bring(_ picked: [PhotosPickerItem]) async throws {
        let folder = ScanStorage.newScanFolder(prefix: "fotos")
        let (n, video) = try await PhotoImport.bring(picked, to: folder.appending(path: "dataset/images", directoryHint: .isDirectory)) { text, p in
            if let text { status = text }
            if progress != nil { progress = p * 0.15 }
        }
        guard n >= 12 else { throw PhotogrammetryReconstructor.Failure.failed("Solo hay \(n) fotos. Hacen falta al menos 12, y mejor más de 30.") }
        try await build(folder, arkit: false, ordered: video, photos: n)
    }

    private nonisolated static func keep(_ mesh: ScanMesh, _ folder: URL, _ dataset: URL) throws -> ScanMesh {
        try mesh.export(to: folder.appending(path: "malla.ply"), format: .meshPLY)
        try? mesh.export(to: folder.appending(path: "puntos.ply"), format: .pointsPLY)
        try? mesh.export(to: dataset.appending(path: "init.ply"), format: .gaussianPLY)
        return mesh
    }

    private func ownEngine(_ folder: URL) async throws -> ScanMesh {
        let dataset = folder.appending(path: "dataset")
        let step = PhotoTexture.Progress()
        step.onChange = { v in Task { @MainActor in if progress != nil { progress = 0.15 + v * 0.8 } } }
        return try await withTaskCancellationHandler {
            try await Task.detached {
                if ScanSettings.shared.multiview, let network = MultiviewNetwork.load() {
                    let (mesh, _) = network.reconstruct(dataset: dataset.path, guide: nil) { step.report($0) }
                    if step.cancelled { throw CancellationError() }
                    if let mesh { return try Self.keep(mesh, folder, dataset) }
                }
                var out: OpaquePointer?, error = [CChar](repeating: 0, count: 512)
                let code = withExtendedLifetime(step) {
                    dataset.path.withCString {
                        esc_densa($0, nil, nil, 1280, 0.003, { v, user in Unmanaged<PhotoTexture.Progress>.fromOpaque(user!).takeUnretainedValue().report(Double(v)) ? 1 : 0 },
                                  Unmanaged.passUnretained(step).toOpaque(), &out, &error, error.count)
                    }
                }
                if code == 1 { throw CancellationError() }
                guard code == 0, let out else { throw PhotogrammetryReconstructor.Failure.failed(String(cString: error)) }
                return try Self.keep(ScanMesh(handle: out), folder, dataset)
            }.value
        } onCancel: { step.cancelled = true }
    }

    private func build(_ folder: URL, arkit: Bool, ordered: Bool, photos: Int) async throws {
        let object = ScanSettings.shared.objectMode, start = Date()
        if object { try? Data("Modo objeto\n".utf8).write(to: folder.appending(path: "objeto.txt")) }
        var report = ScanReport(mode: arkit ? "solo fotos" : "fotos traídas", object: object, photos: photos)
        do {
            status = "Reconstruyendo con \(photos) fotos…"
            let mesh: ScanMesh
            // Fotos o vídeo de una habitación: el motor de Apple es para objetos; el nuestro las coloca y mide.
            if !arkit, !object {
                let made = try await PhotoEngine.own.run(folder, object: false, ordered: ordered) { text, p in Task { @MainActor in if progress != nil { (status, progress) = (text, 0.15 + p * 0.8) } } }
                report.events.append("Motor propio: \(made.note)")
                mesh = made.mesh
            } else { do {
                let out = try await PhotogrammetryReconstructor.run(images: folder.appending(path: "dataset/images"), output: folder, ordered: ordered, object: object) { p in
                    Task { @MainActor in if progress != nil { progress = 0.15 + p * 0.8 } }
                }
                status = "Preparando el modelo…"
                let (m, note) = try await Task.detached { try PhotogrammetryReconstructor.adopt(out, folder: folder, arkit: arkit) }.value
                report.events.append("\(out.poses.count) de \(photos) fotos colocadas. \(note)")
                mesh = m
            } catch let failure where !arkit && !(failure is CancellationError) {
                report.events.append("Fotogrametría de Apple: \(failure.localizedDescription)")
                let made = try await PhotoEngine.own.run(folder, object: object, ordered: ordered) { text, p in Task { @MainActor in if progress != nil { (status, progress) = (text, 0.15 + p * 0.8) } } }
                report.events.append("Hecho con el motor propio: \(made.note)")
                mesh = made.mesh
            } catch let failure where arkit && !(failure is CancellationError) {
                // Lo de Apple no ha salido, pero las fotos tienen posición: se intenta con el motor propio, sin guía.
                report.events.append("Fotogrametría de Apple: \(failure.localizedDescription)")
                status = "Probando con la fotogrametría propia…"
                progress = 0.15
                mesh = try await ownEngine(folder)
                report.events.append("Hecho con la fotogrametría propia.")
                ScanFolder(url: folder).markImproved(true) // es el mismo motor que la mejora del final
            } }
            (report.triangles, report.seconds) = (mesh.triangleCount, Date().timeIntervalSince(start))
            report.save(folder)
            result = ScanResult(mesh: mesh, folder: folder)
        } catch {
            // Las fotos se quedan: se puede volver a intentar o hacer una escena con ellas.
            report.events.append("Ha fallado: \(error.localizedDescription)")
            report.save(folder)
            throw error
        }
    }
}

/// Cámara con disparo automático.
private struct PhotoCaptureView: View {
    /// Carpeta y número de fotos; nil = cancelado.
    let done: (URL?, Int) -> Void
    @State private var session: PhotoScanSession?
    @State private var closing = false

    var body: some View {
        ZStack(alignment: .bottom) {
            if let session { ARPreview(session: session.arSession).ignoresSafeArea() } else { Color.black.ignoresSafeArea() }
            VStack(spacing: 14) {
                HStack {
                    Button("Cancelar") {
                        session?.stop()
                        if let session { try? FileManager.default.removeItem(at: session.folder) }
                        done(nil, 0)
                    }
                    .buttonStyle(.bordered).tint(.white)
                    Spacer()
                }
                Spacer()
                if let session {
                    let text = session.failure ?? (session.advice.isEmpty && session.count == 0 && !session.running ? "Pon el objeto en el centro y pulsa el botón" : session.advice)
                    if !text.isEmpty { Text(text).multilineTextAlignment(.center).padding(10).background(.thinMaterial, in: RoundedRectangle(cornerRadius: 12)) }
                    HStack {
                        CoverageRing(seen: session.seen).frame(width: 72, height: 72)
                        Spacer()
                        Button { session.shoot(!session.running) } label: {
                            ZStack {
                                Circle().stroke(.white, lineWidth: 4).frame(width: 78, height: 78)
                                if session.running { RoundedRectangle(cornerRadius: 8).fill(.red).frame(width: 34, height: 34) } else { Circle().fill(.red).frame(width: 64, height: 64) }
                            }
                        }
                        .accessibilityLabel(session.running ? "Pausar" : "Empezar a hacer fotos")
                        Spacer()
                        VStack(spacing: 2) {
                            Text("\(session.count)").font(.title.monospacedDigit().bold())
                            Text("fotos").font(.caption)
                        }
                        .foregroundStyle(.white).frame(width: 72)
                    }
                    Button {
                        closing = true
                        Task { await session.finish(); done(session.folder, session.count) }
                    } label: { if closing { ProgressView() } else { Text(session.count < 20 ? "Faltan \(20 - session.count) fotos" : "Crear el modelo").frame(maxWidth: .infinity) } }
                        .buttonStyle(.borderedProminent).controlSize(.large).disabled(session.count < 20 || closing)
                }
            }
            .padding(24)
        }
        .task {
            guard session == nil else { return }
            await Task.yield()
            let s = PhotoScanSession()
            session = s
            s.start()
        }
        .onDisappear { session?.stop() }
    }
}

struct MovieFile: Transferable {
    let url: URL
    static var transferRepresentation: some TransferRepresentation {
        FileRepresentation(contentType: .movie) { SentTransferredFile($0.url) } importing: { received in
            let dst = URL.temporaryDirectory.appending(path: UUID().uuidString + ".mov")
            try FileManager.default.copyItem(at: received.file, to: dst)
            return Self(url: dst)
        }
    }
}
