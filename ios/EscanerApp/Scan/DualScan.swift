import EscanerCore
import os
import SceneKit
import SwiftUI
import simd

/// Escanear un espacio con las dos cámaras traseras y el LiDAR a la vez, sin ARKit: la principal pone el detalle, la gran angular llega a los rincones y la posición
/// la calcula nuestra odometría. En las pruebas, la forma empata con la del escaneo normal; lo que gana es la superficie con foto. El tamaño lo pone el LiDAR.
@MainActor @Observable final class DualScan {
    let camera: DualCamera
    private(set) var photos = 0
    private(set) var warning: String?
    private(set) var stopped: String?
    /// Lo escaneado hasta ahora y desde dónde se mira, para la vista en directo.
    private(set) var live: ScanMesh?
    private(set) var eye = matrix_identity_float4x4
    private(set) var seconds = 0
    /// Terminando: de 0 a 1.
    private(set) var progress: Double?
    static let maxPhotos = 130, maxSeconds = 300

    @ObservationIgnored let folder = ScanStorage.newScanFolder(prefix: "hibrido")
    @ObservationIgnored private let odometry: Odometry
    @ObservationIgnored private let store: Store
    @ObservationIgnored private let step = PhotoTexture.Progress()
    @ObservationIgnored private var closed = false
    @ObservationIgnored private var shooting = false
    @ObservationIgnored private var started = Date()
    @ObservationIgnored private let shutter = UIImpactFeedbackGenerator(style: .light)

    /// Las fotos según llegan. En la cola de la cámara, salvo escribirlas.
    private final class Store: @unchecked Sendable {
        struct Photo { let name: String, time: TimeInterval, ultraTime: TimeInterval, k: EscIntrinsics, ultraK: EscIntrinsics, size: CGSize, ultraSize: CGSize }
        let images: URL
        var all: [Photo] = []
        var lens: (wide: simd_float3x3, ultra: simd_float3x3, size: CGSize, ultraSize: CGSize)?
        var speed: Float = 0
        var meshAt: TimeInterval = 0
        let writer = DispatchQueue(label: "escaner.dos-camaras.fotos", qos: .utility, autoreleaseFrequency: .workItem)
        init(_ folder: URL) {
            images = folder.appending(path: "dataset/images", directoryHint: .isDirectory)
            try? FileManager.default.createDirectory(at: images, withIntermediateDirectories: true)
        }
        /// Con su sitio, las que lo tienen.
        func placed(_ poses: [Odometry.Pose], _ extrinsics: simd_float4x4?) -> [KeyframeRecorder.Keyframe] {
            let track = DualTour.Track(poses)
            return all.flatMap { f -> [KeyframeRecorder.Keyframe] in
                guard let a = track.at(f.time), let b = track.at(f.ultraTime) else { return [] }
                let wide = KeyframeRecorder.Keyframe(name: f.name + ".jpg", camToWorld: Pose.arkitToOpenCV(a), fx: f.k.fx, fy: f.k.fy, cx: f.k.cx, cy: f.k.cy, width: Int(f.size.width), height: Int(f.size.height))
                guard let e = extrinsics else { return [wide] }
                // La gran angular va fija a la principal, pero dispara en otro instante.
                return [wide, .init(name: "u\(f.name).jpg", camToWorld: Pose.arkitToOpenCV(b) * e.inverse, fx: f.ultraK.fx, fy: f.ultraK.fy, cx: f.ultraK.cx, cy: f.ultraK.cy,
                                    width: Int(f.ultraSize.width), height: Int(f.ultraSize.height))]
            }
        }
        func add(_ s: DualShot) {
            guard let l = lens else { return }
            let name = String(format: "f%04d", all.count)
            all.append(Photo(name: name, time: s.wide.time, ultraTime: s.ultra.time, k: l.wide.scaled(sx: Float(s.wide.size.width / l.size.width), sy: Float(s.wide.size.height / l.size.height)),
                             ultraK: l.ultra.scaled(sx: Float(s.ultra.size.width / l.ultraSize.width), sy: Float(s.ultra.size.height / l.ultraSize.height)), size: s.wide.size, ultraSize: s.ultra.size))
            writer.async { [images] in
                try? s.wide.jpeg.write(to: images.appending(path: "\(name).jpg"))
                try? s.ultra.jpeg.write(to: images.appending(path: "u\(name).jpg"))
            }
        }
    }

    /// nil si este iPhone no puede.
    static func open() async -> DualScan? {
        guard DualCamera.isSupported else { return nil }
        let camera = DualCamera()
        let ok = await Task.detached(priority: .userInitiated) { () -> Bool in
            do { try camera.open(photos: true); camera.start(); return true } catch { return false }
        }.value
        guard ok, camera.takesPhotos, let odometry = Odometry(extrinsics: camera.extrinsics) else {
            if ok { Task.detached { camera.stop() } }
            return nil
        }
        return DualScan(camera, odometry)
    }

    private init(_ camera: DualCamera, _ odometry: Odometry) {
        (self.camera, self.odometry) = (camera, odometry)
        store = Store(folder)
    }

    func start() {
        PhotoTexture.stopAll()
        UIApplication.shared.isIdleTimerDisabled = true
        camera.onStop = { [weak self] m in MainActor.assumeIsolated { self?.stopped = m } }
        let (store, odo, camera) = (store, odometry, camera)
        Task {
            // Un momento para que la exposición y el blanco se asienten.
            try? await Task.sleep(for: .milliseconds(900))
            guard !closed else { return }
            camera.lockLook(exposure: false, focus: false)
            started = Date()
            camera.queue.async { [weak self] in
                camera.onMotion = { m in
                    odo.add(m)
                    store.speed = simd_length(m.rotation)
                }
                camera.onFrame = { f in
                    store.lens = (f.wideK, f.ultraK, CGSize(width: CVPixelBufferGetWidth(f.wide), height: CVPixelBufferGetHeight(f.wide)), CGSize(width: CVPixelBufferGetWidth(f.ultra), height: CVPixelBufferGetHeight(f.ultra)))
                    guard let pose = odo.add(f) else { return }
                    var mesh: ScanMesh?
                    if f.time - store.meshAt > 1, pose.state == .good { (mesh, store.meshAt) = (odo.mesh(), f.time) }
                    let turn = store.speed
                    Task { @MainActor [weak self] in self?.update(pose, turn, mesh) }
                }
            }
        }
    }

    @ObservationIgnored private var last: (pose: simd_float4x4, time: TimeInterval)?
    @ObservationIgnored private var photographed: simd_float4x4?

    private func update(_ p: Odometry.Pose, _ turn: Float, _ mesh: ScanMesh?) {
        guard !closed else { return }
        if let mesh { live = mesh }
        eye = p.camera
        seconds = Int(Date().timeIntervalSince(started))
        var side: Float = 0
        if let l = last, p.time > l.time { side = simd_distance(p.camera.columns.3, l.pose.columns.3) / Float(p.time - l.time) }
        last = (p.camera, p.time)
        let text = turn > 0.9 || side > 0.8 ? "Muévete más despacio" : p.state == .lost ? "He perdido la posición: vuelve a mirar hacia donde ya has estado"
            : p.state == .unsure ? "Ve despacio: cuesta ver dónde estás" : photos >= Self.maxPhotos || seconds >= Self.maxSeconds ? "Ya hay bastante: pulsa «Terminar»" : nil
        if warning != text { warning = text }
        guard p.state == .good, !shooting, photos < Self.maxPhotos else { return }
        // Cada 25 cm o 15°, y en el momento más quieto; cuanto más lejos de la última, menos exigente.
        var due: Float = 2
        if let q = photographed {
            let angle = 2 * acos(min(1, abs(simd_dot(simd_quatf(p.camera).vector, simd_quatf(q).vector))))
            due = max(simd_distance(p.camera.columns.3, q.columns.3) / 0.25, angle / 0.26)
        }
        guard due >= 1, turn + side / 1.5 < 0.25 * min(3, due) else { return }
        shooting = true
        photographed = p.camera
        let (camera, store) = (camera, store)
        Task {
            let shot = await camera.shoot(moving: true)
            shooting = false
            guard let shot, !closed else { return }
            photos = camera.queue.sync { () -> Int in store.add(shot); return store.all.count }
            shutter.impactOccurred()
        }
    }

    /// Salir sin guardar.
    func close() {
        guard !closed else { return }
        closed = true
        step.cancelled = true
        UIApplication.shared.isIdleTimerDisabled = false
        let (camera, folder) = (camera, folder)
        Task.detached {
            camera.queue.sync { (camera.onFrame, camera.onMotion) = (nil, nil) }
            camera.stop()
            try? FileManager.default.removeItem(at: folder) // la acaba de crear esta captura y no tiene nada terminado
        }
    }

    func cancelFinish() { step.cancelled = true }

    func finish() async -> Result<ScanMesh, PhotoTexture.Failure> {
        closed = true
        progress = 0
        step.onChange = { v in Task { @MainActor [weak self] in self?.progress = v } }
        let (camera, odo, store, folder, step, count, time) = (camera, odometry, store, folder, step, photos, Double(seconds))
        let result = await StepMeter.measure("Terminar con las dos cámaras", folder) {
            await Task.detached(priority: .userInitiated) { () -> Result<ScanMesh, PhotoTexture.Failure> in
                camera.queue.sync { (camera.onFrame, camera.onMotion) = (nil, nil) }
                camera.stop()
                store.writer.sync {}
                let dataset = folder.appending(path: "dataset")
                // Primero con las poses de la captura: si falla lo demás, las fotos quedan en la biblioteca y se pueden usar.
                try? KeyframeRecorder.write(store.placed(odo.poses(), camera.extrinsics), to: dataset)
                guard os_proc_available_memory() > 1_300_000_000 else { return .failure(.init(message: "Falta memoria para terminar. Cierra otras apps y haz un escaneo más corto. Las fotos quedan en la biblioteca.")) }
                var info = EscRehaceInforme()
                let (mesh, problem) = odo.fuse(object: false, step, &info)
                guard let mesh else { return .failure(.init(message: problem.isEmpty ? "" : problem + ". Las fotos quedan en la biblioteca.")) }
                do {
                    try KeyframeRecorder.write(store.placed(odo.poses(), camera.extrinsics), to: dataset)
                    try mesh.export(to: folder.appending(path: "malla.ply"), format: .meshPLY)
                } catch { return .failure(.init(message: error.localizedDescription)) }
                return .success(mesh)
            }.value
        }
        UIApplication.shared.isIdleTimerDisabled = false
        if case .success(let m) = result {
            var r = ScanReport.load(folder) ?? ScanReport()
            (r.mode, r.object, r.photos, r.seconds, r.triangles) = ("dos cámaras", false, count * 2, time, m.triangleCount)
            r.save(folder)
        }
        if case .failure(let e) = result, e.message.isEmpty { try? FileManager.default.removeItem(at: folder) } // cancelado: lo creó esta captura
        progress = nil
        return result
    }
}

struct DualScanView: View {
    @State private var scan: DualScan?
    @State private var unavailable = false
    @State private var result: ScanResult?
    @State private var problem: String?
    @State private var shown = false

    var body: some View {
        ZStack(alignment: .bottom) {
            if let problem {
                ContentUnavailableView("No ha salido", systemImage: "exclamationmark.triangle", description: Text(problem))
            } else if unavailable {
                ContentUnavailableView("Este iPhone no puede", systemImage: "camera.on.rectangle", description: Text("No puede usar las dos cámaras y el LiDAR a la vez. Usa «Escanear un espacio»."))
            } else if let scan {
                if let p = scan.progress {
                    VStack(spacing: 14) {
                        ProgressView(value: p) { Text("Ajustando y uniendo todo…") }
                        Button("Cancelar", role: .destructive) { scan.cancelFinish() }
                    }
                    .padding(30)
                    .frame(maxHeight: .infinity)
                } else { capture(scan) }
            } else { ProgressView("Abriendo las cámaras…").frame(maxHeight: .infinity) }
        }
        .navigationTitle("Las dos cámaras")
        .navigationBarTitleDisplayMode(.inline)
        .toolbar(.hidden, for: .tabBar)
        .navigationDestination(item: $result) { MeshResultView(result: $0, isNew: true) }
        .task {
            guard scan == nil, !shown, problem == nil else { return }
            ScanSettings.shared.objectMode = false
            guard let made = await DualScan.open() else { unavailable = true; return }
            if Task.isCancelled { made.close(); return }
            scan = made
            made.start()
        }
        .onDisappear { if result == nil { scan?.close() } }
    }

    private func capture(_ scan: DualScan) -> some View {
        ZStack(alignment: .bottom) {
            UltraPreview(camera: scan.camera).ignoresSafeArea()
            VStack(spacing: 12) {
                HStack {
                    Spacer()
                    DualLiveView(mesh: scan.live, eye: scan.eye).frame(width: 150, height: 200).clipShape(RoundedRectangle(cornerRadius: 16)).accessibilityLabel("Lo escaneado hasta ahora")
                }
                Spacer()
                if let text = scan.stopped ?? scan.warning { Text(text).font(.callout.bold()).multilineTextAlignment(.center).padding(10).background(.yellow.opacity(0.9), in: Capsule()).foregroundStyle(.black) }
                Text(scan.photos < 3 ? "Recorre la habitación despacio, también techo, suelo y rincones" : "\(scan.photos * 2) fotos · \(scan.seconds / 60):\(String(format: "%02d", scan.seconds % 60))")
                    .font(.headline.monospacedDigit()).multilineTextAlignment(.center).padding(12).background(.regularMaterial, in: RoundedRectangle(cornerRadius: 14))
                Button("Terminar") {
                    Task {
                        switch await scan.finish() {
                        case .success(let m): (shown, result) = (true, ScanResult(mesh: m, folder: scan.folder))
                        case .failure(let e): problem = e.message.isEmpty ? "Has cancelado el escaneo." : e.message
                        }
                    }
                }
                .buttonStyle(.borderedProminent).controlSize(.large).disabled(scan.photos < 4)
            }
            .padding()
            .padding(.bottom, 14)
        }
    }
}

/// Lo que se lleva escaneado, visto desde detrás del iPhone.
private struct DualLiveView: UIViewRepresentable {
    let mesh: ScanMesh?
    let eye: simd_float4x4
    final class Coordinator { let node = SCNNode(), camera = SCNNode(); var shown: ScanMesh? }
    func makeCoordinator() -> Coordinator { Coordinator() }
    func makeUIView(context: Context) -> SCNView {
        let v = SCNView(), c = context.coordinator
        v.scene = SCNScene()
        v.backgroundColor = UIColor.black.withAlphaComponent(0.55)
        v.autoenablesDefaultLighting = true
        v.isUserInteractionEnabled = false
        c.camera.camera = SCNCamera()
        c.camera.camera?.zNear = 0.05
        c.camera.camera?.zFar = 60
        c.camera.camera?.fieldOfView = 70
        v.scene?.rootNode.addChildNode(c.node)
        v.scene?.rootNode.addChildNode(c.camera)
        v.pointOfView = c.camera
        return v
    }
    func updateUIView(_ v: SCNView, context: Context) {
        let c = context.coordinator
        if let mesh, c.shown !== mesh {
            c.shown = mesh
            c.node.geometry = MeshViewer.geometry(mesh)
        }
        // Metro y medio por detrás y algo por encima, mirando hacia donde se mira y con el mundo derecho.
        let p = SIMD3(eye.columns.3.x, eye.columns.3.y, eye.columns.3.z), f = -SIMD3(eye.columns.2.x, eye.columns.2.y, eye.columns.2.z)
        c.camera.simdPosition = p - f * 1.5 + SIMD3(0, 0.5, 0)
        c.camera.simdLook(at: p + f * 1.5, up: SIMD3(0, 1, 0), localFront: SIMD3(0, 0, -1))
    }
}
