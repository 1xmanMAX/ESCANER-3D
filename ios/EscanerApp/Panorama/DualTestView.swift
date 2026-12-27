import AVFoundation
import SwiftUI

/// Graba unos segundos con las dos cámaras, el LiDAR y los sensores de movimiento, sin procesar nada. Con eso se ajusta el recorrido y la foto 3D.
struct DualTestView: View {
    @State private var recording = DualTest()

    var body: some View {
        ZStack(alignment: .bottom) {
            Color.black.ignoresSafeArea()
            if let camera = recording.camera { UltraPreview(camera: camera).ignoresSafeArea() }
            VStack(spacing: 14) {
                switch recording.phase {
                case .opening: ProgressView("Abriendo las cámaras…").tint(.white).foregroundStyle(.white)
                case .failed(let m): Text(m).padding(14).background(.regularMaterial, in: RoundedRectangle(cornerRadius: 14))
                case .ready:
                    Text("Ponte en medio de la habitación o al principio del pasillo. Gira despacio una vuelta entera, camina unos dos metros y gira otra vez.")
                        .multilineTextAlignment(.center).padding(14).background(.regularMaterial, in: RoundedRectangle(cornerRadius: 14))
                    Button("Empezar a grabar") { recording.record() }.buttonStyle(.borderedProminent).controlSize(.large)
                case .recording(let seconds):
                    Text("\(seconds) s · \(recording.photos) fotos").font(.title2.bold().monospacedDigit()).padding(12).background(.regularMaterial, in: Capsule())
                    Text(recording.place).font(.callout.monospacedDigit()).padding(8).background(.thinMaterial, in: Capsule())
                    if recording.fast { Text("Más despacio").font(.headline).padding(10).background(.yellow, in: Capsule()).foregroundStyle(.black) }
                    Button("Terminar") { recording.finish() }.buttonStyle(.borderedProminent).controlSize(.large)
                case .packing: ProgressView("Preparando los archivos…").padding(14).background(.regularMaterial, in: RoundedRectangle(cornerRadius: 14))
                case .done(let files):
                    Text("Listo: \(files.count) \(files.count == 1 ? "archivo" : "archivos"). Ahí se ve lo que has grabado; no sale del iPhone si no lo envías.")
                        .multilineTextAlignment(.center).padding(14).background(.regularMaterial, in: RoundedRectangle(cornerRadius: 14))
                    ShareLink(items: files) { Label("Enviar la grabación", systemImage: "paperplane") }.buttonStyle(.borderedProminent).controlSize(.large)
                }
            }
            .padding(.horizontal)
            .padding(.bottom, 30)
        }
        .navigationTitle("Grabar con dos cámaras")
        .navigationBarTitleDisplayMode(.inline)
        .toolbar(.hidden, for: .tabBar)
        .task { await recording.open() }
        .onDisappear { recording.close() }
    }
}

@MainActor @Observable final class DualTest {
    enum Phase { case opening, ready, recording(Int), packing, done([URL]), failed(String) }
    private(set) var phase = Phase.opening
    private(set) var camera: DualCamera?
    private(set) var photos = 0
    private(set) var fast = false
    /// Lo que calcula nuestra odometría, para compararlo a ojo con la realidad.
    private(set) var place = "Buscando la posición…"
    @ObservationIgnored private var odometry: Odometry?
    @ObservationIgnored private var recorder: DualRecorder?
    @ObservationIgnored private var clock: Task<Void, Never>?
    /// Lo que cabe en un envío razonable.
    private static let seconds = 60

    func open() async {
        guard camera == nil, case .opening = phase else { return }
        guard await AVCaptureDevice.requestAccess(for: .video) else { phase = .failed("Falta el permiso de la cámara. Actívalo en Ajustes › Escáner 3D."); return }
        let made = DualCamera()
        let problem = await Task.detached(priority: .userInitiated) { () -> String? in
            do { try made.open(); made.start(); return nil } catch { return error.localizedDescription }
        }.value
        if let problem { phase = .failed(problem); return }
        made.onStop = { [weak self] m in MainActor.assumeIsolated { self?.phase = .failed(m) } }
        camera = made
        phase = .ready
    }

    func record() {
        guard let camera else { return }
        let r = DualRecorder(folder: ScanStorage.newScanFolder(prefix: "camaras"), camera: camera)
        recorder = r
        let odo = Odometry(extrinsics: camera.extrinsics)
        odometry = odo
        camera.lockLook(exposure: false)
        UIApplication.shared.isIdleTimerDisabled = true
        camera.queue.async { [weak self] in
            camera.onMotion = { m in
                r.motion(m)
                odo?.add(m)
                let quick = simd_length(m.rotation) > 0.4
                Task { @MainActor [weak self] in if self?.fast != quick { self?.fast = quick } }
            }
            var path: Float = 0, last: SIMD3<Float>?, turned: Float = 0, look: Float?, spent = 0.0, count = 0
            camera.onFrame = { f in
                let t0 = CACurrentMediaTime()
                if let p = odo?.add(f) {
                    (spent, count) = (spent + CACurrentMediaTime() - t0, count + 1)
                    let c = SIMD3(p.camera.columns.3.x, p.camera.columns.3.y, p.camera.columns.3.z), heading = atan2(-p.camera.columns.2.x, p.camera.columns.2.z)
                    // De 10 en 10 cm: el temblor de la mano no es camino.
                    if let l = last { if simd_distance(c, l) > 0.1 { path += simd_distance(c, l); last = c } } else { last = c }
                    if let l = look { turned += atan2(sin(heading - l), cos(heading - l)) }
                    look = heading
                    let state = switch p.state { case .starting: "arrancando"; case .good: "bien"; case .unsure: "dudosa"; case .lost: "perdida" }
                    let text = String(format: "Posición %@ · %.1f m · giro %.0f° · %.0f ms", state, path, abs(turned) * 180 / .pi, spent / Double(count) * 1000)
                    if count % 5 == 0 { Task { @MainActor [weak self] in self?.place = text } }
                }
                if r.add(f) { let n = r.photos; Task { @MainActor [weak self] in self?.photos = n } }
            }
        }
        phase = .recording(0)
        clock = Task { [weak self] in
            for s in 1...Self.seconds {
                try? await Task.sleep(for: .seconds(1))
                guard !Task.isCancelled, let self, case .recording = self.phase else { return }
                self.phase = .recording(s)
            }
            self?.finish()
        }
    }

    func finish() {
        guard case .recording = phase, let camera, let r = recorder else { return }
        let odo = odometry
        odometry = nil
        phase = .packing
        clock?.cancel()
        self.camera = nil
        UIApplication.shared.isIdleTimerDisabled = false
        Task {
            let files = await Task.detached(priority: .userInitiated) {
                camera.queue.sync { (camera.onFrame, camera.onMotion) = (nil, nil) }
                camera.stop()
                if let odo { r.write(odo.finish()) }
                return r.pack()
            }.value
            phase = files.isEmpty ? .failed("No se ha podido guardar la grabación.") : .done(files)
        }
    }

    func close() {
        clock?.cancel()
        UIApplication.shared.isIdleTimerDisabled = false
        guard let camera else { return }
        self.camera = nil
        Task.detached { camera.stop() }
    }
}

/// Lo que ve la ultra gran angular.
struct UltraPreview: UIViewRepresentable {
    let camera: DualCamera
    /// Para saber dónde cae en la pantalla un punto de la imagen.
    var box: Box?
    @MainActor final class Box {
        fileprivate weak var layer: AVCaptureVideoPreviewLayer?
        /// De 0 a 1 con los ejes del sensor. nil si queda fuera o aún no hay imagen.
        func screen(_ p: CGPoint) -> CGPoint? {
            guard let layer, layer.bounds.width > 0 else { return nil }
            let s = layer.layerPointConverted(fromCaptureDevicePoint: p)
            return s.x.isFinite && s.y.isFinite && layer.bounds.insetBy(dx: -40, dy: -40).contains(s) ? s : nil
        }
    }
    final class View: UIView { override class var layerClass: AnyClass { AVCaptureVideoPreviewLayer.self } }
    func makeUIView(context: Context) -> View {
        let v = View()
        if let layer = v.layer as? AVCaptureVideoPreviewLayer {
            layer.setSessionWithNoConnection(camera.session)
            layer.videoGravity = .resizeAspectFill
            camera.connect(layer)
            box?.layer = layer
        }
        return v
    }
    func updateUIView(_ v: View, context: Context) {}
}
