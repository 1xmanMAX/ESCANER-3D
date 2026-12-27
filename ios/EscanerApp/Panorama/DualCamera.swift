import AVFoundation
import CoreMotion
import simd
import UIKit

/// Una toma de las dos cámaras traseras y el LiDAR, casi a la vez.
struct DualFrame {
    /// Segundos, en el mismo reloj que los sensores de movimiento.
    let time: TimeInterval
    let wide: CVPixelBuffer, wideK: simd_float3x3
    /// Metros, Float32; NaN donde el LiDAR no se fía. Encuadra lo mismo que `wide`.
    let depth: CVPixelBuffer
    /// La de la ultra gran angular más cercana en el tiempo.
    let ultra: CVPixelBuffer, ultraK: simd_float3x3, ultraTime: TimeInterval
}

/// Las dos fotos de un disparo, con el procesado completo del iPhone. Los intrínsecos, a su tamaño.
struct DualShot {
    struct Side { let jpeg: Data, size: CGSize, time: TimeInterval }
    let wide: Side, ultra: Side
}

/// Medida de los sensores de movimiento.
struct MotionSample {
    let time: TimeInterval
    /// Del iPhone a un marco con z hacia arriba.
    let attitude: simd_quatf
    /// rad/s y g, en ejes del iPhone.
    let rotation: SIMD3<Float>, gravity: SIMD3<Float>, acceleration: SIMD3<Float>
}

/// Cámara principal, LiDAR y ultra gran angular a la vez. ARKit no deja usar la ultra gran angular mientras funciona
/// (developer.apple.com/forums/thread/812818), así que aquí se prescinde de él y la posición la calcula el núcleo.
final class DualCamera: NSObject {
    enum Problem: LocalizedError {
        case unsupported, busy(String)
        var errorDescription: String? {
            switch self {
            case .unsupported: "Este iPhone no puede usar las dos cámaras y el LiDAR a la vez."
            case .busy(let m): "No se han podido abrir las cámaras: \(m)"
            }
        }
    }

    let session = AVCaptureMultiCamSession()
    /// De la principal a la ultra gran angular: giro y traslación (m).
    private(set) var extrinsics: simd_float4x4?
    /// Para el informe: formatos elegidos y coste.
    private(set) var summary = ""
    /// En `queue`.
    var onFrame: ((DualFrame) -> Void)?
    var onMotion: ((MotionSample) -> Void)?
    /// En el hilo principal.
    var onStop: ((String) -> Void)?

    let queue = DispatchQueue(label: "escaner.dos-camaras", qos: .userInitiated, autoreleaseFrequency: .workItem)
    private let motion = CMMotionManager()
    private let motionQueue = OperationQueue()
    private var wideDevice: AVCaptureDevice?, ultraDevice: AVCaptureDevice?
    private let wideOutput = AVCaptureVideoDataOutput(), ultraOutput = AVCaptureVideoDataOutput(), depthOutput = AVCaptureDepthDataOutput()
    private let widePhoto = AVCapturePhotoOutput(), ultraPhoto = AVCapturePhotoOutput()
    /// Puede hacer fotos de verdad, no solo fotogramas de vídeo.
    private(set) var takesPhotos = false
    /// Lo que se está disparando: AVFoundation no retiene a su delegado.
    private var shots: [ObjectIdentifier: PhotoCatcher] = [:]
    private var pairs: AVCaptureDataOutputSynchronizer?
    /// Las dos últimas de la ultra gran angular, para casar por tiempo.
    private var ultras: [(buffer: CVPixelBuffer, k: simd_float3x3, time: TimeInterval)] = []
    private var observers: [NSObjectProtocol] = []

    static var isSupported: Bool {
        guard AVCaptureMultiCamSession.isMultiCamSupported, let a = AVCaptureDevice.default(.builtInLiDARDepthCamera, for: .video, position: .back),
              let b = AVCaptureDevice.default(.builtInUltraWideCamera, for: .video, position: .back) else { return false }
        let found = AVCaptureDevice.DiscoverySession(deviceTypes: [.builtInLiDARDepthCamera, .builtInUltraWideCamera], mediaType: .video, position: .back)
        return found.supportedMultiCamDeviceSets.contains { $0.contains(a) && $0.contains(b) }
    }

    /// Bloqueante. Fuera del hilo principal.
    /// `photos`: preparar también las fotos completas de las dos cámaras.
    func open(photos: Bool = false) throws {
        guard Self.isSupported, let wide = AVCaptureDevice.default(.builtInLiDARDepthCamera, for: .video, position: .back),
              let ultra = AVCaptureDevice.default(.builtInUltraWideCamera, for: .video, position: .back) else { throw Problem.unsupported }
        (wideDevice, ultraDevice) = (wide, ultra)
        session.beginConfiguration()
        var open = true
        defer { if open { session.commitConfiguration() } }

        try connect(wide, wideOutput, depth: true)
        try connect(ultra, ultraOutput, depth: false)
        if photos { takesPhotos = connectPhotos() }
        session.commitConfiguration()
        open = false
        if takesPhotos, session.hardwareCost > 1 {
            // No caben: se queda el vídeo.
            session.beginConfiguration()
            [widePhoto, ultraPhoto].forEach(session.removeOutput)
            session.commitConfiguration()
            takesPhotos = false
        }
        guard session.hardwareCost <= 1 else { throw Problem.busy("piden demasiado al iPhone (\(session.hardwareCost))") }

        if let data = AVCaptureDevice.extrinsicMatrix(from: wide, to: ultra), data.count >= MemoryLayout<matrix_float4x3>.size {
            let m = data.withUnsafeBytes { $0.loadUnaligned(as: matrix_float4x3.self) }
            // Apple da la traslación en milímetros.
            let t = m.columns.3 / 1000
            extrinsics = simd_float4x4(SIMD4(m.columns.0, 0), SIMD4(m.columns.1, 0), SIMD4(m.columns.2, 0), SIMD4(t, 1))
        }
        summary = "principal \(Self.size(wide)), profundidad \(wide.activeDepthDataFormat.map { Self.size($0) } ?? "no"), ultra \(Self.size(ultra)), coste \(session.hardwareCost), fotos \(takesPhotos ? "\(widePhoto.maxPhotoDimensions.width)×\(widePhoto.maxPhotoDimensions.height) y \(ultraPhoto.maxPhotoDimensions.width)×\(ultraPhoto.maxPhotoDimensions.height)" : "no")"
        ultraOutput.setSampleBufferDelegate(self, queue: queue)
        let pairs = AVCaptureDataOutputSynchronizer(dataOutputs: [wideOutput, depthOutput])
        pairs.setDelegate(self, queue: queue)
        self.pairs = pairs
        for (name, text) in [(AVCaptureSession.wasInterruptedNotification, "Otra app o una llamada ha ocupado la cámara."), (AVCaptureSession.runtimeErrorNotification, "La cámara ha dado un error.")] {
            observers.append(NotificationCenter.default.addObserver(forName: name, object: session, queue: .main) { [weak self] n in
                let e = (n.userInfo?[AVCaptureSessionErrorKey] as? Error)?.localizedDescription
                self?.onStop?(e.map { "\(text) \($0)" } ?? text)
            })
        }
    }

    private static func size(_ d: AVCaptureDevice) -> String { size(d.activeFormat) }
    private static func size(_ f: AVCaptureDevice.Format) -> String {
        let s = CMVideoFormatDescriptionGetDimensions(f.formatDescription)
        return "\(s.width)×\(s.height)"
    }

    private func connect(_ device: AVCaptureDevice, _ output: AVCaptureVideoDataOutput, depth: Bool) throws {
        // 4:3, como el LiDAR, y hasta 1920 de ancho: lo más grande que admiten varias cámaras a la vez.
        let formats = device.formats.filter { f in
            let s = CMVideoFormatDescriptionGetDimensions(f.formatDescription)
            return f.isMultiCamSupported && s.width <= 1920 && s.width >= 1280 && s.width * 3 == s.height * 4
                && CMFormatDescriptionGetMediaSubType(f.formatDescription) == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange && (!depth || !f.supportedDepthDataFormats.isEmpty)
        }
        guard let format = formats.max(by: { CMVideoFormatDescriptionGetDimensions($0.formatDescription).width < CMVideoFormatDescriptionGetDimensions($1.formatDescription).width }) else {
            throw Problem.unsupported
        }
        let input = try AVCaptureDeviceInput(device: device)
        guard session.canAddInput(input) else { throw Problem.busy("no se puede añadir una cámara") }
        session.addInputWithNoConnections(input)
        try device.lockForConfiguration()
        device.activeFormat = format
        if depth, let best = format.supportedDepthDataFormats.filter({ CMFormatDescriptionGetMediaSubType($0.formatDescription) == kCVPixelFormatType_DepthFloat32 })
            .max(by: { CMVideoFormatDescriptionGetDimensions($0.formatDescription).width < CMVideoFormatDescriptionGetDimensions($1.formatDescription).width }) {
            device.activeDepthDataFormat = best
        }
        let rate = CMTime(value: 1, timescale: 30)
        (device.activeVideoMinFrameDuration, device.activeVideoMaxFrameDuration) = (rate, rate)
        // Mejor algo de ruido que una foto movida: se dispara girando.
        let longest = CMTime(value: 1, timescale: 125)
        if longest >= format.minExposureDuration, longest <= format.maxExposureDuration { device.activeMaxExposureDuration = longest }
        // Líneas rectas también en los bordes de la ultra gran angular.
        if device.isGeometricDistortionCorrectionSupported { device.isGeometricDistortionCorrectionEnabled = true }
        device.unlockForConfiguration()

        output.videoSettings = [kCVPixelBufferPixelFormatTypeKey as String: Int(kCVPixelFormatType_420YpCbCr8BiPlanarFullRange)]
        output.alwaysDiscardsLateVideoFrames = true
        guard session.canAddOutput(output), let port = input.ports(for: .video, sourceDeviceType: device.deviceType, sourceDevicePosition: .back).first else { throw Problem.busy("falta la imagen de una cámara") }
        session.addOutputWithNoConnections(output)
        let video = AVCaptureConnection(inputPorts: [port], output: output)
        guard session.canAddConnection(video) else { throw Problem.busy("no se puede conectar una cámara") }
        session.addConnection(video)
        if video.isVideoStabilizationSupported { video.preferredVideoStabilizationMode = .off } // recorta y mueve la imagen
        if video.isCameraIntrinsicMatrixDeliverySupported { video.isCameraIntrinsicMatrixDeliveryEnabled = true }
        guard depth else { return }
        depthOutput.isFilteringEnabled = false // rellena y suaviza: para medir, mejor los huecos
        depthOutput.alwaysDiscardsLateDepthData = true
        guard session.canAddOutput(depthOutput), let port = input.ports(for: .depthData, sourceDeviceType: device.deviceType, sourceDevicePosition: .back).first else { throw Problem.busy("falta la profundidad del LiDAR") }
        session.addOutputWithNoConnections(depthOutput)
        let distance = AVCaptureConnection(inputPorts: [port], output: depthOutput)
        guard session.canAddConnection(distance) else { throw Problem.busy("no se puede conectar el LiDAR") }
        session.addConnection(distance)
    }

    /// Salidas de foto de las dos cámaras, al tamaño más grande que dé cada una.
    private func connectPhotos() -> Bool {
        for (device, output) in [(wideDevice, widePhoto), (ultraDevice, ultraPhoto)] {
            guard let device, let input = session.inputs.compactMap({ $0 as? AVCaptureDeviceInput }).first(where: { $0.device == device }),
                  let port = input.ports(for: .video, sourceDeviceType: device.deviceType, sourceDevicePosition: .back).first, session.canAddOutput(output) else { return drop() }
            session.addOutputWithNoConnections(output)
            let c = AVCaptureConnection(inputPorts: [port], output: output)
            guard session.canAddConnection(c) else { return drop() }
            session.addConnection(c)
            if c.isVideoRotationAngleSupported(0) { c.videoRotationAngle = 0 } // como sale del sensor, igual que el vídeo
            output.maxPhotoQualityPrioritization = .quality
            // Hasta 12 MP: a más, cada disparo pesa y tarda mucho, y la esfera no lo aprovecha.
            if let best = device.activeFormat.supportedMaxPhotoDimensions.filter({ $0.width <= 4224 }).max(by: { $0.width < $1.width }) { output.maxPhotoDimensions = best }
        }
        return true
    }
    private func drop() -> Bool {
        [widePhoto, ultraPhoto].filter(session.outputs.contains).forEach(session.removeOutput)
        return false
    }

    /// Dispara las dos a la vez. nil si alguna falla. Con el iPhone quieto.
    /// `moving`: escaneando, sin pararse; juntar varias tomas tarda y dejaría la foto movida.
    func shoot(moving: Bool = false) async -> DualShot? {
        guard takesPhotos else { return nil }
        async let a = capture(widePhoto, moving ? .balanced : .quality)
        async let b = capture(ultraPhoto, moving ? .balanced : .quality)
        guard let w = await a, let u = await b else { return nil }
        return DualShot(wide: w, ultra: u)
    }

    private func capture(_ output: AVCapturePhotoOutput, _ quality: AVCapturePhotoOutput.QualityPrioritization) async -> DualShot.Side? {
        await withCheckedContinuation { done in
            queue.async { [self] in
                guard session.isRunning, output.connection(with: .video)?.isActive == true else { done.resume(returning: nil); return }
                let settings = AVCapturePhotoSettings(format: [AVVideoCodecKey: AVVideoCodecType.jpeg])
                settings.photoQualityPrioritization = quality
                settings.maxPhotoDimensions = output.maxPhotoDimensions
                settings.flashMode = .off
                let catcher = PhotoCatcher()
                let id = ObjectIdentifier(catcher)
                catcher.done = { [weak self] side in
                    self?.queue.async { self?.shots[id] = nil }
                    done.resume(returning: side)
                }
                shots[id] = catcher
                output.capturePhoto(with: settings, delegate: catcher)
            }
        }
    }

    /// Enseñar la ultra gran angular en esa capa.
    func connect(_ layer: AVCaptureVideoPreviewLayer) {
        guard let input = session.inputs.compactMap({ $0 as? AVCaptureDeviceInput }).first(where: { $0.device == ultraDevice }),
              let port = input.ports(for: .video, sourceDeviceType: .builtInUltraWideCamera, sourceDevicePosition: .back).first else { return }
        let c = AVCaptureConnection(inputPort: port, videoPreviewLayer: layer)
        guard session.canAddConnection(c) else { return }
        session.addConnection(c)
        if c.isVideoRotationAngleSupported(90) { c.videoRotationAngle = 90 }
    }

    /// Bloqueante. Fuera del hilo principal.
    func start() {
        motionQueue.maxConcurrentOperationCount = 1
        motion.deviceMotionUpdateInterval = 1 / 100
        motion.startDeviceMotionUpdates(using: .xArbitraryZVertical, to: motionQueue) { [weak self] m, _ in
            guard let self, let m else { return }
            let q = m.attitude.quaternion
            let s = MotionSample(time: m.timestamp, attitude: simd_quatf(ix: Float(q.x), iy: Float(q.y), iz: Float(q.z), r: Float(q.w)),
                                 rotation: SIMD3(Float(m.rotationRate.x), Float(m.rotationRate.y), Float(m.rotationRate.z)),
                                 gravity: SIMD3(Float(m.gravity.x), Float(m.gravity.y), Float(m.gravity.z)),
                                 acceleration: SIMD3(Float(m.userAcceleration.x), Float(m.userAcceleration.y), Float(m.userAcceleration.z)))
            queue.async { self.onMotion?(s) }
        }
        session.startRunning()
    }

    /// Bloqueante. Fuera del hilo principal.
    func stop() {
        motion.stopDeviceMotionUpdates()
        session.stopRunning()
        observers.forEach(NotificationCenter.default.removeObserver)
        observers = []
        queue.sync { ultras = [] }
    }

    /// Que el tono no cambie de una foto a otra. `exposure` false: solo el blanco, para pasar de un sitio oscuro a otro con ventanas.
    /// `focus` false: que enfoque en cada foto; los intrínsecos de cada fotograma ya cuentan lo que cambia el campo de visión.
    func lockLook(exposure: Bool, focus: Bool = true) {
        for d in [wideDevice, ultraDevice].compactMap({ $0 }) where (try? d.lockForConfiguration()) != nil {
            if d.isWhiteBalanceModeSupported(.locked) { d.whiteBalanceMode = .locked }
            // Al enfocar cambia un poco el campo de visión, y las fotos dejan de casar.
            if focus, d.isFocusModeSupported(.locked) { d.focusMode = .locked }
            if exposure, d.isExposureModeSupported(.locked) { d.exposureMode = .locked }
            d.unlockForConfiguration()
        }
    }

    /// Intrínsecos del fotograma; si no vienen, los del campo de visión del formato.
    private func intrinsics(_ s: CMSampleBuffer, _ image: CVPixelBuffer, _ device: AVCaptureDevice?) -> simd_float3x3 {
        if let data = CMGetAttachment(s, key: kCMSampleBufferAttachmentKey_CameraIntrinsicMatrix, attachmentModeOut: nil) as? Data, data.count >= MemoryLayout<simd_float3x3>.size {
            return data.withUnsafeBytes { $0.loadUnaligned(as: simd_float3x3.self) }
        }
        let (w, h) = (Float(CVPixelBufferGetWidth(image)), Float(CVPixelBufferGetHeight(image)))
        let corrected = device?.isGeometricDistortionCorrectionEnabled == true ? device?.activeFormat.geometricDistortionCorrectedVideoFieldOfView : device?.activeFormat.videoFieldOfView
        let f = w / 2 / tan((corrected ?? 65) * .pi / 360)
        return simd_float3x3(SIMD3(f, 0, 0), SIMD3(0, f, 0), SIMD3(w / 2, h / 2, 1))
    }
}

/// Recoge una foto. Responde una sola vez, pase lo que pase.
private final class PhotoCatcher: NSObject, AVCapturePhotoCaptureDelegate {
    var done: ((DualShot.Side?) -> Void)?
    private var side: DualShot.Side?

    func photoOutput(_ output: AVCapturePhotoOutput, didFinishProcessingPhoto photo: AVCapturePhoto, error: Error?) {
        guard error == nil, let data = photo.fileDataRepresentation() else { return }
        let d = photo.resolvedSettings.photoDimensions
        side = DualShot.Side(jpeg: data, size: CGSize(width: Int(d.width), height: Int(d.height)), time: photo.timestamp.seconds)
    }
    func photoOutput(_ output: AVCapturePhotoOutput, didFinishCaptureFor resolvedSettings: AVCaptureResolvedPhotoSettings, error: Error?) {
        done?(side)
        done = nil
    }
}

extension DualCamera: AVCaptureVideoDataOutputSampleBufferDelegate, AVCaptureDataOutputSynchronizerDelegate {
    func captureOutput(_ output: AVCaptureOutput, didOutput sampleBuffer: CMSampleBuffer, from connection: AVCaptureConnection) {
        guard output === ultraOutput, let image = CMSampleBufferGetImageBuffer(sampleBuffer) else { return }
        ultras.append((image, intrinsics(sampleBuffer, image, ultraDevice), CMSampleBufferGetPresentationTimeStamp(sampleBuffer).seconds))
        if ultras.count > 2 { ultras.removeFirst() } // cada una retiene un búfer de la cámara, y hay pocos
    }

    func dataOutputSynchronizer(_ synchronizer: AVCaptureDataOutputSynchronizer, didOutput all: AVCaptureSynchronizedDataCollection) {
        guard let v = all.synchronizedData(for: wideOutput) as? AVCaptureSynchronizedSampleBufferData, !v.sampleBufferWasDropped,
              let d = all.synchronizedData(for: depthOutput) as? AVCaptureSynchronizedDepthData, !d.depthDataWasDropped,
              let image = CMSampleBufferGetImageBuffer(v.sampleBuffer) else { return }
        let time = v.timestamp.seconds
        guard let u = ultras.min(by: { abs($0.time - time) < abs($1.time - time) }), abs(u.time - time) < 0.04 else { return }
        let depth = d.depthData.depthDataType == kCVPixelFormatType_DepthFloat32 ? d.depthData : d.depthData.converting(toDepthDataType: kCVPixelFormatType_DepthFloat32)
        onFrame?(DualFrame(time: time, wide: image, wideK: intrinsics(v.sampleBuffer, image, wideDevice), depth: depth.depthDataMap, ultra: u.buffer, ultraK: u.k, ultraTime: u.time))
    }
}
