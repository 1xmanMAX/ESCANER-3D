import ARKit
import Foundation

/// Sesión ARKit que alimenta el núcleo Rust con cada frame de profundidad LiDAR.
/// Los frames se procesan en una cola serie; si va ocupada se descartan (nunca se acumulan ARFrames).
@Observable
final class LiDARScanSession: NSObject, ARSessionDelegate {
    let arSession = ARSession()
    private(set) var isScanning = false
    private(set) var framesIntegrated = 0
    private(set) var framesDropped = 0
    private(set) var blockCount: UInt64 = 0
    private(set) var memoryMB: Double = 0
    private(set) var trackingMessage = ""
    private(set) var keyframeCount = 0

    private let queue = DispatchQueue(label: "escaner.fusion", qos: .userInitiated)
    private var busy = false
    private var scanner: RustScanner?
    private var recorder: KeyframeRecorder?
    /// PromptDA en el Neural Engine (nil si el modelo no está en el bundle o está desactivado).
    private let enhancer: DepthEnhancer? = ScanSettings.shared.aiDepth ? DepthEnhancer() : nil
    var usesAIDepth: Bool { enhancer != nil }
    let folder: URL

    init(voxelSize: Float, recordKeyframes: Bool) {
        folder = ScanStorage.newScanFolder(prefix: recordKeyframes ? "hibrido" : "lidar")
        scanner = RustScanner(voxelSize: voxelSize)
        if recordKeyframes { recorder = KeyframeRecorder(folder: folder.appending(path: "dataset", directoryHint: .isDirectory)) }
        super.init()
        arSession.delegate = self
    }

    func start() {
        let config = ARWorldTrackingConfiguration()
        config.frameSemantics = [.smoothedSceneDepth, .sceneDepth]
        // Formato de vídeo de mayor resolución disponible (mejor color/fotogramas clave).
        // Con fotos: formato recomendado para capturar fotogramas a resolución completa del sensor
        // (ARKit 6). Solo LiDAR: el formato de mayor resolución para el color de la malla.
        if recorder != nil, let hr = ARWorldTrackingConfiguration.recommendedVideoFormatForHighResolutionFrameCapturing {
            config.videoFormat = hr
        } else if let best = ARWorldTrackingConfiguration.supportedVideoFormats.max(by: {
            $0.imageResolution.width < $1.imageResolution.width
        }) { config.videoFormat = best }
        config.videoHDRAllowed = false // HDR cambia el tono entre fotos: malo para splats
        // Malla de Apple con clasificación (suelo, pared, mesa…): vista previa y exportación adicional.
        if ARWorldTrackingConfiguration.supportsSceneReconstruction(.meshWithClassification) {
            config.sceneReconstruction = .meshWithClassification
        } else if ARWorldTrackingConfiguration.supportsSceneReconstruction(.mesh) {
            config.sceneReconstruction = .mesh
        }
        config.environmentTexturing = .none
        let firstRun = !isScanning && framesIntegrated == 0
        arSession.run(config, options: firstRun ? [.resetTracking, .removeExistingAnchors] : [])
        if firstRun { CameraLock.unlock(); CameraLock.lockAfterAutoAdjust() }
        isScanning = true
    }

    func pause() {
        isScanning = false
    }

    func stop() {
        isScanning = false
        arSession.pause()
    }

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        guard isScanning else { return }
        if case .normal = frame.camera.trackingState {} else { return } // poses poco fiables: no fusionar
        if busy { framesDropped += 1; return }
        busy = true
        queue.async { [weak self] in
            guard let self, let scanner = self.scanner else { return }
            if let enhancer = self.enhancer, let hd = enhancer.enhance(frame) {
                scanner.integrate(frame, enhanced: hd)
            } else {
                scanner.integrate(frame)
            }
            var added = false
            if let rec = self.recorder, rec.shouldCapture(frame) {
                if self.highResAvailable {
                    DispatchQueue.main.async { self.captureHighRes(fallback: frame) }
                } else {
                    rec.add(frame)
                    added = true
                }
            }
            let blocks = scanner.blockCount
            let mem = Double(scanner.memoryBytes) / 1_048_576
            DispatchQueue.main.async {
                self.framesIntegrated += 1
                self.blockCount = blocks
                self.memoryMB = mem
                if added { self.keyframeCount += 1 }
                self.busy = false
            }
        }
    }

    private var highResAvailable: Bool {
        recorder != nil && ARWorldTrackingConfiguration.recommendedVideoFormatForHighResolutionFrameCapturing != nil
    }
    private var highResPending = false

    /// Foto a resolución completa del sensor con su propia pose e intrínsecos (ARKit 6). Hilo principal.
    private func captureHighRes(fallback: ARFrame) {
        guard !highResPending else { return }
        highResPending = true
        arSession.captureHighResolutionFrame { [weak self] hr, _ in
            guard let self else { return }
            let frame = hr ?? fallback
            self.queue.async {
                self.recorder?.add(frame)
                DispatchQueue.main.async {
                    self.keyframeCount += 1
                    self.highResPending = false
                }
            }
        }
    }

    func session(_ session: ARSession, cameraDidChangeTrackingState camera: ARCamera) {
        trackingMessage = switch camera.trackingState {
        case .normal: ""
        case .notAvailable: "Seguimiento no disponible"
        case .limited(.excessiveMotion): "Muévete más despacio"
        case .limited(.insufficientFeatures): "Poca textura: apunta a zonas con detalle"
        case .limited(.initializing): "Inicializando…"
        case .limited(.relocalizing): "Relocalizando…"
        case .limited: "Seguimiento limitado"
        }
    }

    /// Extrae la malla final, la guarda en la carpeta del escaneo y la devuelve.
    func finish(smoothIterations: UInt32 = 3) async -> (ScanMesh?, URL) {
        let appleMesh = arSession.currentFrame?.anchors.compactMap { $0 as? ARMeshAnchor } ?? []
        stop()
        CameraLock.unlock()
        if !appleMesh.isEmpty {
            try? AppleMeshExporter.export(anchors: appleMesh, to: folder.appending(path: "malla_arkit_clasificada.obj"))
        }
        return await withCheckedContinuation { cont in
            queue.async { [self] in
                let mesh = scanner?.extractMesh(minWeight: 0.5, smoothIterations: smoothIterations)
                if let mesh {
                    try? mesh.export(to: folder.appending(path: "malla.ply"), format: .meshPLY)
                    try? mesh.export(to: folder.appending(path: "puntos.ply"), format: .pointsPLY)
                    // Semilla de Gaussian Splatting: Brush usa `init.ply` del dataset si existe.
                    if let recorder {
                        try? mesh.export(to: recorder.folder.appending(path: "init.ply"), format: .gaussianPLY)
                    }
                }
                try? recorder?.finish()
                cont.resume(returning: (mesh, folder))
            }
        }
    }
}
