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
    /// Estado del mapa de ARKit (para saber si merece la pena guardar el ARWorldMap).
    private(set) var mappingStatus: ARFrame.WorldMappingStatus = .notAvailable
    /// Con mapa de una jornada anterior: true cuando ARKit ya se ha relocalizado en él.
    private(set) var relocalized: Bool
    /// Se abandonó la relocalización: esta jornada tiene su propio marco de coordenadas.
    private(set) var startedWithoutMap = false

    private let queue = DispatchQueue(label: "escaner.fusion", qos: .userInitiated)
    private var busy = false
    private var scanner: RustScanner?
    private var recorder: KeyframeRecorder?
    private let markers = MarkerTracker()
    /// Marcadores AprilTag ya situados en la sección actual.
    private(set) var markerCount = 0
    /// PromptDA. Se carga en segundo plano: hasta que esté, se fusiona solo con el LiDAR. En la cola de fusión.
    @ObservationIgnored private var enhancer: DepthEnhancer?
    /// Qué hace la profundidad IA ahora mismo, para enseñarlo.
    private(set) var aiStatus = ""
    private(set) var folder: URL
    let recordKeyframes: Bool
    let photos: Photos

    /// Cuántas fotos guardar durante el escaneo.
    enum Photos {
        /// Muchas y a máxima resolución, para splats.
        case dense
        /// Pocas y a máxima resolución, para dar textura a la malla sin llenar el teléfono.
        case sparse
        /// Barrido corto: muy juntas, a resolución de vídeo y sin red de profundidad.
        case quick
    }
    let voxelSize: Float
    private var worldMap: ARWorldMap?

    /// `folder` nil = escaneo suelto en Documents/Scans. `worldMap`: mapa de una jornada anterior
    /// para continuar en el mismo sistema de coordenadas.
    init(voxelSize: Float, recordKeyframes: Bool, photos: Photos = .dense, folder: URL? = nil, worldMap: ARWorldMap? = nil) {
        self.folder = folder ?? ScanStorage.newScanFolder(prefix: photos == .quick ? "rapido" : photos == .sparse ? "lidar" : "hibrido")
        self.recordKeyframes = recordKeyframes
        self.photos = photos
        self.voxelSize = voxelSize
        self.worldMap = worldMap
        relocalized = worldMap == nil
        scanner = RustScanner(voxelSize: voxelSize)
        super.init()
        if recordKeyframes { recorder = newRecorder(self.folder) }
        arSession.delegate = self
    }

    private func newRecorder(_ folder: URL) -> KeyframeRecorder {
        let r = KeyframeRecorder(folder: folder.appending(path: "dataset", directoryHint: .isDirectory))
        switch photos {
        case .dense: break
        case .sparse: (r.minTranslation, r.minRotation, r.maxKeyframes) = (0.12, 0.3, 120)
        case .quick: (r.minTranslation, r.minRotation, r.maxKeyframes) = (0.025, 0.06, 60)
        }
        return r
    }

    /// Desde el hilo principal, al aparecer la pantalla.
    @MainActor private func loadAI() {
        guard aiStatus.isEmpty, photos != .quick, ScanSettings.shared.aiDepth, let loading = DepthEnhancer.shared(voxelSize: voxelSize) else { return }
        aiStatus = "Preparando la profundidad IA… ya puedes escanear"
        Task { [weak self] in
            let ready = await loading.value
            guard let self else { return }
            self.aiStatus = ready == nil ? "Profundidad IA no disponible" : "Profundidad IA lista"
            self.queue.async { self.enhancer = ready }
        }
    }

    @MainActor func start() {
        loadAI()
        let config = ARWorldTrackingConfiguration()
        config.frameSemantics = [.smoothedSceneDepth, .sceneDepth]
        // Formato de vídeo de mayor resolución disponible (mejor color/fotogramas clave).
        // Con fotos: formato recomendado para capturar fotogramas a resolución completa del sensor
        // (ARKit 6). Solo LiDAR: 4:3, como el LiDAR y la red (los 4K son 16:9), y no más de 1920 de ancho.
        if recorder != nil, let hr = ARWorldTrackingConfiguration.recommendedVideoFormatForHighResolutionFrameCapturing {
            config.videoFormat = hr
        } else if let best = ARWorldTrackingConfiguration.supportedVideoFormats.filter({
            $0.imageResolution.width <= 1920 && abs($0.imageResolution.width / $0.imageResolution.height - 4 / 3) < 0.01
        }).max(by: { $0.imageResolution.width < $1.imageResolution.width }) { config.videoFormat = best }
        config.videoHDRAllowed = false // HDR cambia el tono entre fotos: malo para splats
        // Malla de Apple con clasificación (suelo, pared, mesa…): vista previa y exportación adicional.
        if ARWorldTrackingConfiguration.supportsSceneReconstruction(.meshWithClassification) {
            config.sceneReconstruction = .meshWithClassification
        } else if ARWorldTrackingConfiguration.supportsSceneReconstruction(.mesh) {
            config.sceneReconstruction = .mesh
        }
        config.environmentTexturing = .none
        let firstRun = !isScanning && framesIntegrated == 0
        if firstRun, let worldMap { config.initialWorldMap = worldMap }
        arSession.run(config, options: firstRun ? [.resetTracking, .removeExistingAnchors] : [])
        if firstRun { CameraLock.unlock(); CameraLock.lockAfterAutoAdjust() }
        isScanning = true
    }

    /// Tras `pause()`: seguir sin reiniciar el seguimiento.
    func resume() {
        isScanning = true
    }

    func pause() {
        isScanning = false
    }

    func stop() {
        isScanning = false
        arSession.pause()
    }

    /// La relocalización no llega: seguir con un marco propio (habrá que alinear la jornada después).
    @MainActor func abandonRelocalization() {
        worldMap = nil
        relocalized = true
        startedWithoutMap = true
        isScanning = false
        start()
    }

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        if frame.worldMappingStatus != mappingStatus { mappingStatus = frame.worldMappingStatus }
        guard isScanning, relocalized else { return }
        if case .normal = frame.camera.trackingState {} else { return } // poses poco fiables: no fusionar
        if busy { framesDropped += 1; return }
        busy = true
        queue.async { [weak self] in
            guard let self, let scanner = self.scanner else { return }
            var ai: Double?
            if let enhancer = self.enhancer, let hd = enhancer.enhance(frame, scene: scanner) {
                scanner.integrate(frame, enhanced: hd)
                ai = enhancer.lastSeconds
            } else {
                scanner.integrate(frame)
            }
            let found = self.markers.observe(frame).map { _ in self.markers.solve().count }
            var added = false
            if let rec = self.recorder, rec.shouldCapture(frame) {
                if self.highResAvailable {
                    DispatchQueue.main.async { self.captureHighRes(fallback: frame) }
                } else {
                    rec.add(frame)
                    added = true
                }
            }
            self.autosave(scanner)
            let blocks = scanner.blockCount
            let mem = Double(scanner.memoryBytes) / 1_048_576
            DispatchQueue.main.async {
                self.framesIntegrated += 1
                if let ai { self.aiStatus = String(format: "Profundidad IA: %.0f ms por foto", ai * 1000) }
                self.blockCount = blocks
                self.memoryMB = mem
                if added { self.keyframeCount += 1 }
                if let found { self.markerCount = found }
                self.busy = false
            }
        }
    }

    private var lastSave = Date()

    /// Guarda el volumen y las poses cada 45 s: si la app se cierra, el escaneo se recupera desde
    /// «Escaneos» o desde el proyecto. En la cola de fusión.
    private func autosave(_ scanner: RustScanner) {
        guard Date().timeIntervalSince(lastSave) > 45 else { return }
        try? scanner.save(to: folder.appending(path: "tsdf.bin"))
        _ = try? recorder?.finish()
        lastSave = Date()
    }

    private var highResAvailable: Bool {
        recorder != nil && photos != .quick && ARWorldTrackingConfiguration.recommendedVideoFormatForHighResolutionFrameCapturing != nil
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
        // Con initialWorldMap, ARKit queda en .limited(.relocalizing) hasta reconocer el lugar.
        if case .normal = camera.trackingState, !relocalized { relocalized = true }
        if !relocalized {
            trackingMessage = "Relocalizando en el mapa de la jornada anterior: apunta a una zona ya escaneada"
            return
        }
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

    /// Cierra la sección actual (malla, nube, TSDF y fotos en su carpeta) y, si se da `next`,
    /// empieza otra sin parar ARKit: mismo sistema de coordenadas, TSDF vacío.
    func closeSection(next: URL?) async -> ScanMesh? {
        let wasScanning = isScanning
        isScanning = false
        let mesh: ScanMesh? = await withCheckedContinuation { cont in
            queue.async { [self] in
                let mesh = saveCurrent()
                if let next {
                    scanner?.reset()
                    markers.reset()
                    recorder = recordKeyframes ? newRecorder(next) : nil
                    DispatchQueue.main.sync {
                        folder = next
                        framesIntegrated = 0
                        keyframeCount = 0
                        markerCount = 0
                    }
                }
                cont.resume(returning: mesh)
            }
        }
        if next != nil, wasScanning { isScanning = true }
        return mesh
    }

    /// Guarda el ARWorldMap (para relocalizar la siguiente jornada). Hilo principal.
    func saveWorldMap(to url: URL) async -> Bool {
        await withCheckedContinuation { cont in
            arSession.getCurrentWorldMap { map, _ in
                guard let map, let data = try? NSKeyedArchiver.archivedData(withRootObject: map, requiringSecureCoding: true)
                else { return cont.resume(returning: false) }
                cont.resume(returning: (try? data.write(to: url, options: .atomic)) != nil)
            }
        }
    }

    static func loadWorldMap(_ url: URL) -> ARWorldMap? {
        guard let data = try? Data(contentsOf: url) else { return nil }
        return try? NSKeyedUnarchiver.unarchivedObject(ofClass: ARWorldMap.self, from: data)
    }

    /// En la cola de fusión: guarda malla, nube, TSDF y dataset de la sección actual.
    private func saveCurrent(smoothIterations: UInt32 = 3) -> ScanMesh? {
        let mesh = scanner?.extractMesh(smoothIterations: smoothIterations)
        if let mesh {
            try? mesh.export(to: folder.appending(path: "malla.ply"), format: .meshPLY)
            try? mesh.export(to: folder.appending(path: "puntos.ply"), format: .pointsPLY)
            // Semilla de Gaussian Splatting: Brush usa `init.ply` del dataset si existe.
            if let recorder {
                try? mesh.export(to: recorder.folder.appending(path: "init.ply"), format: .gaussianPLY)
            }
        }
        try? scanner?.save(to: folder.appending(path: "tsdf.bin"))
        _ = try? recorder?.finish()
        let found = markers.solve()
        if !found.isEmpty, let data = try? JSONEncoder().encode(found) { try? data.write(to: FoundMarker.url(folder), options: .atomic) }
        return mesh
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
                let mesh = saveCurrent(smoothIterations: smoothIterations)
                cont.resume(returning: (mesh, folder))
            }
        }
    }
}
