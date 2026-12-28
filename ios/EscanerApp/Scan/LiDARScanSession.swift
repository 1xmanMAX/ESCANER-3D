import ARKit
import EscanerCore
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

    private let queue = DispatchQueue(label: "escaner.fusion", qos: .userInitiated, autoreleaseFrequency: .workItem)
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
        /// Recorrido 360: a resolución de vídeo, que sobra para una esfera, para poder girar sin esperar a cada foto.
        case tour
        /// Foto 3D: pocas y juntas, a máxima resolución, en un arco delante del sujeto.
        case arc
        var isScan: Bool { self == .dense || self == .sparse }
    }
    let voxelSize: Float
    private var worldMap: ARWorldMap?
    /// Consejo para quien escanea («Acércate», «Más despacio»…).
    private(set) var advice = ""
    /// Por qué se paró solo el escaneo (falta memoria, error de cámara).
    private(set) var stopReason: String?
    private(set) var finished = false
    /// Mapa del sitio al terminar, para poder añadir datos después.
    private var resumeMap: ARWorldMap?
    var canResume: Bool { finished && resumeMap != nil && FileManager.default.fileExists(atPath: folder.appending(path: "tsdf.bin").path) }
    /// Volver a empezar ARKit desde `worldMap` aunque ya haya fotogramas.
    @ObservationIgnored private var restart = false
    @ObservationIgnored private let objectMode: Bool
    /// En un proyecto los puntos de control se miden sobre la marcha: ahí no se mueve lo ya hecho.
    @ObservationIgnored private let inProject: Bool
    /// Se corrige el recorrido entero al volver a una zona.
    @ObservationIgnored private var closesLoops = false
    @ObservationIgnored private var closingNote = ""
    // Movimiento entre fotogramas seguidos, se fundan o no. Hilo principal.
    @ObservationIgnored private var previous: (pose: simd_float4x4, time: TimeInterval)?
    @ObservationIgnored private var holdUntil: TimeInterval = 0
    @ObservationIgnored private var lastAdvice: TimeInterval = 0
    @ObservationIgnored private var exposureLocked = false
    @ObservationIgnored private var frameNumber = 0

    @ObservationIgnored private var recording: ScanRecording?
    /// Suma de tiempos (s) y fotogramas, para la grabación. En la cola de fusión.
    @ObservationIgnored private var cost = (ai: 0.0, aiCount: 0, fusion: 0.0, count: 0)
    @ObservationIgnored private let report = ScanReportBuilder()
    /// Reconstrucción en directo, para la miniatura.
    @ObservationIgnored let live = LiveReconstruction()

    /// `folder` nil = escaneo suelto en Documents/Scans. `worldMap`: mapa de una jornada anterior
    /// para continuar en el mismo sistema de coordenadas.
    init(voxelSize: Float, recordKeyframes: Bool, photos: Photos = .dense, object: Bool = false, folder: URL? = nil, worldMap: ARWorldMap? = nil) {
        self.folder = folder ?? ScanStorage.newScanFolder(prefix: photos == .quick ? "rapido" : photos == .sparse ? "lidar" : "hibrido")
        self.recordKeyframes = recordKeyframes
        self.photos = photos
        self.voxelSize = voxelSize
        objectMode = object
        inProject = folder != nil
        self.worldMap = worldMap
        relocalized = worldMap == nil
        // Un objeto se rodea de cerca: fundir el fondo a 5 mm llenaría la memoria.
        scanner = RustScanner(voxelSize: voxelSize, maxDepth: object ? 1.5 : 4)
        super.init()
        scanner?.setObjectMode(object)
        live.findMissing = object
        // Con las pocas fotos del escaneo rápido no compensa (docs/coordinacion/precision.md).
        correctPoses()
        if object { try? Data("Modo objeto\n".utf8).write(to: self.folder.appending(path: "objeto.txt")) }
        // Hace falta para corregir la posición al terminar. Si no se quiere guardar, se borra después (ScanRecording.tidy).
        if folder == nil {
            recording = ScanRecording(folder: self.folder, mode: "\(photos)", voxel: voxelSize, object: object, ai: ScanSettings.shared.aiDepth && photos != .quick)
        }
        if recordKeyframes { recorder = newRecorder(self.folder) }
        arSession.delegate = self
    }

    /// En un espacio se vuelve a sitios ya vistos, y ahí es donde sale la segunda capa.
    private func correctPoses() {
        guard photos != .quick, ScanSettings.shared.refinePoses else { return }
        if objectMode || inProject { scanner?.refinePoses() } else { scanner?.closeLoops(); closesLoops = true }
    }

    private func newRecorder(_ folder: URL) -> KeyframeRecorder {
        let r = KeyframeRecorder(folder: folder.appending(path: "dataset", directoryHint: .isDirectory))
        switch photos {
        case .dense: break
        case .sparse: (r.minTranslation, r.minRotation, r.maxKeyframes) = (0.12, 0.3, 120)
        case .quick: (r.minTranslation, r.minRotation, r.maxKeyframes) = (0.025, 0.06, 60)
        case .tour: (r.minTranslation, r.minRotation, r.maxKeyframes, r.maxBlur) = (0.25, 0.2, 400, 5)
        case .arc: (r.minTranslation, r.minRotation, r.maxKeyframes, r.maxBlur) = (0.05, 0.08, 40, 4)
        }
        return r
    }

    /// Desde el hilo principal, al aparecer la pantalla.
    @MainActor private func loadAI() {
        guard aiStatus.isEmpty, photos.isScan, ScanSettings.shared.aiDepth, let loading = DepthEnhancer.shared(voxelSize: voxelSize) else { return }
        aiStatus = "Preparando la profundidad IA… ya puedes escanear"
        Task { [weak self] in
            let ready = await loading.value
            guard let self else { return }
            self.aiStatus = ready == nil ? "Profundidad IA no disponible" : "Profundidad IA lista"
            self.queue.async { self.enhancer = ready }
        }
    }

    @MainActor func start() {
        guard !finished else { return } // al volver del resultado no se sigue escaneando encima
        PhotoTexture.stopAll()
        UIApplication.shared.isIdleTimerDisabled = true
        loadAI()
        let config = ARWorldTrackingConfiguration()
        // Sin la versión suavizada en el tiempo: va con retraso al moverse, y el volumen ya promedia.
        config.frameSemantics = .sceneDepth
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
        let firstRun = restart || (!isScanning && framesIntegrated == 0)
        restart = false
        if firstRun, let worldMap { config.initialWorldMap = worldMap }
        arSession.run(config, options: firstRun ? [.resetTracking, .removeExistingAnchors] : [])
        if firstRun { CameraLock.unlock(); exposureLocked = false }
        if photos != .quick, photos.isScan ? recorder != nil : true { CameraLock.limitExposure(photos.isScan ? 1 / 100 : 1 / 125) }
        isScanning = true
    }

    /// Tras `pause()`: seguir sin reiniciar el seguimiento.
    func resume() {
        isScanning = true
    }

    func pause() {
        isScanning = false
    }

    @MainActor func stop() {
        isScanning = false
        CameraLock.limitExposure(nil)
        arSession.pause()
        CameraLock.unlock()
        exposureLocked = false
        UIApplication.shared.isIdleTimerDisabled = false
    }

    // Tras una llamada o al cambiar de app, ARKit empezaría en otro sitio y lo nuevo se fundiría desplazado.
    func sessionShouldAttemptRelocalization(_ session: ARSession) -> Bool { true }

    func sessionWasInterrupted(_ session: ARSession) {
        queue.async { [self] in if let scanner { autosave(scanner, force: true) } }
    }

    func session(_ session: ARSession, didFailWithError error: Error) {
        isScanning = false
        stopReason = "La cámara se ha detenido: \(error.localizedDescription)"
    }

    /// Giro (rad/s) y si el fotograma es de fiar: ni movimiento brusco ni recién recuperado el seguimiento.
    private func motion(_ frame: ARFrame) -> (turn: Float, steady: Bool) {
        let pose = frame.camera.transform, t = frame.timestamp
        defer { previous = (pose, t) }
        guard let p = previous, t > p.time, t - p.time < 0.2 else {
            holdUntil = t + 0.3
            return (0, false)
        }
        let dt = Float(t - p.time)
        let turn = 2 * acos(min(1, abs(simd_dot(simd_quatf(pose).vector, simd_quatf(p.pose).vector)))) / dt
        let speed = simd_distance(pose.columns.3, p.pose.columns.3) / dt
        // 3 m/s no los da una mano: es ARKit corrigiendo su mapa de golpe.
        if speed > 3 {
            holdUntil = t + 0.5
            // Al reconocer un sitio ya escaneado también salta, pero vuelve al marco de antes: la corrección sigue valiendo.
            if relocalized { queue.async { [weak self] in self?.scanner?.forgetCorrection() } }
        }
        return (turn, t >= holdUntil && turn < 1.5 && speed < 1)
    }

    /// Un consejo cada medio segundo, a partir de la distancia, la luz y la velocidad.
    private func updateAdvice(_ frame: ARFrame, _ turn: Float, _ steady: Bool) {
        guard frame.timestamp - lastAdvice > 0.5 else { return }
        lastAdvice = frame.timestamp
        var text = ""
        if !steady, turn >= 1.5 {
            text = "Muévete más despacio"
        } else if photos == .tour || photos == .arc, let recorder, recorder.blur(frame, turn) >= recorder.maxBlur {
            text = "Muévete más despacio" // si no, no se guarda la foto
        } else if let light = frame.lightEstimate, light.ambientIntensity < 100 {
            text = "Hay poca luz: las fotos saldrán movidas"
        } else if let d = centerDepth(frame) {
            if d < 0.25 { text = "Aléjate un poco" } else if d > 3 { text = "Acércate: a más de 3 metros el LiDAR pierde detalle" }
        }
        if text != advice { advice = text }
        let tracking = if case .normal = frame.camera.trackingState { true } else { false }
        report.tick(advice: text, tracking: tracking)
    }

    /// Mediana de la profundidad en el centro de la imagen, con confianza media o alta.
    func centerDepth(_ frame: ARFrame) -> Float? {
        guard let data = frame.sceneDepth, let conf = data.confidenceMap else { return nil }
        let d = data.depthMap
        CVPixelBufferLockBaseAddress(d, .readOnly)
        CVPixelBufferLockBaseAddress(conf, .readOnly)
        defer {
            CVPixelBufferUnlockBaseAddress(d, .readOnly)
            CVPixelBufferUnlockBaseAddress(conf, .readOnly)
        }
        guard let db = CVPixelBufferGetBaseAddress(d), let cb = CVPixelBufferGetBaseAddress(conf) else { return nil }
        let (w, h) = (CVPixelBufferGetWidth(d), CVPixelBufferGetHeight(d))
        let (dr, cr) = (CVPixelBufferGetBytesPerRow(d), CVPixelBufferGetBytesPerRow(conf))
        var values: [Float] = []
        for y in stride(from: h * 3 / 8, to: h * 5 / 8, by: 4) {
            for x in stride(from: w * 3 / 8, to: w * 5 / 8, by: 4) where cb.load(fromByteOffset: y * cr + x, as: UInt8.self) > 0 {
                values.append(db.load(fromByteOffset: y * dr + x * 4, as: Float.self))
            }
        }
        guard values.count > 20 else { return nil }
        values.sort()
        return values[values.count / 2]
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
        live.follow(frame)
        let (turn, steady) = motion(frame)
        guard isScanning, relocalized else { return }
        recent.append((frame.timestamp, frame.camera.transform))
        if recent.count > 240 { recent.removeFirst(120) }
        updateAdvice(frame, turn, steady)
        if case .normal = frame.camera.trackingState {} else { return } // poses poco fiables: no fusionar
        // Los movimientos bruscos no se funden, pero quien corrige las poses tiene que saber que los ha habido.
        guard steady || closesLoops else { return }
        // En un recorrido se pasa de sitios oscuros a ventanas: ahí la exposición sigue libre y se iguala después.
        if !exposureLocked, photos != .tour {
            exposureLocked = true
            MainActor.assumeIsolated { CameraLock.lockAfterAutoAdjust() }
        }
        if busy { framesDropped += 1; return }
        // iOS cierra la app si se queda sin memoria: parar antes y guardar.
        if os_proc_available_memory() < 500_000_000 {
            isScanning = false
            stopReason = "Queda poca memoria. Pulsa «Terminar» para guardar lo escaneado, y sigue en otra sección."
            queue.async { [self] in if let scanner { autosave(scanner, force: true) } }
            return
        }
        busy = true
        frameNumber += 1
        // Con el iPhone muy caliente, la red solo en uno de cada tres fotogramas, o en ninguno.
        let heat = ProcessInfo.processInfo.thermalState
        let useAI = heat == .critical ? false : heat == .serious ? frameNumber % 3 == 0 : true
        queue.async { [weak self] in
            guard let self else { return }
            guard let scanner = self.scanner else { return DispatchQueue.main.async { self.busy = false } }
            var ai: Double?
            if steady { self.recording?.lidar(frame, turn: turn, fused: true) }
            let t0 = CACurrentMediaTime()
            if steady, useAI, let enhancer = self.enhancer, let hd = enhancer.enhance(frame, scene: scanner) {
                scanner.integrate(frame, enhanced: hd)
                ai = enhancer.lastSeconds
                self.cost.ai += enhancer.lastSeconds
                self.cost.aiCount += 1
            } else {
                scanner.integrate(frame)
            }
            self.cost.fusion += CACurrentMediaTime() - t0
            self.cost.count += 1
            self.report.fused(correction: scanner.correction, camera: frame.camera.transform)
            let found = self.markers.observe(frame, correction: scanner.correction).map { _ in self.markers.solve().count }
            var added = false
            if steady, let rec = self.recorder, !self.highResPending, rec.shouldCapture(frame, speed: turn, depth: self.centerDepth(frame)) {
                self.recording?.photo(frame)
                if self.highResAvailable {
                    self.highResPending = true
                    DispatchQueue.main.async { self.captureHighRes(fallback: frame) }
                } else {
                    added = rec.add(frame, correction: scanner.correction)
                }
            }
            self.autosave(scanner)
            self.live.update(scanner)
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
    private func autosave(_ scanner: RustScanner, force: Bool = false) {
        guard force || Date().timeIntervalSince(lastSave) > 45 else { return }
        try? scanner.save(to: folder.appending(path: "tsdf.bin"))
        _ = try? recorder?.finish()
        lastSave = Date()
    }

    private var highResAvailable: Bool {
        recorder != nil && photos != .quick && photos != .tour && ARWorldTrackingConfiguration.recommendedVideoFormatForHighResolutionFrameCapturing != nil
    }
    /// En la cola de fusión.
    @ObservationIgnored private var highResPending = false

    /// Las últimas poses de ARKit, para saber si la de cada foto casa con las de alrededor. Hilo principal.
    @ObservationIgnored private var recent: [(time: TimeInterval, pose: simd_float4x4)] = []
    /// De cada foto: segundos al fotograma más cercano, y mm y grados entre su pose y la que tocaba a su hora. En la cola de fusión.
    @ObservationIgnored private var photoGaps: [(dt: Double, mm: Double, degrees: Double)] = []

    private func compare(_ time: TimeInterval, _ pose: simd_float4x4) {
        guard let j = recent.firstIndex(where: { $0.time >= time }), j > 0 else { return }
        let (a, b) = (recent[j - 1], recent[j]), f = Float((time - a.time) / max(b.time - a.time, 1e-6))
        let p = simd_mix(a.pose.columns.3, b.pose.columns.3, SIMD4(repeating: f)), q = simd_slerp(simd_quatf(a.pose), simd_quatf(b.pose), f)
        let turn = 2 * acos(min(1, abs(simd_dot(q.vector, simd_quatf(pose).vector)))) * 180 / .pi
        let gap = (dt: min(time - a.time, b.time - time), mm: Double(simd_distance(p, pose.columns.3)) * 1000, degrees: Double(turn))
        queue.async { [weak self] in self?.photoGaps.append(gap) }
    }

    /// Para el informe: si las fotos salen corridas sobre el modelo, dice si es por la hora o por la pose.
    private var gapsNote: String? {
        guard !photoGaps.isEmpty else { return nil }
        func at(_ v: [Double], _ q: Double) -> Double { v.sorted()[min(v.count - 1, Int(Double(v.count) * q))] }
        let (t, m, g) = (photoGaps.map(\.dt), photoGaps.map(\.mm), photoGaps.map(\.degrees))
        return String(format: "Foto y seguimiento, %d fotos: a %.0f ms del fotograma más cercano (peor %.0f); separadas %.1f mm y %.2f° (nueve de cada diez, menos de %.1f y %.2f)",
                      photoGaps.count, at(t, 0.5) * 1000, at(t, 1) * 1000, at(m, 0.5), at(g, 0.5), at(m, 0.9), at(g, 0.9))
    }

    /// Foto a resolución completa del sensor con su propia pose e intrínsecos (ARKit 6). Hilo principal.
    private func captureHighRes(fallback: ARFrame) {
        arSession.captureHighResolutionFrame { [weak self] hr, _ in
            guard let self else { return }
            let frame = hr ?? fallback
            if let hr {
                let (time, pose) = (hr.timestamp, hr.camera.transform)
                // Cuando ya hayan llegado los fotogramas de después.
                DispatchQueue.main.asyncAfter(deadline: .now() + 0.4) { [weak self] in self?.compare(time, pose) }
            }
            self.queue.async {
                let added = self.recorder?.add(frame, correction: self.scanner?.correction ?? matrix_identity_float4x4) ?? false
                self.highResPending = false
                if added { DispatchQueue.main.async { self.keyframeCount += 1 } }
            }
        }
    }

    func session(_ session: ARSession, cameraDidChangeTrackingState camera: ARCamera) {
        // Con initialWorldMap, ARKit queda en .limited(.relocalizing) hasta reconocer el lugar.
        if case .normal = camera.trackingState, !relocalized { (relocalized, previous) = (true, nil) }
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
        case .limited(.relocalizing): "Apunta a algo ya escaneado para continuar"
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
        if let scanner, scanner.closesLoops {
            let t0 = CACurrentMediaTime()
            scanner.finishClosing()
            let i = scanner.closing
            closingNote = String(format: "Recorrido corregido al terminar en %.0f s: %d correcciones, %d zonas recordadas, %.0f MB, tamaño del LiDAR ×%.3f (deducido ×%.3f)", CACurrentMediaTime() - t0, i.version, i.claves, i.megas, i.escala, i.vista)
            recorder?.move { scanner.place($0, at: $1) }
            scanner.saveClosing(folder)
        }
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
    @MainActor func finish(smoothIterations: UInt32 = 3) async -> (ScanMesh?, URL) {
        let appleMesh = arSession.currentFrame?.anchors.compactMap { $0 as? ARMeshAnchor } ?? []
        if mappingStatus == .mapped || mappingStatus == .extending {
            resumeMap = await withCheckedContinuation { cont in arSession.getCurrentWorldMap { map, _ in cont.resume(returning: map) } }
        }
        finished = true
        stop()
        // Para seguir añadiendo sin releerlo del disco. Con el recorrido corregido se relee siempre: así está probado.
        let keep = memoryMB < 300 && !closesLoops
        if !appleMesh.isEmpty {
            try? AppleMeshExporter.export(anchors: appleMesh, to: folder.appending(path: "malla_arkit_clasificada.obj"))
        }
        return await withCheckedContinuation { cont in
            queue.async { [self] in
                let mesh = saveCurrent(smoothIterations: smoothIterations)
                // Liberar ya el volumen: lo que viene después (fotos, splats) necesita la memoria.
                recording?.finish(aiMilliseconds: cost.ai / Double(max(cost.aiCount, 1)) * 1000,
                                  fusionMilliseconds: (cost.fusion - cost.ai) / Double(max(cost.count, 1)) * 1000)
                saveReport(mesh)
                if !keep { scanner = nil }
                (enhancer, recording) = (nil, nil)
                cont.resume(returning: (mesh, folder))
            }
        }
    }

    /// En la cola de fusión, al terminar.
    private func saveReport(_ mesh: ScanMesh?) {
        var r = ScanReport(mode: "\(photos)", object: objectMode, voxelMM: Double(voxelSize) * 1000, aiLive: enhancer != nil,
                           refinePoses: ScanSettings.shared.refinePoses, splitSides: ScanSettings.shared.splitSides, frames: framesIntegrated, dropped: framesDropped, photos: keyframeCount,
                           fusionMS: (cost.fusion - cost.ai) / Double(max(cost.count, 1)) * 1000, aiMS: cost.ai / Double(max(cost.aiCount, 1)) * 1000,
                           covered: live.hint.covered.map(Double.init), triangles: mesh?.triangleCount ?? 0)
        report.fill(&r)
        if !closingNote.isEmpty { r.events.append(closingNote) }
        if let gapsNote { r.events.append(gapsNote) }
        if let mesh {
            var n: UInt32 = 0
            esc_mesh_free(esc_mesh_remove_loose(mesh.handle, 0, 150, &n))
            r.looseParts = Int(n)
        }
        r.save(folder)
    }

    /// Tras terminar: seguir sobre el mismo escaneo. ARKit tiene que reconocer antes el sitio; hasta entonces no se funde nada.
    @MainActor func addMoreData() {
        guard canResume else { return }
        (worldMap, relocalized, restart, finished) = (resumeMap, false, true, false)
        FinalVersion.unschedule(folder)
        ScanRefit.undo(folder) // el volumen sigue en las posiciones de ARKit
        // Lo hecho con la malla anterior ya no vale. El splat se conserva: cuesta minutos y se puede volver a entrenar.
        for f in ["modelo_fotos.esc3d", "modelo_fotos.usdz", "modelo_fotos.glb", "modelo.usdz", "malla_editada.ply", "elementos.txt"] {
            try? FileManager.default.removeItem(at: folder.appending(path: f))
        }
        queue.async { [self] in
            if scanner == nil {
                scanner = RustScanner.load(folder.appending(path: "tsdf.bin"), voxelSize: voxelSize)
                scanner?.setObjectMode(objectMode)
                if closesLoops, scanner?.loadClosing(folder) == true { return }
                correctPoses()
            }
        }
        start()
    }
}
