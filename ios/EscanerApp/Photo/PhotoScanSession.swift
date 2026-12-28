import ARKit
import SwiftUI

/// Captura del modo «Solo fotos»: ARKit sigue la posición con la cámara y guarda fotos a resolución completa. No usa el LiDAR.
@Observable
final class PhotoScanSession: NSObject, ARSessionDelegate {
    let arSession = ARSession()
    private(set) var count = 0
    private(set) var running = false
    private(set) var advice = ""
    private(set) var failure: String?
    /// Lados ya fotografiados: `sectors` de la vuelta baja y otros tantos de la alta.
    private(set) var seen: Set<Int> = []
    static let sectors = 12
    let folder: URL
    static let maxPhotos = 150

    @ObservationIgnored private let recorder: KeyframeRecorder
    @ObservationIgnored private var recording: ScanRecording?
    @ObservationIgnored private var previous: (pose: simd_float4x4, time: TimeInterval)?
    @ObservationIgnored private var pending = false
    @ObservationIgnored private var lastAdvice: TimeInterval = 0
    @ObservationIgnored private var views: [(eye: SIMD3<Float>, dir: SIMD3<Float>)] = []
    @ObservationIgnored private let shutter = UIImpactFeedbackGenerator(style: .light)
    let started = Date()

    override init() {
        folder = ScanStorage.newScanFolder(prefix: "fotos")
        recorder = KeyframeRecorder(folder: folder.appending(path: "dataset", directoryHint: .isDirectory))
        // Más juntas que con LiDAR: aquí toda la forma sale de comparar unas con otras.
        (recorder.minTranslation, recorder.minRotation, recorder.maxKeyframes) = (0.05, 0.14, Self.maxPhotos)
        super.init()
        if ScanSettings.shared.recordData {
            recording = ScanRecording(folder: folder, mode: "solo fotos", voxel: 0, object: ScanSettings.shared.objectMode, ai: false)
        }
        arSession.delegate = self
    }

    @MainActor func start() {
        PhotoTexture.stopAll()
        let config = ARWorldTrackingConfiguration()
        if let hr = ARWorldTrackingConfiguration.recommendedVideoFormatForHighResolutionFrameCapturing { config.videoFormat = hr }
        config.videoHDRAllowed = false
        config.environmentTexturing = .none
        arSession.run(config)
        CameraLock.limitExposure(1 / 100)
        UIApplication.shared.isIdleTimerDisabled = true
    }

    @MainActor func shoot(_ on: Bool) {
        running = on
        if on, count == 0 { CameraLock.lockAfterAutoAdjust() }
    }

    @MainActor func stop() {
        running = false
        CameraLock.limitExposure(nil)
        arSession.pause()
        CameraLock.unlock()
        UIApplication.shared.isIdleTimerDisabled = false
    }

    /// Cierra la captura y escribe las poses.
    @MainActor func finish() async {
        stop()
        let (recorder, recording) = (recorder, recording)
        await Task.detached {
            try? recorder.finish()
            recording?.finish(aiMilliseconds: 0, fusionMilliseconds: 0)
        }.value
    }

    func session(_ session: ARSession, didFailWithError error: Error) {
        running = false
        failure = "La cámara se ha detenido: \(error.localizedDescription)"
    }

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        let pose = frame.camera.transform, t = frame.timestamp
        var turn: Float = 0
        if let p = previous, t > p.time { turn = 2 * acos(min(1, abs(simd_dot(simd_quatf(pose).vector, simd_quatf(p.pose).vector)))) / Float(t - p.time) }
        previous = (pose, t)
        let tracking = if case .normal = frame.camera.trackingState { true } else { false }
        if t - lastAdvice > 0.5 {
            lastAdvice = t
            let text = hint(frame, turn, tracking)
            if text != advice { advice = text }
        }
        // Parado casi del todo: a 12 MP o más se nota cualquier movimiento.
        guard running, tracking, !pending, count < Self.maxPhotos, turn < 0.35, recorder.shouldCapture(frame, speed: turn, depth: Self.distance(frame)) else { return }
        pending = true
        arSession.captureHighResolutionFrame { [weak self] hr, _ in
            DispatchQueue.main.async {
                guard let self else { return }
                self.pending = false
                let photo = hr ?? frame
                guard self.running, self.recorder.add(photo) else { return }
                self.recording?.photo(photo)
                self.count += 1
                self.shutter.impactOccurred()
                self.cover(photo.camera.transform)
            }
        }
    }

    /// Distancia a lo que se ve, sin LiDAR: la mediana de los puntos que sigue ARKit.
    private static func distance(_ frame: ARFrame) -> Float? {
        guard let points = frame.rawFeaturePoints?.points, points.count >= 20 else { return nil }
        let toCamera = frame.camera.transform.inverse
        let d = points.map { -(toCamera * SIMD4($0, 1)).z }.filter { $0 > 0.05 }.sorted()
        return d.count < 20 ? nil : d[d.count / 2]
    }

    private func hint(_ frame: ARFrame, _ turn: Float, _ tracking: Bool) -> String {
        if !tracking { return "Buscando dónde está: apunta a algo con dibujo y muévete despacio" }
        if turn > 0.8 { return "Más despacio: las fotos saldrían movidas" }
        if let light = frame.lightEstimate, light.ambientIntensity < 250 { return "Hay poca luz: enciende más luces" }
        if running, count >= 12 {
            let low = (0..<Self.sectors).filter { seen.contains($0) }.count, high = seen.count - low
            if low >= Self.sectors - 1, high < Self.sectors - 1 { return "Muy bien. Ahora otra vuelta desde más arriba" }
            if high >= Self.sectors - 1, low < Self.sectors - 1 { return "Muy bien. Ahora otra vuelta más baja" }
            if seen.count >= 2 * Self.sectors - 2 { return "Vuelta completa. Acércate a los detalles o termina" }
        }
        return ""
    }

    /// Apunta desde qué lado se ha hecho la foto. El centro es donde más se juntan los ejes de las fotos.
    private func cover(_ pose: simd_float4x4) {
        views.append((SIMD3(pose.columns.3.x, pose.columns.3.y, pose.columns.3.z), -SIMD3(pose.columns.2.x, pose.columns.2.y, pose.columns.2.z)))
        guard views.count >= 4 else { return }
        var a = simd_float3x3(0), b = SIMD3<Float>.zero
        for v in views {
            let m = matrix_identity_float3x3 - simd_float3x3(columns: (v.dir * v.dir.x, v.dir * v.dir.y, v.dir * v.dir.z))
            a += m
            b += m * v.eye
        }
        guard abs(a.determinant) > 1e-3 else { return }
        let center = a.inverse * b
        seen = Set(views.map { v in
            let d = v.eye - center, angle = (atan2(d.x, d.z) + .pi) / (2 * .pi)
            let high = atan2(d.y, simd_length(SIMD2(d.x, d.z))) > 0.6
            return min(Self.sectors - 1, Int(angle * Float(Self.sectors))) + (high ? Self.sectors : 0)
        })
    }
}

/// Dos anillos: el de fuera es la vuelta baja y el de dentro la alta.
struct CoverageRing: View {
    let seen: Set<Int>
    var body: some View {
        ZStack {
            ForEach(0..<2 * PhotoScanSession.sectors, id: \.self) { i in
                let n = Double(PhotoScanSession.sectors), k = Double(i % PhotoScanSession.sectors), high = i >= PhotoScanSession.sectors
                Circle().trim(from: k / n + 0.008, to: (k + 1) / n - 0.008)
                    .stroke(seen.contains(i) ? Color.green : .white.opacity(0.35), style: StrokeStyle(lineWidth: 6, lineCap: .round))
                    .padding(high ? 16 : 4)
            }
        }
        .accessibilityLabel("\(seen.count) de \(2 * PhotoScanSession.sectors) lados fotografiados")
    }
}
