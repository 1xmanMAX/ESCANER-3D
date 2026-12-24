import ARKit
import CoreImage
import Foundation

/// Guarda fotogramas clave nítidos con su pose ARKit y exporta un dataset en formato COLMAP
/// (cameras.txt / images.txt / points3D.txt). Con poses conocidas se evita el SfM:
/// el dataset sirve directamente para entrenar Gaussian Splatting (Brush, gsplat, OpenSplat)
/// o para fotogrametría.
final class KeyframeRecorder {
    struct Keyframe {
        let name: String
        let camToWorld: simd_float4x4 // OpenCV
        let fx, fy, cx, cy: Float
        let width, height: Int
    }

    let folder: URL
    let imagesFolder: URL
    private(set) var keyframes: [Keyframe] = []
    private var lastPose: simd_float4x4?
    private var prevFrame: (simd_float4x4, TimeInterval)?
    private let ci = CIContext(options: [.useSoftwareRenderer: false])
    private let writeQueue = DispatchQueue(label: "escaner.keyframes", qos: .utility)

    /// Umbrales de selección de fotograma clave.
    var minTranslation: Float = 0.06   // m
    var minRotation: Float = 0.17      // rad (~10°)
    var maxKeyframes = 400

    init(folder: URL) {
        self.folder = folder
        imagesFolder = folder.appending(path: "images", directoryHint: .isDirectory)
        try? FileManager.default.createDirectory(at: imagesFolder, withIntermediateDirectories: true)
    }

    /// Decide si este frame merece un fotograma clave (movimiento suficiente y sin desenfoque).
    func shouldCapture(_ frame: ARFrame) -> Bool {
        guard keyframes.count < maxKeyframes else { return false }
        let pose = frame.camera.transform
        defer { prevFrame = (pose, frame.timestamp) }
        // Evitar fotos movidas: descartar si la cámara gira rápido (> ~0,8 rad/s) respecto al frame anterior.
        if let (pp, pt) = prevFrame, frame.timestamp > pt {
            let w = 2 * acos(min(1, abs(simd_dot(simd_quatf(pose).vector, simd_quatf(pp).vector))))
            if Double(w) / (frame.timestamp - pt) > 0.8 { return false }
        }
        if let last = lastPose {
            let dt = simd_distance(pose.columns.3, last.columns.3)
            let qa = simd_quatf(pose), qb = simd_quatf(last)
            let angle = 2 * acos(min(1, abs(simd_dot(qa.vector, qb.vector))))
            if dt < minTranslation && angle < minRotation { return false }
        }
        lastPose = pose
        if ScanSettings.shared.saveTrainingData { lastLidar = Self.lidar(frame) }
        return true
    }

    private var lastLidar: Data?

    /// LiDAR sin suavizar de un fotograma: f32 192×256 en metros + confianza u8 (datos de EscDepth).
    private static func lidar(_ frame: ARFrame) -> Data? {
        guard let d = frame.sceneDepth, let conf = d.confidenceMap, CVPixelBufferGetWidth(d.depthMap) == 256 else { return nil }
        var out = Data()
        for (buffer, bytes) in [(d.depthMap, 4), (conf, 1)] {
            CVPixelBufferLockBaseAddress(buffer, .readOnly)
            defer { CVPixelBufferUnlockBaseAddress(buffer, .readOnly) }
            guard let base = CVPixelBufferGetBaseAddress(buffer) else { return nil }
            let row = CVPixelBufferGetBytesPerRow(buffer)
            for y in 0..<CVPixelBufferGetHeight(buffer) { out.append(Data(bytes: base + y * row, count: 256 * bytes)) }
        }
        return out
    }

    /// Guarda el frame (normal o de alta resolución) con su pose e intrínsecos.
    func add(_ frame: ARFrame) {
        guard keyframes.count < maxKeyframes else { return }
        let pose = frame.camera.transform
        let name = String(format: "%05d.jpg", keyframes.count)
        let res = frame.camera.imageResolution
        let k = frame.camera.intrinsics
        keyframes.append(Keyframe(
            name: name, camToWorld: Pose.arkitToOpenCV(pose),
            fx: k.columns.0.x, fy: k.columns.1.y, cx: k.columns.2.x, cy: k.columns.2.y,
            width: Int(res.width), height: Int(res.height)))

        // Los fotogramas de alta resolución no traen profundidad: usar la del último normal.
        if ScanSettings.shared.saveTrainingData, let raw = Self.lidar(frame) ?? lastLidar {
            let dir = folder.appending(path: "lidar", directoryHint: .isDirectory)
            writeQueue.async {
                try? FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
                try? raw.write(to: dir.appending(path: name + ".lidar"))
            }
        }
        let image = CIImage(cvPixelBuffer: frame.capturedImage)
        let url = imagesFolder.appending(path: name)
        writeQueue.async { [ci] in
            if let cs = CGColorSpace(name: CGColorSpace.sRGB) {
                try? ci.writeJPEGRepresentation(of: image, to: url, colorSpace: cs,
                    options: [kCGImageDestinationLossyCompressionQuality as CIImageRepresentationOption: 0.92])
            }
        }
    }

    /// Escribe el dataset COLMAP (sparse/0). La semilla LiDAR va aparte como `init.ply`.
    func finish() throws {
        writeQueue.sync {}
        guard !keyframes.isEmpty else { return }
        let sparse = folder.appending(path: "sparse/0", directoryHint: .isDirectory)
        try FileManager.default.createDirectory(at: sparse, withIntermediateDirectories: true)

        var cameras = "# CAMERA_ID MODEL WIDTH HEIGHT PARAMS[]\n"
        var images = "# IMAGE_ID QW QX QY QZ TX TY TZ CAMERA_ID NAME\n"
        for (i, kf) in keyframes.enumerated() {
            let id = i + 1
            cameras += "\(id) PINHOLE \(kf.width) \(kf.height) \(kf.fx) \(kf.fy) \(kf.cx) \(kf.cy)\n"
            // COLMAP guarda mundo→cámara.
            let w2c = kf.camToWorld.inverse
            let r = simd_float3x3(
                SIMD3(w2c.columns.0.x, w2c.columns.0.y, w2c.columns.0.z),
                SIMD3(w2c.columns.1.x, w2c.columns.1.y, w2c.columns.1.z),
                SIMD3(w2c.columns.2.x, w2c.columns.2.y, w2c.columns.2.z))
            let q = simd_quatf(r)
            let t = w2c.columns.3
            images += "\(id) \(q.real) \(q.imag.x) \(q.imag.y) \(q.imag.z) \(t.x) \(t.y) \(t.z) \(id) \(kf.name)\n\n"
        }
        try cameras.write(to: sparse.appending(path: "cameras.txt"), atomically: true, encoding: .utf8)
        try images.write(to: sparse.appending(path: "images.txt"), atomically: true, encoding: .utf8)
        // Vacío: la inicialización viene de init.ply (nube LiDAR), no de puntos SfM.
        try "".write(to: sparse.appending(path: "points3D.txt"), atomically: true, encoding: .utf8)
    }
}
