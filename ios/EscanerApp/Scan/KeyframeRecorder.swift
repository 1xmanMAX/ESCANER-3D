import ARKit
import CoreImage
import Foundation
import ImageIO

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
    /// Pose de ARKit y hora de cada una: si después se corrige el recorrido, se vuelven a colocar.
    private var origins: [(pose: simd_float4x4, time: TimeInterval)] = []
    private var lastPose: simd_float4x4?
    private let ci = CIContext(options: [.useSoftwareRenderer: false])
    private let writeQueue = DispatchQueue(label: "escaner.keyframes", qos: .userInitiated, autoreleaseFrequency: .workItem)
    /// Cada foto sin escribir retiene un búfer de la cámara; ARKit tiene pocos y se para si se agotan.
    private let slots = DispatchSemaphore(value: 2)

    /// Umbrales de selección de fotograma clave.
    var minTranslation: Float = 0.06   // m
    var minRotation: Float = 0.17      // rad (~10°)
    var maxKeyframes = 400
    /// Píxeles que puede salir corrida una foto. Con 2 y la luz de una habitación hay que girar a menos de 5° por segundo.
    var maxBlur: Float = 2

    init(folder: URL) {
        self.folder = folder
        imagesFolder = folder.appending(path: "images", directoryHint: .isDirectory)
        try? FileManager.default.createDirectory(at: imagesFolder, withIntermediateDirectories: true)
    }

    /// Decide si este frame merece un fotograma clave: movimiento suficiente desde la última foto guardada y sin quedar movida.
    /// `speed`: giro de la cámara en rad/s. `depth`: metros a lo que se fotografía; de cerca, un paso lateral mueve la foto más que un giro.
    func shouldCapture(_ frame: ARFrame, speed: Float, depth: Float?) -> Bool {
        let pose = frame.camera.transform, side = sideSpeed(pose, frame.timestamp)
        guard keyframes.count < maxKeyframes else { return false }
        // Se espera al momento más quieto, pero sin dejar zonas sin foto: cuanto más lejos de la última, menos exigente.
        var allowed = maxBlur
        if let last = lastPose {
            guard movedEnough(pose, last) else { return false }
            allowed *= min(4, max(1, simd_distance(pose.columns.3, last.columns.3) / minTranslation))
        }
        guard blur(frame, speed + side / max(depth ?? 1, 0.1)) < allowed else { return false }
        if ScanSettings.shared.saveTrainingData { lastLidar = Self.lidar(frame) }
        return true
    }

    private var before: (pose: simd_float4x4, time: TimeInterval)?
    /// Velocidad de lado (m/s): hacia delante la foto apenas se mueve.
    private func sideSpeed(_ pose: simd_float4x4, _ time: TimeInterval) -> Float {
        defer { before = (pose, time) }
        guard let b = before, time > b.time, time - b.time < 0.5 else { return 0 }
        let d = pose.columns.3 - b.pose.columns.3, move = SIMD3(d.x, d.y, d.z), axis = SIMD3(pose.columns.2.x, pose.columns.2.y, pose.columns.2.z)
        return simd_length(move - axis * simd_dot(move, axis)) / Float(time - b.time)
    }

    /// Píxeles que se corre la imagen durante la exposición.
    func blur(_ frame: ARFrame, _ speed: Float) -> Float {
        speed * Float(frame.camera.exposureDuration) * frame.camera.intrinsics.columns.0.x
    }

    private func movedEnough(_ pose: simd_float4x4, _ last: simd_float4x4) -> Bool {
        let angle = 2 * acos(min(1, abs(simd_dot(simd_quatf(pose).vector, simd_quatf(last).vector))))
        return simd_distance(pose.columns.3, last.columns.3) >= minTranslation || angle >= minRotation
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
    /// false si no hay hueco (las anteriores aún se están escribiendo): se volverá a intentar con otro fotograma.
    /// `correction`: la de la malla, para que las fotos casen con ella.
    @discardableResult func add(_ frame: ARFrame, correction: simd_float4x4 = matrix_identity_float4x4) -> Bool {
        guard keyframes.count < maxKeyframes, slots.wait(timeout: .now()) == .success else { return false }
        let pose = frame.camera.transform
        lastPose = pose
        let name = String(format: "%05d.jpg", keyframes.count)
        let res = frame.camera.imageResolution
        let k = frame.camera.intrinsics
        keyframes.append(Keyframe(
            name: name, camToWorld: Pose.arkitToOpenCV(correction * pose),
            fx: k.columns.0.x, fy: k.columns.1.y, cx: k.columns.2.x, cy: k.columns.2.y,
            width: Int(res.width), height: Int(res.height)))

        origins.append((pose, frame.timestamp))
        // Los fotogramas de alta resolución no traen profundidad: usar la del último normal.
        if ScanSettings.shared.saveTrainingData, let raw = Self.lidar(frame) ?? lastLidar {
            let dir = folder.appending(path: "lidar", directoryHint: .isDirectory)
            writeQueue.async {
                try? FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
                try? raw.write(to: dir.appending(path: name + ".lidar"))
            }
        }
        // La focal, para la fotogrametría de Apple.
        let focal = [kCGImagePropertyExifFocalLenIn35mmFilm as String: Int((k.columns.0.x / Float(res.width) * 36).rounded())]
        let image = CIImage(cvPixelBuffer: frame.capturedImage).settingProperties([kCGImagePropertyExifDictionary as String: focal])
        let url = imagesFolder.appending(path: name)
        writeQueue.async { [ci, slots] in
            defer { slots.signal() }
            if let cs = CGColorSpace(name: CGColorSpace.sRGB) {
                try? ci.writeJPEGRepresentation(of: image, to: url, colorSpace: cs,
                    options: [kCGImageDestinationLossyCompressionQuality as CIImageRepresentationOption: 0.92])
            }
        }
        // Al llegar al tope no se corta de golpe: las que falten, cada vez más separadas.
        if keyframes.count == maxKeyframes, maxKeyframes < 300 {
            maxKeyframes = min(300, maxKeyframes * 3 / 2)
            minTranslation *= 1.6
            minRotation = min(0.6, minRotation * 1.3)
        }
        return true
    }

    /// Vuelve a colocar todas las fotos. `place`: de la pose de ARKit a su sitio en el modelo (OpenCV); nil = se queda donde está.
    func move(_ place: (simd_float4x4, TimeInterval) -> simd_float4x4?) {
        for (i, o) in origins.enumerated() where i < keyframes.count {
            guard let m = place(o.pose, o.time) else { continue }
            let k = keyframes[i]
            keyframes[i] = Keyframe(name: k.name, camToWorld: m, fx: k.fx, fy: k.fy, cx: k.cx, cy: k.cy, width: k.width, height: k.height)
        }
    }

    /// Escribe el dataset COLMAP (sparse/0). La semilla LiDAR va aparte como `init.ply`.
    func finish() throws {
        writeQueue.sync {}
        guard !keyframes.isEmpty else { return }
        try Self.write(keyframes, to: folder)
    }

    /// Escribe `sparse/0` con esas fotos.
    static func write(_ keyframes: [Keyframe], to folder: URL) throws {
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

    /// Lee lo que escribe `write`.
    static func read(_ folder: URL) -> [Keyframe]? {
        func lines(_ f: String) -> [[Substring]] {
            ((try? String(contentsOf: folder.appending(path: "sparse/0/" + f), encoding: .utf8)) ?? "").split(separator: "\n").filter { !$0.hasPrefix("#") }.map { $0.split(separator: " ") }
        }
        let cameras = Dictionary(lines("cameras.txt").filter { $0.count >= 8 }.map { ($0[0], $0) }, uniquingKeysWith: { a, _ in a })
        let out = lines("images.txt").compactMap { f -> Keyframe? in
            guard f.count >= 10, let c = cameras[f[8]], let w = Int(c[2]), let h = Int(c[3]) else { return nil }
            let v = f[1...7].compactMap { Float($0) }, k = c[4...7].compactMap { Float($0) }
            guard v.count == 7, k.count == 4 else { return nil }
            var m = simd_float4x4(simd_quatf(ix: v[1], iy: v[2], iz: v[3], r: v[0]))
            m.columns.3 = SIMD4(v[4], v[5], v[6], 1)
            return Keyframe(name: String(f[9]), camToWorld: m.inverse, fx: k[0], fy: k[1], cx: k[2], cy: k[3], width: w, height: h)
        }
        return out.isEmpty ? nil : out
    }
}
