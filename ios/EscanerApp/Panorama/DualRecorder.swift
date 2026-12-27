import CoreImage
import EscanerCore
import ImageIO
import simd
import UIKit

/// Guarda lo que ven las dos cámaras y los sensores, tal cual, para calcular la posición y montar la panorámica después (y para poder repetirlo fuera
/// del iPhone). Todo en `crudo/`:
/// - `tomas.csv`: número, tiempo, tiempo de la ultra gran angular e intrínsecos de las dos (fx, fy, cx, cy). `P` = la foto grande también está.
/// - `movimiento.csv`: tiempo, actitud (x, y, z, w), giro, gravedad y aceleración, a 100 Hz.
/// - `prof/NNNNN.f16`: u32 ancho, u32 alto y Float16 en metros (0 = sin medida). `gris/NNNNN.jpg`: ultra gran angular a 640 de ancho.
/// - `images/NNNNN.jpg` y `images/uNNNNN.jpg`: principal y ultra gran angular completas, solo en las tomas `P`.
/// - `poses.csv`: la posición que ha calculado el núcleo: tiempo, estado y 4×4 por columnas.
/// - `camaras.txt`: formatos y paso de una cámara a la otra (4×4 por columnas).
/// Se usa desde una sola cola.
final class DualRecorder {
    let folder: URL
    private(set) var frames = 0, photos = 0
    /// Tamaño de las fotos de cada cámara.
    private(set) var size = CGSize.zero, ultraSize = CGSize.zero
    /// Las fotos las pide quien captura (`shot` o `takeNext`), no el giro.
    var manual = false
    private var next = false
    /// Fotos completas de las dos cámaras: nombre, tiempos, tamaños e intrínsecos ya a ese tamaño.
    struct Full { let name: String, time: TimeInterval, ultraTime: TimeInterval, k: EscIntrinsics, ultraK: EscIntrinsics, size: CGSize, ultraSize: CGSize }
    private(set) var full: [Full] = []
    private var lastK: (wide: simd_float3x3, ultra: simd_float3x3)?

    /// Guardar el siguiente fotograma como foto: cuando la cámara no puede hacer fotos de verdad.
    func takeNext() { next = true }

    /// Guarda un disparo. false si aún no ha llegado ningún fotograma.
    func shot(_ s: DualShot) -> Bool {
        guard let k = lastK, size.width > 0, ultraSize.width > 0 else { return false }
        let name = String(format: "f%04d", full.count)
        full.append(Full(name: name, time: s.wide.time, ultraTime: s.ultra.time, k: k.wide.scaled(sx: Float(s.wide.size.width / size.width), sy: Float(s.wide.size.height / size.height)),
                         ultraK: k.ultra.scaled(sx: Float(s.ultra.size.width / ultraSize.width), sy: Float(s.ultra.size.height / ultraSize.height)), size: s.wide.size, ultraSize: s.ultra.size))
        photos += 1
        writer.async { [self] in
            try? s.wide.jpeg.write(to: folder.appending(path: "images/\(name).jpg"))
            try? s.ultra.jpeg.write(to: folder.appending(path: "images/u\(name).jpg"))
        }
        return true
    }
    private var shots = "n,t,t_ultra,fx,fy,cx,cy,ufx,ufy,ucx,ucy,foto\n", moves = "t,qx,qy,qz,qw,wx,wy,wz,gx,gy,gz,ax,ay,az\n"
    private let ci = CIContext(options: [.cacheIntermediates: false])
    private let writer = DispatchQueue(label: "escaner.dos-camaras.disco", qos: .utility, autoreleaseFrequency: .workItem)
    /// Cada imagen sin escribir retiene un búfer de la cámara.
    private let slots = DispatchSemaphore(value: 3)
    private var lastFrame: TimeInterval = 0
    private var lastPhoto: simd_quatf?
    private var lastPhotoTime: TimeInterval = 0
    private var attitude: (q: simd_quatf, speed: Float)?

    init(folder: URL, camera: DualCamera) {
        self.folder = folder.appending(path: "crudo", directoryHint: .isDirectory)
        for d in ["prof", "gris", "images"] { try? FileManager.default.createDirectory(at: self.folder.appending(path: d), withIntermediateDirectories: true) }
        var text = camera.summary + "\n"
        if let e = camera.extrinsics {
            let c = [e.columns.0, e.columns.1, e.columns.2, e.columns.3]
            text += "principal_a_ultra " + c.flatMap { [$0.x, $0.y, $0.z, $0.w] }.map { "\($0)" }.joined(separator: " ") + "\n"
        }
        text += UIDevice.current.systemVersion + "\n"
        try? text.write(to: self.folder.appending(path: "camaras.txt"), atomically: true, encoding: .utf8)
    }

    func motion(_ m: MotionSample) {
        attitude = (m.attitude, simd_length(m.rotation))
        let q = m.attitude.vector
        moves += "\(m.time),\(q.x),\(q.y),\(q.z),\(q.w),\(m.rotation.x),\(m.rotation.y),\(m.rotation.z),\(m.gravity.x),\(m.gravity.y),\(m.gravity.z),\(m.acceleration.x),\(m.acceleration.y),\(m.acceleration.z)\n"
    }

    /// Diez tomas por segundo. La foto completa, cada 12° de giro o cada segundo, y solo si el iPhone no se mueve deprisa. true = se ha hecho.
    @discardableResult func add(_ f: DualFrame) -> Bool {
        lastK = (f.wideK, f.ultraK)
        guard f.time - lastFrame > 0.095, slots.wait(timeout: .now()) == .success else { return false }
        lastFrame = f.time
        let n = frames
        frames += 1
        if n == 0 {
            size = CGSize(width: CVPixelBufferGetWidth(f.wide), height: CVPixelBufferGetHeight(f.wide))
            ultraSize = CGSize(width: CVPixelBufferGetWidth(f.ultra), height: CVPixelBufferGetHeight(f.ultra))
        }
        var photo = false
        if manual { (photo, next) = (next, false) } else if let a = attitude, a.speed < 0.4 {
            let turned = lastPhoto.map { 2 * acos(min(1, abs(simd_dot($0.vector, a.q.vector)))) } ?? .infinity
            if turned > 0.21 || (f.time - lastPhotoTime > 1 && turned > 0.02) { (photo, lastPhoto, lastPhotoTime) = (true, a.q, f.time) }
        }
        if photo { photos += 1 }
        let (a, b) = (f.wideK, f.ultraK)
        shots += "\(n),\(f.time),\(f.ultraTime),\(a.columns.0.x),\(a.columns.1.y),\(a.columns.2.x),\(a.columns.2.y),\(b.columns.0.x),\(b.columns.1.y),\(b.columns.2.x),\(b.columns.2.y),\(photo ? "P" : "")\n"
        let name = String(format: "%05d", n)
        writer.async { [self] in
            defer { slots.signal() }
            try? Self.half(f.depth).write(to: folder.appending(path: "prof/\(name).f16"))
            let ultra = CIImage(cvPixelBuffer: f.ultra), k = 640 / ultra.extent.width
            jpeg(ultra.transformed(by: CGAffineTransform(scaleX: k, y: k)), "gris/\(name).jpg", 0.8)
            if photo {
                jpeg(CIImage(cvPixelBuffer: f.wide), "images/\(name).jpg", 0.93)
                jpeg(ultra, "images/u\(name).jpg", 0.93)
            }
        }
        return photo
    }

    private func jpeg(_ image: CIImage, _ path: String, _ quality: Double) {
        guard let cs = CGColorSpace(name: CGColorSpace.sRGB) else { return }
        try? ci.writeJPEGRepresentation(of: image, to: folder.appending(path: path), colorSpace: cs, options: [kCGImageDestinationLossyCompressionQuality as CIImageRepresentationOption: quality])
    }

    private static func half(_ depth: CVPixelBuffer) -> Data {
        CVPixelBufferLockBaseAddress(depth, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(depth, .readOnly) }
        let (w, h, row) = (CVPixelBufferGetWidth(depth), CVPixelBufferGetHeight(depth), CVPixelBufferGetBytesPerRow(depth))
        guard let base = CVPixelBufferGetBaseAddress(depth) else { return Data() }
        var out = Data(capacity: 8 + w * h * 2)
        withUnsafeBytes(of: UInt32(w)) { out.append(contentsOf: $0) }
        withUnsafeBytes(of: UInt32(h)) { out.append(contentsOf: $0) }
        var line = [Float16](repeating: 0, count: w)
        for y in 0..<h {
            let p = (base + y * row).assumingMemoryBound(to: Float32.self)
            for x in 0..<w { line[x] = p[x].isFinite && p[x] > 0 ? Float16(p[x]) : 0 }
            line.withUnsafeBytes { out.append(contentsOf: $0) }
        }
        return out
    }

    /// Las poses calculadas, ya corregidas.
    func write(_ poses: [Odometry.Pose]) {
        let rows = poses.map { p in
            let c = [p.camera.columns.0, p.camera.columns.1, p.camera.columns.2, p.camera.columns.3].flatMap { [$0.x, $0.y, $0.z, $0.w] }
            return "\(p.time),\(p.state.rawValue)," + c.map { "\($0)" }.joined(separator: ",")
        }
        try? rows.joined(separator: "\n").write(to: folder.appending(path: "poses.csv"), atomically: true, encoding: .utf8)
    }

    /// Bloqueante: espera a que todo esté en el disco.
    func finish() {
        writer.sync {}
        try? shots.write(to: folder.appending(path: "tomas.csv"), atomically: true, encoding: .utf8)
        try? moves.write(to: folder.appending(path: "movimiento.csv"), atomically: true, encoding: .utf8)
    }

    /// Todo lo grabado, en partes que se puedan adjuntar (docs/coordinacion/grabaciones.md: registros «archivo»). Bloqueante.
    func pack() -> [URL] {
        finish()
        let base = folder.deletingLastPathComponent(), limit = 24_000_000
        var parts: [URL] = [], file: FileHandle?, bytes = 0
        let all = (FileManager.default.enumerator(at: folder, includingPropertiesForKeys: [.isRegularFileKey])?.allObjects as? [URL] ?? [])
            .filter { (try? $0.resourceValues(forKeys: [.isRegularFileKey]).isRegularFile) == true }
            // Primero lo que hace falta para entender el resto.
            .sorted { ($0.pathExtension == "csv" || $0.pathExtension == "txt" ? "0" : "1") + $0.path < ($1.pathExtension == "csv" || $1.pathExtension == "txt" ? "0" : "1") + $1.path }
        for url in all {
            autoreleasepool {
                guard var data = try? Data(contentsOf: url) else { return }
                var info: [String: Any] = ["tipo": "archivo", "ruta": url.pathComponents.suffix(url.deletingLastPathComponent().lastPathComponent == "crudo" ? 1 : 2).joined(separator: "/")]
                if url.pathExtension != "jpg", let small = try? (data as NSData).compressed(using: .zlib) as Data { (data, info["zlib"]) = (small, true) }
                guard let head = try? JSONSerialization.data(withJSONObject: info) else { return }
                if file == nil || bytes + data.count > limit {
                    try? file?.close()
                    let next = base.appending(path: "camaras-\(parts.count + 1).escrec")
                    guard FileManager.default.createFile(atPath: next.path, contents: Data("ESCREC1\n".utf8)), let f = try? FileHandle(forWritingTo: next) else { return }
                    _ = try? f.seekToEnd()
                    (file, bytes) = (f, 0)
                    parts.append(next)
                }
                for part in [head, data] {
                    withUnsafeBytes(of: UInt32(part.count).littleEndian) { try? file?.write(contentsOf: Data($0)) }
                    try? file?.write(contentsOf: part)
                }
                bytes += head.count + data.count + 8
            }
        }
        try? file?.close()
        return parts
    }
}
