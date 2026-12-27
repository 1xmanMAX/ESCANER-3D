import ARKit
import CoreImage
import Foundation
import UIKit

/// Graba lo que llega del sensor para repetir el escaneo fuera del iPhone con otra configuración. Formato en
/// docs/coordinacion/grabaciones.md. Nada sale del iPhone si el usuario no lo comparte.
final class ScanRecording {
    /// Por partes, para que cada una se pueda adjuntar en un mensaje.
    static func parts(_ folder: URL) -> [URL] {
        (1...maxParts).map { folder.appending(path: "datos-\($0).escrec") }.filter { FileManager.default.fileExists(atPath: $0.path) }
    }

    /// Ya usada: si el usuario no la quiere, fuera.
    @MainActor static func tidy(_ folder: URL) {
        guard !ScanSettings.shared.recordData else { return }
        for f in parts(folder) { try? FileManager.default.removeItem(at: f) }
    }

    private let folder: URL
    private var file: FileHandle
    private var part = 1
    private let header: Data
    private let queue = DispatchQueue(label: "escaner.grabacion", qos: .utility, autoreleaseFrequency: .workItem)
    /// Pocos a la vez: cada foto pendiente retiene un búfer de la cámara.
    private let slots = DispatchSemaphore(value: 3)
    private let ci = CIContext(options: [.cacheIntermediates: false])
    private var lastLidar = 0.0
    private var frames = 0
    private var bytes = 0
    private let started = Date()
    private static let partBytes = 24_000_000
    private static let maxParts = 5
    /// Segundos entre dos mapas. Lo que no se graba se pierde al rehacer la malla: según se llena, mejor grabar menos a menudo que cortar.
    private var pause = 0.2
    private let lock = NSLock()

    init?(folder: URL, mode: String, voxel: Float, object: Bool, ai: Bool) {
        var info = utsname()
        uname(&info)
        let device = withUnsafeBytes(of: &info.machine) { String(cString: $0.bindMemory(to: CChar.self).baseAddress!) }
        let start: [String: Any] = ["tipo": "inicio", "app": LicensesView.version, "modelo": device, "ios": ProcessInfo.processInfo.operatingSystemVersionString,
                "modo": mode, "voxel": voxel, "objeto": object, "ia": ai, "fecha": ISO8601DateFormatter().string(from: started)]
        guard let head = Self.record(start, Data()), let f = Self.open(folder, part: 1, header: head) else { return nil }
        (self.folder, header, file, bytes) = (folder, head, f, head.count)
    }

    private static func open(_ folder: URL, part: Int, header: Data) -> FileHandle? {
        let url = folder.appending(path: "datos-\(part).escrec")
        guard FileManager.default.createFile(atPath: url.path, contents: Data("ESCREC1\n".utf8) + header), let f = try? FileHandle(forWritingTo: url) else { return nil }
        _ = try? f.seekToEnd()
        return f
    }

    private static func record(_ json: [String: Any], _ blob: Data) -> Data? {
        guard let head = try? JSONSerialization.data(withJSONObject: json) else { return nil }
        var out = Data()
        for part in [head, blob] {
            withUnsafeBytes(of: UInt32(part.count).littleEndian) { out.append(contentsOf: $0) }
            out.append(part)
        }
        return out
    }

    /// En la cola de fusión. `fused`: si la app fundió este fotograma.
    func lidar(_ frame: ARFrame, turn: Float, fused: Bool) {
        guard frame.timestamp - lastLidar >= lock.withLock({ pause }), let data = frame.sceneDepth, let conf = data.confidenceMap,
              CVPixelBufferGetWidth(conf) == CVPixelBufferGetWidth(data.depthMap) else { return }
        lastLidar = frame.timestamp
        let d = data.depthMap, (w, h) = (CVPixelBufferGetWidth(d), CVPixelBufferGetHeight(d))
        CVPixelBufferLockBaseAddress(d, .readOnly)
        CVPixelBufferLockBaseAddress(conf, .readOnly)
        var raw = Data(count: w * h * 3)
        raw.withUnsafeMutableBytes { out in
            guard let db = CVPixelBufferGetBaseAddress(d), let cb = CVPixelBufferGetBaseAddress(conf) else { return }
            let mm = out.bindMemory(to: UInt8.self)
            for y in 0..<h {
                let row = db + y * CVPixelBufferGetBytesPerRow(d)
                for x in 0..<w {
                    let v = row.load(fromByteOffset: x * 4, as: Float.self)
                    let q = v.isFinite && v > 0 ? UInt16(min(65535, (v * 1000).rounded())) : 0
                    let i = (y * w + x) * 2
                    mm[i] = UInt8(truncatingIfNeeded: q)
                    mm[i + 1] = UInt8(truncatingIfNeeded: q >> 8)
                }
                memcpy(out.baseAddress! + w * h * 2 + y * w, cb + y * CVPixelBufferGetBytesPerRow(conf), w)
            }
        }
        CVPixelBufferUnlockBaseAddress(conf, .readOnly)
        CVPixelBufferUnlockBaseAddress(d, .readOnly)
        let size = frame.camera.imageResolution
        let k = frame.camera.intrinsics.scaled(sx: Float(w) / Float(size.width), sy: Float(h) / Float(size.height))
        let json: [String: Any] = ["tipo": "lidar", "t": frame.timestamp, "pose": Self.list(frame.camera.transform), "k": [k.fx, k.fy, k.cx, k.cy],
                                   "w": w, "h": h, "fundido": fused, "turno": turn,
                                   "libre_mb": os_proc_available_memory() / 1_048_576]
        queue.async { [self] in
            // NSData usa DEFLATE sin cabecera.
            guard let packed = try? (raw as NSData).compressed(using: .zlib) as Data else { return }
            append(json, packed)
            frames += 1
        }
    }

    /// Foto reducida de un fotograma clave.
    func photo(_ frame: ARFrame) {
        guard slots.wait(timeout: .now()) == .success else { return }
        let image = CIImage(cvPixelBuffer: frame.capturedImage)
        let size = frame.camera.imageResolution, s = min(1, 1008 / max(size.width, size.height))
        let (w, h) = (Int(size.width * s), Int(size.height * s))
        let k = frame.camera.intrinsics.scaled(sx: Float(w) / Float(size.width), sy: Float(h) / Float(size.height))
        let json: [String: Any] = ["tipo": "foto", "t": frame.timestamp, "pose": Self.list(frame.camera.transform), "k": [k.fx, k.fy, k.cx, k.cy],
                                   "w": w, "h": h, "exposicion": frame.camera.exposureDuration]
        queue.async { [self] in
            defer { slots.signal() }
            let small = image.transformed(by: CGAffineTransform(scaleX: CGFloat(w) / size.width, y: CGFloat(h) / size.height))
                .cropped(to: CGRect(x: 0, y: 0, width: w, height: h))
            guard let space = CGColorSpace(name: CGColorSpace.sRGB),
                  let jpeg = ci.jpegRepresentation(of: small, colorSpace: space, options: [kCGImageDestinationLossyCompressionQuality as CIImageRepresentationOption: 0.75]) else { return }
            append(json, jpeg)
        }
    }

    func finish(aiMilliseconds: Double, fusionMilliseconds: Double) {
        queue.sync {
            append(["tipo": "fin", "segundos": Date().timeIntervalSince(started), "fotogramas": frames, "ms_ia": aiMilliseconds, "ms_fusion": fusionMilliseconds], Data())
            try? file.close()
        }
    }

    private func append(_ json: [String: Any], _ blob: Data) {
        guard let out = Self.record(json, blob) else { return }
        if bytes + out.count > Self.partBytes, !blob.isEmpty {
            // Al llenar la última parte deja de grabar.
            guard part < Self.maxParts, let next = Self.open(folder, part: part + 1, header: header) else { return }
            try? file.close()
            (file, part, bytes) = (next, part + 1, header.count)
        }
        bytes += out.count
        let used = (Double(part - 1) + Double(bytes) / Double(Self.partBytes)) / Double(Self.maxParts)
        lock.withLock { pause = used < 0.5 ? 0.2 : used < 0.75 ? 0.4 : 0.8 }
        try? file.write(contentsOf: out)
    }

    private static func list(_ m: simd_float4x4) -> [Float] {
        [m.columns.0, m.columns.1, m.columns.2, m.columns.3].flatMap { [$0.x, $0.y, $0.z, $0.w] }
    }
}
