import Accelerate
import CoreVideo
import EscanerCore
import simd

/// Dónde está el iPhone y hacia dónde mira, calculado por el núcleo con el giroscopio, el LiDAR y las dos cámaras (core/include/odometria.h).
/// Se usa desde una sola cola.
final class Odometry {
    enum State: Int32 { case starting = 0, good = 1, unsure = 2, lost = 3 }
    struct Pose {
        let time: TimeInterval
        /// Como `ARFrame.camera.transform`.
        let camera: simd_float4x4
        let state: State
    }

    private let handle: OpaquePointer
    private var lastTime: TimeInterval = 0
    /// Memoria para reducir las imágenes, reutilizada.
    private var small = (wide: [UInt8](), ultra: [UInt8]())
    private static let width = 640

    init?(extrinsics: simd_float4x4?) {
        let made: OpaquePointer?
        if var e = extrinsics {
            made = withUnsafeBytes(of: &e) { esc_odo_new($0.bindMemory(to: Float.self).baseAddress) }
        } else {
            made = esc_odo_new(nil)
        }
        guard let made else { return nil }
        handle = made
    }

    deinit { esc_odo_free(handle) }

    func add(_ m: MotionSample) {
        var s = EscOdoImu()
        s.tiempo = m.time
        s.giro = (m.rotation.x, m.rotation.y, m.rotation.z)
        s.gravedad = (m.gravity.x, m.gravity.y, m.gravity.z)
        s.aceleracion = (m.acceleration.x, m.acceleration.y, m.acceleration.z)
        _ = esc_odo_imu(handle, &s, 1)
    }

    /// Quince por segundo; los demás se saltan (nil).
    func add(_ f: DualFrame) -> Pose? {
        guard f.time - lastTime > 0.055 else { return nil }
        lastTime = f.time
        guard let wide = Self.gray(f.wide, f.wideK, &small.wide), let ultra = Self.gray(f.ultra, f.ultraK, &small.ultra) else { return nil }
        CVPixelBufferLockBaseAddress(f.depth, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(f.depth, .readOnly) }
        guard let base = CVPixelBufferGetBaseAddress(f.depth) else { return nil }
        let (w, h) = (CVPixelBufferGetWidth(f.depth), CVPixelBufferGetHeight(f.depth))
        let sx = Float(w) / Float(CVPixelBufferGetWidth(f.wide)), sy = Float(h) / Float(CVPixelBufferGetHeight(f.wide))
        var out = EscOdoPose()
        let state = small.wide.withUnsafeBufferPointer { a in small.ultra.withUnsafeBufferPointer { b -> Int32 in
            var g = EscOdoFotograma()
            g.tiempo = f.time
            g.profundidad = UnsafePointer(base.assumingMemoryBound(to: Float.self))
            (g.prof_ancho, g.prof_alto, g.prof_paso) = (UInt32(w), UInt32(h), UInt32(CVPixelBufferGetBytesPerRow(f.depth)))
            g.prof_k = f.wideK.scaled(sx: sx, sy: sy)
            g.principal = EscOdoImagen(gris: a.baseAddress, ancho: wide.w, alto: wide.h, paso: wide.w, k: wide.k, tiempo: f.time)
            g.ultra = EscOdoImagen(gris: b.baseAddress, ancho: ultra.w, alto: ultra.h, paso: ultra.w, k: ultra.k, tiempo: f.ultraTime)
            return esc_odo_fotograma(handle, &g, &out)
        } }
        guard state >= 0 else { return nil }
        return Self.pose(out)
    }

    /// Último ajuste con todo a la vez, y las poses ya corregidas. Bloqueante.
    func finish() -> [Pose] {
        _ = esc_odo_terminar(handle)
        return poses()
    }

    /// Lo escaneado hasta ahora, a 2 cm y ya corregido. Una vez por segundo, en la cola de los fotogramas.
    func mesh() -> ScanMesh? { esc_odo_malla(handle).map { ScanMesh(handle: $0) } }

    /// La malla final, con todo ajustado a la vez. Después, solo `poses()`. Bloqueante. nil sin texto = cancelado.
    func fuse(object: Bool, _ step: PhotoTexture.Progress, _ info: inout EscRehaceInforme) -> (ScanMesh?, String) {
        var out: OpaquePointer?, error = [CChar](repeating: 0, count: 512)
        let code = withExtendedLifetime(step) {
            esc_odo_funde(handle, 0, object ? 1 : 0, { v, user in Unmanaged<PhotoTexture.Progress>.fromOpaque(user!).takeUnretainedValue().report(Double(v)) ? 1 : 0 },
                          Unmanaged.passUnretained(step).toOpaque(), &out, &info, &error, error.count)
        }
        return (code == 0 ? out.map { ScanMesh(handle: $0) } : nil, code == 1 ? "" : String(cString: error))
    }

    /// Todas, ya corregidas.
    func poses() -> [Pose] {
        let n = esc_odo_poses(handle, nil, 0)
        guard n > 0 else { return [] }
        var all = [EscOdoPose](repeating: EscOdoPose(), count: Int(n))
        let got = esc_odo_poses(handle, &all, UInt32(n))
        return all.prefix(Int(max(0, min(got, n)))).map(Self.pose)
    }

    private static func pose(_ p: EscOdoPose) -> Pose {
        var p = p, m = matrix_identity_float4x4
        withUnsafeMutableBytes(of: &m) { dst in withUnsafeBytes(of: &p.pose) { dst.copyMemory(from: $0) } }
        return Pose(time: p.tiempo, camera: m, state: State(rawValue: p.estado) ?? .starting)
    }

    /// Plano de luz a 640 de ancho, y sus intrínsecos.
    private static func gray(_ image: CVPixelBuffer, _ k: simd_float3x3, _ out: inout [UInt8]) -> (w: UInt32, h: UInt32, k: EscIntrinsics)? {
        CVPixelBufferLockBaseAddress(image, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(image, .readOnly) }
        guard let base = CVPixelBufferGetBaseAddressOfPlane(image, 0) else { return nil }
        let (w, h) = (CVPixelBufferGetWidthOfPlane(image, 0), CVPixelBufferGetHeightOfPlane(image, 0)), height = Self.width * h / w
        if out.count != Self.width * height { out = [UInt8](repeating: 0, count: Self.width * height) }
        var from = vImage_Buffer(data: base, height: vImagePixelCount(h), width: vImagePixelCount(w), rowBytes: CVPixelBufferGetBytesPerRowOfPlane(image, 0))
        let ok = out.withUnsafeMutableBytes { b -> Bool in
            var to = vImage_Buffer(data: b.baseAddress, height: vImagePixelCount(height), width: vImagePixelCount(Self.width), rowBytes: Self.width)
            return vImageScale_Planar8(&from, &to, nil, vImage_Flags(kvImageNoFlags)) == kvImageNoError
        }
        return ok ? (UInt32(Self.width), UInt32(height), k.scaled(sx: Float(Self.width) / Float(w), sy: Float(height) / Float(h))) : nil
    }
}
