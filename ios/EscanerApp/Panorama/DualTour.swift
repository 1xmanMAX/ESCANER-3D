import EscanerCore
import Foundation
import simd
import UIKit

/// Recorrido 360 con las dos cámaras a la vez: la ultra gran angular abarca, la principal pone el detalle y la posición sale de nuestra odometría, no de ARKit.
@MainActor @Observable final class DualTour {
    let camera: DualCamera
    private(set) var photos = 0
    /// Lo que hay que decirle a quien graba. nil = todo va bien.
    private(set) var warning: String?
    private(set) var stopped: String?
    @ObservationIgnored let folder = ScanStorage.newScanFolder(prefix: "recorrido")
    @ObservationIgnored private let recorder: DualRecorder
    @ObservationIgnored private let odometry: Odometry
    @ObservationIgnored private var closed = false

    /// nil si este iPhone no puede: entonces, con ARKit y una cámara.
    static func open() async -> DualTour? {
        guard DualCamera.isSupported else { return nil }
        let camera = DualCamera()
        let ok = await Task.detached(priority: .userInitiated) { () -> Bool in
            do { try camera.open(photos: true); camera.start(); return true } catch { return false }
        }.value
        guard ok, let odometry = Odometry(extrinsics: camera.extrinsics) else {
            if ok { Task.detached { camera.stop() } }
            return nil
        }
        return DualTour(camera, odometry)
    }

    private init(_ camera: DualCamera, _ odometry: Odometry) {
        (self.camera, self.odometry) = (camera, odometry)
        recorder = DualRecorder(folder: folder, camera: camera)
    }

    /// Un disparo en marcha: que no se mueva.
    private(set) var shooting = false
    /// Intrínsecos y tamaño de la ultra gran angular, para poner los puntos sobre su imagen.
    @ObservationIgnored private(set) var ultra: (k: simd_float3x3, size: CGSize)?

    /// Las dos fotos, a la vez. true si se han guardado.
    func shoot() async -> Bool {
        guard !shooting, !closed else { return false }
        shooting = true
        defer { shooting = false }
        let (camera, r) = (camera, recorder)
        guard camera.takesPhotos else {
            let before = camera.queue.sync { () -> Int in r.takeNext(); return r.photos }
            for _ in 0..<20 {
                try? await Task.sleep(for: .milliseconds(50))
                if camera.queue.sync(execute: { r.photos }) > before { return true }
            }
            return false
        }
        guard let s = await camera.shoot(), !closed else { return false }
        return camera.queue.sync { r.shot(s) }
    }

    /// `onPose`: posición, tiempo y velocidad de giro, unas quince veces por segundo.
    func start(_ onPose: @escaping @MainActor (simd_float4x4, TimeInterval, Float) -> Void) {
        UIApplication.shared.isIdleTimerDisabled = true
        camera.onStop = { [weak self] m in MainActor.assumeIsolated { self?.stopped = m } }
        let (r, odo, camera) = (recorder, odometry, camera)
        // Un momento para que la exposición y el blanco se asienten.
        Task {
            try? await Task.sleep(for: .milliseconds(900))
            guard !closed else { return }
            // Enfocar en cada foto: con el foco fijo, lo que no esté a la misma distancia que al empezar sale borroso.
            camera.lockLook(exposure: false, focus: false)
            camera.queue.async { [weak self] in
                r.manual = true
                var speed: Float = 0
                camera.onMotion = { m in
                    r.motion(m)
                    odo.add(m)
                    speed = simd_length(m.rotation)
                }
                camera.onFrame = { f in
                    let pose = odo.add(f)
                    r.add(f)
                    guard let pose else { return }
                    let (n, turn) = (r.photos, speed), lens = (f.ultraK, CGSize(width: CVPixelBufferGetWidth(f.ultra), height: CVPixelBufferGetHeight(f.ultra)))
                    Task { @MainActor [weak self] in
                        guard let self, !closed else { return }
                        ultra = lens
                        let text = turn > 0.9 ? "Muévete más despacio" : pose.state == .lost ? "He perdido la posición: vuelve a mirar hacia donde ya has estado" : pose.state == .unsure ? "Ve despacio: cuesta ver dónde estás" : nil
                        if warning != text { warning = text }
                        if photos != n { photos = n }
                        if pose.state != .starting { onPose(pose.camera, pose.time, turn) }
                    }
                }
            }
        }
    }

    func close() {
        guard !closed else { return }
        closed = true
        UIApplication.shared.isIdleTimerDisabled = false
        let camera = camera
        Task.detached {
            camera.queue.sync { (camera.onFrame, camera.onMotion) = (nil, nil) }
            camera.stop()
        }
    }

    /// Suelta las cámaras, corrige las poses con todo a la vez y deja el escaneo como los demás: fotos, poses y malla. Texto = por qué no.
    func finish() async -> Result<ScanMesh, PhotoTexture.Failure> {
        closed = true
        let (camera, odo, r, folder) = (camera, odometry, recorder, folder)
        let result = await Task.detached(priority: .userInitiated) { () -> Result<ScanMesh, PhotoTexture.Failure> in
            camera.queue.sync { (camera.onFrame, camera.onMotion) = (nil, nil) }
            camera.stop()
            let poses = odo.finish()
            r.write(poses)
            r.finish()
            return Self.build(folder, r, Track(poses), camera.extrinsics)
        }.value
        UIApplication.shared.isIdleTimerDisabled = false
        return result
    }

    /// Las poses, a cualquier hora.
    struct Track {
        private let all: [Odometry.Pose]
        init(_ poses: [Odometry.Pose]) { all = poses.filter { $0.state == .good || $0.state == .unsure }.sorted { $0.time < $1.time } }
        /// nil si no hay ninguna fiable cerca.
        func at(_ t: TimeInterval) -> simd_float4x4? {
            var (lo, hi) = (0, all.count)
            while lo < hi { let m = (lo + hi) / 2; if all[m].time < t { lo = m + 1 } else { hi = m } }
            let before = lo > 0 ? all[lo - 1] : nil, after = lo < all.count ? all[lo] : nil
            guard let a = before ?? after, let b = after ?? before, abs(a.time - t) < 0.25, abs(b.time - t) < 0.25 else { return nil }
            let k = b.time > a.time ? Float(max(0, min(1, (t - a.time) / (b.time - a.time)))) : 0
            var m = simd_float4x4(simd_slerp(simd_quatf(a.camera), simd_quatf(b.camera), k))
            m.columns.3 = simd_mix(a.camera.columns.3, b.camera.columns.3, SIMD4(repeating: k))
            return m
        }
    }

    private nonisolated static func build(_ folder: URL, _ r: DualRecorder, _ track: Track, _ extrinsics: simd_float4x4?) -> Result<ScanMesh, PhotoTexture.Failure> {
        func fail(_ m: String) -> Result<ScanMesh, PhotoTexture.Failure> { .failure(.init(message: m)) }
        guard let table = try? String(contentsOf: r.folder.appending(path: "tomas.csv"), encoding: .utf8), let scanner = RustScanner(voxelSize: 0.02) else { return fail("No se ha podido leer lo grabado.") }
        var keyframes: [KeyframeRecorder.Keyframe] = [], placed = 0, total = 0
        for row in table.split(separator: "\n").dropFirst() {
            let c = row.split(separator: ",", omittingEmptySubsequences: false), v = c.dropFirst().prefix(10).compactMap { Double($0) }
            guard c.count == 12, v.count == 10 else { continue }
            total += 1
            guard let pose = track.at(v[0]) else { continue }
            placed += 1
            let name = String(format: "%05d", Int(c[0]) ?? 0), k = v[2...].map { Float($0) }
            autoreleasepool { scanner.integrate(r.folder.appending(path: "prof/\(name).f16"), k: (k[0], k[1], k[2], k[3]), photo: SIMD2(Float(r.size.width), Float(r.size.height)), pose: pose) }
            guard c[11] == "P" else { continue }
            keyframes.append(.init(name: name + ".jpg", camToWorld: Pose.arkitToOpenCV(pose), fx: k[0], fy: k[1], cx: k[2], cy: k[3], width: Int(r.size.width), height: Int(r.size.height)))
            // La ultra gran angular va fija a la principal, pero dispara en otro instante.
            if let e = extrinsics, let then = track.at(v[1]) {
                keyframes.append(.init(name: "u\(name).jpg", camToWorld: Pose.arkitToOpenCV(then) * e.inverse, fx: k[4], fy: k[5], cx: k[6], cy: k[7], width: Int(r.ultraSize.width), height: Int(r.ultraSize.height)))
            }
        }
        for f in r.full {
            guard let pose = track.at(f.time), let then = track.at(f.ultraTime) else { continue }
            keyframes.append(.init(name: f.name + ".jpg", camToWorld: Pose.arkitToOpenCV(pose), fx: f.k.fx, fy: f.k.fy, cx: f.k.cx, cy: f.k.cy, width: Int(f.size.width), height: Int(f.size.height)))
            if let e = extrinsics {
                keyframes.append(.init(name: "u\(f.name).jpg", camToWorld: Pose.arkitToOpenCV(then) * e.inverse, fx: f.ultraK.fx, fy: f.ultraK.fy, cx: f.ultraK.cx, cy: f.ultraK.cy,
                                       width: Int(f.ultraSize.width), height: Int(f.ultraSize.height)))
            }
        }
        guard total > 0, placed * 3 > total * 2 else { return fail("No se ha podido seguir la posición del iPhone. Prueba con más luz y girando más despacio.") }
        let dataset = folder.appending(path: "dataset")
        try? FileManager.default.createDirectory(at: dataset, withIntermediateDirectories: true)
        do {
            try FileManager.default.moveItem(at: r.folder.appending(path: "images"), to: dataset.appending(path: "images"))
            try KeyframeRecorder.write(keyframes, to: dataset)
        } catch { return fail(error.localizedDescription) }
        guard let mesh = scanner.extractMesh(), mesh.triangleCount > 0 else { return fail("No se ha medido ninguna superficie. Vuelve a intentarlo más despacio.") }
        try? mesh.export(to: folder.appending(path: "malla.ply"), format: .meshPLY)
        // Lo grabado en crudo solo sirve para mejorar la app: se guarda si se ha pedido en el Laboratorio.
        if !ScanSettings.shared.saveTrainingData { try? FileManager.default.removeItem(at: r.folder) }
        return .success(mesh)
    }
}

extension RustScanner {
    /// Funde una profundidad guardada por `DualRecorder`. `k`: intrínsecos de la foto principal, de tamaño `photo`. `pose`: como la de ARKit.
    func integrate(_ file: URL, k: (Float, Float, Float, Float), photo: SIMD2<Float>, pose: simd_float4x4) {
        guard let data = try? Data(contentsOf: file), data.count > 8 else { return }
        let (w, h) = data.withUnsafeBytes { (Int($0.loadUnaligned(fromByteOffset: 0, as: UInt32.self)), Int($0.loadUnaligned(fromByteOffset: 4, as: UInt32.self))) }
        guard w > 2, h > 2, w < 4096, h < 4096, data.count == 8 + w * h * 2 else { return }
        let raw = data.withUnsafeBytes { b in (0..<w * h).map { Float(b.loadUnaligned(fromByteOffset: 8 + $0 * 2, as: Float16.self)) } }
        // Sin filtrar, en los bordes el LiDAR deja puntos a medio camino entre lo de delante y lo de detrás.
        var depth = [Float](repeating: 0, count: w * h)
        for y in 1..<h - 1 {
            for x in 1..<w - 1 {
                let i = y * w + x, d = raw[i]
                guard d > 0 else { continue }
                let jump = max(abs(raw[i - 1] - d), abs(raw[i + 1] - d), abs(raw[i - w] - d), abs(raw[i + w] - d))
                if jump < 0.05 * d + 0.01 { depth[i] = d }
            }
        }
        let (sx, sy) = (Float(w) / photo.x, Float(h) / photo.y)
        depth.withUnsafeBufferPointer { p in
            var f = EscDepthFrame()
            f.depth = p.baseAddress
            (f.width, f.height, f.depth_stride) = (UInt32(w), UInt32(h), UInt32(w * 4))
            f.intrinsics = EscIntrinsics(fx: k.0 * sx, fy: k.1 * sy, cx: k.2 * sx, cy: k.3 * sy)
            Pose.setCamToWorld(&f, Pose.arkitToOpenCV(pose))
            _ = esc_scanner_integrate(pointer, &f)
        }
    }
}
