// La fotogrametría de Apple sobre una carpeta, para comparar:  swiftc -O apple_foto.swift -o apple_foto && ./apple_foto images/ salida/
// Escribe salida/poses.json (nombre → 16 números por columnas, cámara de RealityKit → mundo) y salida/modelo.obj. Sale con 3 si este Mac no la admite.
import Foundation
import RealityKit

let a = CommandLine.arguments, ent = URL(fileURLWithPath: a[1]), sal = URL(fileURLWithPath: a[2])
guard PhotogrammetrySession.isSupported else { print("PhotogrammetrySession no funciona en esta máquina"); exit(3) }
var c = PhotogrammetrySession.Configuration(); c.sampleOrdering = .sequential; c.isObjectMaskingEnabled = false
let t = Date(), s = try PhotogrammetrySession(input: ent, configuration: c), obj = sal.appendingPathComponent("obj", isDirectory: true)
try FileManager.default.createDirectory(at: obj, withIntermediateDirectories: true)
try s.process(requests: [.poses, .modelFile(url: obj, detail: .full)])
for try await o in s.outputs {
    switch o {
    case .requestComplete(_, .poses(let p)):
        var d: [String: [Float]] = [:]
        for (id, q) in p.posesBySample { if let u = p.urlsBySample[id] { let m = q.transform.matrix; d[u.lastPathComponent] = (0..<4).flatMap { k in (0..<4).map { m[k][$0] } } } }
        try JSONSerialization.data(withJSONObject: d).write(to: sal.appendingPathComponent("poses.json")); print("poses: \(d.count) en \(Int(-t.timeIntervalSinceNow)) s")
    case .requestError(let r, let e): print("error en \(r): \(e)")
    case .processingComplete:
        if let f = try FileManager.default.contentsOfDirectory(at: obj, includingPropertiesForKeys: nil).first(where: { $0.pathExtension == "obj" }) { try FileManager.default.moveItem(at: f, to: sal.appendingPathComponent("modelo.obj")) }
        print("todo en \(Int(-t.timeIntervalSinceNow)) s"); exit(0)
    default: break
    }
}
