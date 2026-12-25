import Foundation
import MetricKit

/// Si la app se cierra de golpe: apaga la profundidad IA cuando era lo que estaba en marcha, y guarda los informes de
/// cierre que da iOS para poder enviarlos. Nada sale del iPhone solo.
final class Diagnostics: NSObject, MXMetricManagerSubscriber {
    static let shared = Diagnostics()
    private static let key = "aiRunning"

    static var folder: URL { URL.documentsDirectory.appending(path: "Diagnosticos", directoryHint: .isDirectory) }
    static var reports: [URL] {
        ((try? FileManager.default.contentsOfDirectory(at: folder, includingPropertiesForKeys: nil)) ?? []).sorted { $0.path < $1.path }
    }

    /// Mientras la red trabaja. Se borra al salir de la pantalla o al dejar la app: si al abrir sigue puesta, es que se cerró con ella.
    static func aiRunning(_ on: Bool) { UserDefaults.standard.set(on, forKey: key) }

    /// Al abrir la app, antes de cargar nada.
    @MainActor func start() {
        MXMetricManager.shared.add(self)
        if UserDefaults.standard.bool(forKey: Self.key) {
            Self.aiRunning(false)
            ScanSettings.shared.aiDepth = false
            ScanSettings.shared.aiCrashed = true
        }
    }

    func didReceive(_ payloads: [MXDiagnosticPayload]) {
        try? FileManager.default.createDirectory(at: Self.folder, withIntermediateDirectories: true)
        for p in payloads {
            let name = "cierre-\(Int(p.timeStampEnd.timeIntervalSince1970)).json"
            try? p.jsonRepresentation().write(to: Self.folder.appending(path: name))
        }
    }

    func didReceive(_ payloads: [MXMetricPayload]) {
        // Dice cuántas veces cerró iOS la app por memoria.
        try? FileManager.default.createDirectory(at: Self.folder, withIntermediateDirectories: true)
        if let p = payloads.last { try? p.jsonRepresentation().write(to: Self.folder.appending(path: "uso.json")) }
    }
}
