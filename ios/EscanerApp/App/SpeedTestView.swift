import CoreML
import SwiftUI

/// Mide en este iPhone cuánto tarda la profundidad IA en cada procesador y deja puesto el más rápido.
struct SpeedTestView: View {
    private struct Row: Identifiable { let id = UUID(); let units: AIUnits, load: Double, run: Double? }
    @State private var rows: [Row] = []
    @State private var fusion: Double?
    @State private var running = ""
    @State private var settings = ScanSettings.shared

    var body: some View {
        Form {
            Section {
                Button("Empezar") { Task { await run() } }.disabled(!running.isEmpty)
                if !running.isEmpty { HStack { ProgressView(); Text(running) } }
            } footer: {
                Text("Tarda entre unos segundos y un par de minutos. La primera vez incluye preparar el modelo para el chip. Haz una captura del resultado.")
            }
            Section("Profundidad IA") {
                ForEach(rows) { r in
                    LabeledContent(r.units.label) {
                        Text(String(format: "carga %.1f s · ", r.load) + (r.run.map { String(format: "%.0f ms por foto", $0 * 1000) } ?? "falla")).monospacedDigit()
                    }
                }
                LabeledContent("En uso", value: settings.aiUnits.label)
            }
            if let fusion {
                Section("Fusión en el núcleo Rust") { LabeledContent("Un fotograma a 1008×756", value: String(format: "%.0f ms", fusion * 1000)) }
            }
            Section("Dispositivo") {
                LabeledContent("Modelo", value: Self.device)
                LabeledContent("iOS", value: UIDevice.current.systemVersion)
                LabeledContent("Memoria", value: ByteCountFormatter.string(fromByteCount: Int64(ProcessInfo.processInfo.physicalMemory), countStyle: .memory))
            }
        }
        .navigationTitle("Prueba de velocidad")
        .navigationBarTitleDisplayMode(.inline)
    }

    private func run() async {
        rows = []
        guard let kind = DepthEnhancer.kind(voxelSize: settings.quality.voxelSize) else { running = ""; return }
        for units in AIUnits.allCases {
            running = "Probando \(units.label)…"
            let row = await Task.detached(priority: .userInitiated) { () -> Row in
                let t0 = CFAbsoluteTimeGetCurrent()
                let e = DepthEnhancer(kind: kind, units: units.coreML)
                return Row(units: units, load: CFAbsoluteTimeGetCurrent() - t0, run: e?.benchmark())
            }.value
            rows.append(row)
        }
        if let best = rows.filter({ $0.run != nil }).min(by: { $0.run! < $1.run! }) { settings.aiUnits = best.units }
        running = "Probando la fusión…"
        fusion = await Task.detached(priority: .userInitiated) { RustScanner.benchmark() }.value
        running = ""
    }

    private static let device: String = {
        var info = utsname()
        uname(&info)
        return withUnsafeBytes(of: &info.machine) { String(cString: $0.bindMemory(to: CChar.self).baseAddress!) }
    }()
}
