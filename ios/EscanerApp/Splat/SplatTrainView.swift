import SwiftUI

struct SplatTrainView: View {
    let scanFolder: URL
    @State private var trainer = SplatTrainer()
    @State private var preset: SplatTrainer.Preset = .standard
    @State private var prune = true
    @State private var guide = true
    @State private var isolateObject = false
    @State private var masking: Double?

    var body: some View {
        Form {
            Section {
                Picker("Calidad", selection: $preset) {
                    ForEach(SplatTrainer.Preset.allCases) { Text($0.label).tag($0) }
                }
                Toggle("Eliminar «floaters» con la nube LiDAR", isOn: $prune)
                Toggle("Guiar la geometría con el LiDAR (más precisión)", isOn: $guide)
                Toggle("Aislar el objeto (máscaras de Vision)", isOn: $isolateObject)
                if let masking { ProgressView("Generando máscaras…", value: masking) }
            } footer: {
                Text("Entrena en el iPhone con Brush (GPU). Las poses vienen de ARKit y la semilla del LiDAR, así que no hace falta calcular la estructura desde cero. Mantén el iPhone conectado y sin bloquear.")
            }
            Section {
                switch trainer.state {
                case .running:
                    VStack(alignment: .leading, spacing: 6) {
                        Text(trainer.stageText)
                        ProgressView(value: trainer.fraction)
                        Text("Paso \(trainer.progress.iter)/\(trainer.progress.total) · \(trainer.progress.num_splats) gaussianas · \(Int(trainer.progress.elapsed_s)) s")
                            .font(.caption.monospacedDigit()).foregroundStyle(.secondary)
                    }
                    Button("Cancelar", role: .destructive) { trainer.cancel() }
                case .finished(let url):
                    Label("Listo", systemImage: "checkmark.circle.fill").foregroundStyle(.green)
                    if let s = trainer.pruneStats {
                        Text("Poda LiDAR: \(s.kept) de \(s.total) gaussianas conservadas (\(s.removed_far) flotantes, \(s.removed_transparent) transparentes).")
                            .font(.caption)
                    }
                    NavigationLink("Ver Gaussian Splat") { SplatViewerScreen(url: url) }
                    if let m = trainer.fineMesh {
                        NavigationLink("Ver malla fina (desde las fotos)") { MeshResultView(result: ScanResult(mesh: m, folder: scanFolder)) }
                    }
                    ShareLink("Compartir PLY", item: url)
                    Button("Entrenar de nuevo") { start() }
                case .failed(let msg):
                    Text("Error: \(msg)").foregroundStyle(.red).font(.callout)
                    Button("Reintentar") { start() }
                case .cancelled:
                    Text("Cancelado")
                    Button("Empezar") { start() }
                case .idle:
                    Button("Entrenar Gaussian Splat") { start() }
                        .disabled(!FileManager.default.fileExists(atPath: scanFolder.appending(path: "dataset/sparse/0/images.txt").path))
                }
            }
        }
        .navigationTitle("Gaussian Splatting")
        .onDisappear { if trainer.state == .running { trainer.cancel() } }
        // iOS suspende la GPU en segundo plano: evitar que la pantalla se bloquee mientras entrena.
        .onChange(of: trainer.state) { _, s in UIApplication.shared.isIdleTimerDisabled = (s == .running) }
    }

    private func start() {
        Task {
            let dataset = scanFolder.appending(path: "dataset")
            let masks = dataset.appending(path: "masks")
            if isolateObject {
                masking = 0
                _ = try? await ObjectMasker.generateMasks(images: dataset.appending(path: "images"), masks: masks) { p in
                    Task { @MainActor in masking = p }
                }
                masking = nil
            } else {
                try? FileManager.default.removeItem(at: masks) // escena completa: sin máscaras
            }
            trainer.start(scanFolder: scanFolder, preset: preset, pruneWithLiDAR: prune, useLiDARGuide: guide)
        }
    }
}
