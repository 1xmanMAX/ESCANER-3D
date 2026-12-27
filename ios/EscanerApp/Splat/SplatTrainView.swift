import SwiftUI

struct SplatTrainView: View {
    let scanFolder: URL
    @State private var trainer = SplatTrainer()
    @State private var preset: SplatTrainer.Preset = .standard
    @State private var prune = true
    @State private var guide = false
    @State private var isolation = Isolation.none
    @State private var picking = false
    @State private var picked = false

    enum Isolation: String, CaseIterable, Identifiable {
        case none, automatic, tap
        var id: String { rawValue }
        var label: String {
            switch self {
            case .none: "Escena completa"
            case .automatic: "Objeto principal (automático)"
            case .tap: "Objeto que yo toque"
            }
        }
        static var available: [Isolation] { ObjectSegmenter.isAvailable ? allCases : [.none, .automatic] }
    }
    @State private var masking: Double?
    @State private var preparing: Task<Void, Never>?

    var body: some View {
        Form {
            Section {
                Picker("Calidad", selection: $preset) {
                    ForEach(SplatTrainer.Preset.allCases) { Text($0.label).tag($0) }
                }
                Toggle("Eliminar «floaters» con la nube LiDAR", isOn: $prune)
                Toggle("Guiar la geometría con el LiDAR (experimental, más lento)", isOn: $guide)
                Picker("Qué entrenar", selection: $isolation) {
                    ForEach(Isolation.available) { Text($0.label).tag($0) }
                }
                if isolation == .tap {
                    Button(picked ? "Objeto elegido · cambiar" : "Elegir el objeto en la malla") { picking = true }
                }
                if let masking { ProgressView("Generando máscaras…", value: masking) }
            } footer: {
                Text("Entrena en el iPhone con Brush (GPU). Las poses vienen de ARKit y la semilla del LiDAR, así que no hace falta calcular la estructura desde cero. Mantén el iPhone conectado y sin bloquear.\n\nSe ve bien desde donde se grabó: pasa despacio por todo lo que quieras enseñar. Es para mirar, no para medir.")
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
                    if trainer.checking { Label("Buscando zonas que no se parecen a las fotos…", systemImage: "eye").font(.caption).foregroundStyle(.secondary) }
                    if !trainer.weakZones.isEmpty {
                        Text("Aquí el resultado no se parece a las fotos. Para arreglarlo, vuelve a pasar despacio por ahí en otro escaneo.").font(.caption).foregroundStyle(.secondary)
                        ForEach(trainer.weakZones) { z in
                            NavigationLink("Ver zona \(z.id) · unos \(Int((z.size * 100).rounded())) cm") {
                                SplatViewerScreen(url: url, start: SplatCamera(lookingAt: z.center, from: z.eye))
                            }
                        }
                    }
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
        .sheet(isPresented: $picking) {
            NavigationStack { ObjectPickerView(scanFolder: scanFolder) { picked = true } }
        }
        .onDisappear {
            preparing?.cancel()
            trainer.cancel()
            UIApplication.shared.isIdleTimerDisabled = false
        }
        // iOS suspende la GPU en segundo plano: evitar que la pantalla se bloquee mientras entrena.
        .onChange(of: trainer.state) { _, s in UIApplication.shared.isIdleTimerDisabled = (s == .running) }
    }

    private func start() {
        preparing = Task {
            let dataset = scanFolder.appending(path: "dataset")
            let masks = dataset.appending(path: "masks")
            switch isolation {
            case .tap:
                guard picked else { picking = true; return }
            case .automatic:
                masking = 0
                _ = try? await ObjectMasker.generateMasks(images: dataset.appending(path: "images"), masks: masks) { p in
                    Task { @MainActor in masking = p }
                }
                masking = nil
            case .none:
                try? FileManager.default.removeItem(at: masks) // escena completa: sin máscaras
            }
            guard !Task.isCancelled else { return }
            trainer.start(scanFolder: scanFolder, preset: preset, pruneWithLiDAR: prune, useLiDARGuide: guide)
        }
    }
}
