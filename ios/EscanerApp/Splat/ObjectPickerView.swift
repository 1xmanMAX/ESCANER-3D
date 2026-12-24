import SwiftUI
import simd

/// Elegir el objeto que se quiere aislar tocándolo en la malla del escaneo.
struct ObjectPickerView: View {
    let scanFolder: URL
    var onDone: () -> Void
    @Environment(\.dismiss) private var dismiss
    @State private var scan: RustScanner?
    @State private var mesh: ScanMesh?
    @State private var object: ScanMesh?
    @State private var version = 0
    @State private var message = "Toca el objeto que quieres aislar"
    @State private var progress: Double?

    var body: some View {
        VStack(spacing: 0) {
            if let shown = object ?? mesh {
                PointPickerView(mesh: shown, points: []) { tap in
                    if object == nil { select(tap) }
                }
                .id(version)
            } else {
                ProgressView("Cargando el escaneo…").frame(maxHeight: .infinity)
            }
            VStack(spacing: 12) {
                Text(message).font(.callout).multilineTextAlignment(.center)
                if let progress { ProgressView(value: progress) }
                if object != nil {
                    HStack {
                        Button("Elegir otro") { object = nil; version += 1; message = "Toca el objeto que quieres aislar" }
                            .buttonStyle(.bordered)
                        Button("Recortar en las fotos", action: cut).buttonStyle(.borderedProminent)
                    }
                    .disabled(progress != nil)
                }
            }
            .padding()
        }
        .navigationTitle("Aislar objeto")
        .interactiveDismissDisabled(progress != nil)
        .task {
            let url = scanFolder.appending(path: "tsdf.bin")
            let loaded = await Task.detached { () -> (RustScanner, ScanMesh)? in
                guard let s = RustScanner.load(url, voxelSize: 0), let m = s.extractMesh() else { return nil }
                return (s, m)
            }.value
            if let loaded { (scan, mesh) = loaded } else { message = ObjectSegmenter.Failure.noScan.localizedDescription }
        }
    }

    private func select(_ tap: SIMD3<Double>) {
        guard let mesh else { return }
        do {
            object = try ObjectSegmenter.object(in: mesh, tap: tap, voxel: ScanSettings.shared.quality.voxelSize)
            version += 1
            message = "¿Es este el objeto?"
        } catch { message = error.localizedDescription }
    }

    private func cut() {
        guard let object, let scan else { return }
        progress = 0
        let dataset = scanFolder.appending(path: "dataset")
        Task.detached {
            let result = Result {
                try ObjectSegmenter.generateMasks(object: object, scan: scan, dataset: dataset) { p in
                    Task { @MainActor in progress = p }
                }
            }
            await MainActor.run {
                progress = nil
                switch result {
                case .success: onDone(); dismiss()
                case .failure(let e): message = e.localizedDescription
                }
            }
        }
    }
}
