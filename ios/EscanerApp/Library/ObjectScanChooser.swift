import SwiftUI

/// Un objeto se escanea de dos maneras según cómo sea, no según la tecnología: lo que se puede rodear, con la captura guiada de Apple, que en un
/// iPhone real coloca muy bien las fotos y va rápida; lo grande, liso o que no se puede rodear, con LiDAR + fotos.
struct ObjectScanChooser: View {
    private enum Way: Hashable { case around, big }
    @State private var way: Way?
    @State private var asked = false

    var body: some View {
        VStack(spacing: 16) {
            Text("¿Cómo es?").font(.title2.bold())
            option(.around, "Lo puedo rodear entero", "Una taza, un zapato, una figura, un peluche. Te guía paso a paso.", "arrow.triangle.2.circlepath.camera.fill", .blue)
            option(.big, "Es grande, liso o está contra la pared", "Un portátil, un monitor, una mesa, un armario.", "laptopcomputer", .teal)
            Spacer()
        }
        .padding()
        .navigationTitle("Escanear un objeto")
        .navigationBarTitleDisplayMode(.inline)
        .navigationDestination(item: $way) { w in
            switch w {
            case .around: Lazy { ObjectCaptureFlowView() }
            case .big: Lazy { LiDARScanView(recordKeyframes: true, object: true) }
            }
        }
        // Sin captura guiada no hay nada que elegir.
        .task { if !asked, !ObjectCaptureFlowView.isSupported { way = .big }; asked = true }
    }

    private func option(_ w: Way, _ title: String, _ detail: String, _ symbol: String, _ color: Color) -> some View {
        Button { way = w } label: {
            HStack(spacing: 16) {
                Image(systemName: symbol).font(.title).foregroundStyle(.white).frame(width: 64, height: 64).background(color.gradient, in: RoundedRectangle(cornerRadius: 16)).accessibilityHidden(true)
                VStack(alignment: .leading, spacing: 4) {
                    Text(title).font(.headline)
                    Text(detail).font(.subheadline).foregroundStyle(.secondary)
                }
                .multilineTextAlignment(.leading)
                Spacer(minLength: 0)
            }
            .padding(16)
            .background(Color(.secondarySystemBackground), in: RoundedRectangle(cornerRadius: 22))
        }
        .buttonStyle(.plain)
    }
}
