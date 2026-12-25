import SwiftUI

/// Proyectos abiertos que lleva la app.
struct LicensesView: View {
    private let items = [
        ("PromptDA (Depth Anything)", "Apache-2.0"), ("MobileSAM", "Apache-2.0"), ("Brush", "Apache-2.0"), ("Burn, wgpu, glam, rayon", "MIT / Apache-2.0"),
        ("kornia-apriltag", "Apache-2.0"), ("zune-jpeg", "MIT / Apache-2.0 / Zlib"), ("jpeg-encoder", "MIT / Apache-2.0 e IJG"),
    ]
    var body: some View {
        List {
            Section { ForEach(items, id: \.0) { LabeledContent($0.0, value: $0.1) } } footer: {
                // Aviso que exige la licencia IJG.
                Text("This software is based in part on the work of the Independent JPEG Group.")
            }
        }
        .navigationTitle("Licencias")
    }
}
