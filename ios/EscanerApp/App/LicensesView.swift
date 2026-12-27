import SwiftUI

/// Proyectos abiertos que lleva la app.
struct LicensesView: View {
    static let version: String = {
        let info = Bundle.main.infoDictionary
        return "\(info?["CFBundleShortVersionString"] as? String ?? "?") (\(info?["CFBundleVersion"] as? String ?? "?"))"
    }()
    private let items = [
        ("PromptDA (Depth Anything)", "Apache-2.0"), ("Depth Anything 3 Base (ByteDance)", "Apache-2.0"), ("Depth Anything 3 Large 1.1 (ByteDance)", "CC BY-NC 4.0, no comercial"), ("MobileSAM", "Apache-2.0"), ("RF-DETR (Roboflow)", "Apache-2.0"), ("Brush", "Apache-2.0"), ("Burn, wgpu, glam, rayon", "MIT / Apache-2.0"),
        ("COLMAP y PoseLib, Ceres Solver, glog", "BSD-3"), ("Eigen", "MPL-2.0"), ("Boost", "BSL-1.0"), ("stb_image", "MIT / dominio público"),
        ("kornia-apriltag", "Apache-2.0"), ("zune-jpeg", "MIT / Apache-2.0 / Zlib"), ("jpeg-encoder", "MIT / Apache-2.0 e IJG"),
    ]
    var body: some View {
        List {
            Section { ForEach(items, id: \.0) { LabeledContent($0.0, value: $0.1) } } footer: {
                // Aviso que exige la licencia IJG.
                Text("This software is based in part on the work of the Independent JPEG Group.")
            }
            Section("Textos completos") {
                ForEach([("Apache-2.0", "Apache-2.0"), ("MIT", "MIT"), ("Todas las bibliotecas de Rust", "Dependencias"), ("COLMAP y lo que usa", "COLMAP")], id: \.1) { title, file in
                    NavigationLink(title) { Lazy { LicenseText(file: file).navigationTitle(title) } }
                }
            }
            Section { LabeledContent("Versión", value: Self.version) }
        }
        .navigationTitle("Acerca de y licencias")
    }
}

private struct LicenseText: View {
    let file: String
    var body: some View {
        // Por líneas: el listado de bibliotecas es largo.
        let text = Bundle.main.url(forResource: file, withExtension: "txt").flatMap { try? String(contentsOf: $0, encoding: .utf8) } ?? "No disponible"
        List(Array(text.components(separatedBy: "\n").enumerated()), id: \.offset) { Text($0.element).font(.caption.monospaced()).listRowSeparator(.hidden) }
            .listStyle(.plain)
    }
}
