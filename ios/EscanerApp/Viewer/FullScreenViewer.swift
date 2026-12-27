import SwiftUI

/// Pantalla común para ver cualquier cosa en 3D: lo que se ve ocupa todo, y al tocar aparecen o se esconden los botones, como al ver una foto en el iPhone.
/// `left` y `right`: columnas de botones a los lados. `bottom`: lo que no se debe esconder (avance de un trabajo).
struct FullScreenViewer<Content: View, Left: View, Right: View, Bottom: View>: View {
    let title: String
    /// Fotos y recorridos se ven sobre negro.
    var dark = false
    @Binding var chrome: Bool
    /// Si el contenido ya se ocupa de los toques (las flechas de un recorrido), que no se cuenten dos veces.
    var handlesTaps = false
    @ViewBuilder let content: Content
    @ViewBuilder let left: Left
    @ViewBuilder let right: Right
    @ViewBuilder let bottom: Bottom

    var body: some View {
        ZStack {
            (dark || !chrome ? Color.black : Color(.systemBackground)).ignoresSafeArea()
            if handlesTaps { content.ignoresSafeArea() } else {
                content.ignoresSafeArea().simultaneousGesture(TapGesture().onEnded { toggle() })
            }
            HStack(alignment: .center) {
                VStack(spacing: 14) { left }
                Spacer(minLength: 0)
                VStack(spacing: 14) { right }
            }
            .padding(.horizontal, 10)
            .opacity(chrome ? 1 : 0)
            .allowsHitTesting(chrome)
            .accessibilityHidden(!chrome)
            VStack { Spacer(); bottom }.padding(.horizontal).padding(.bottom, 8)
        }
        .animation(.easeInOut(duration: 0.2), value: chrome)
        .navigationTitle(title)
        .navigationBarTitleDisplayMode(.inline)
        .toolbar(chrome ? .visible : .hidden, for: .navigationBar)
        // El esquema de color solo se aplica si la barra tiene fondo visible.
        .toolbarBackground(dark ? AnyShapeStyle(Color.black.opacity(0.35)) : AnyShapeStyle(.ultraThinMaterial), for: .navigationBar)
        .toolbarBackground(dark ? .visible : .automatic, for: .navigationBar)
        .toolbarColorScheme(dark ? .dark : nil, for: .navigationBar) // el título, legible sobre negro
        .toolbar(.hidden, for: .tabBar)
        .statusBarHidden(!chrome)
        .persistentSystemOverlays(chrome ? .automatic : .hidden)
        .environment(\.colorScheme, dark ? .dark : systemScheme)
        .accessibilityAction(named: chrome ? "Esconder los botones" : "Enseñar los botones") { toggle() }
    }

    @Environment(\.colorScheme) private var systemScheme
    private func toggle() { chrome.toggle() }
}

/// Aspecto de un botón de los lados: icono en un círculo y su nombre debajo.
struct SideLabel: View {
    let text: String, symbol: String
    var selected = false
    var badge = 0
    init(_ text: String, _ symbol: String, selected: Bool = false, badge: Int = 0) { (self.text, self.symbol, self.selected, self.badge) = (text, symbol, selected, badge) }
    var body: some View {
        VStack(spacing: 3) {
            Image(systemName: symbol).font(.system(size: 19, weight: .medium)).frame(width: 48, height: 48)
                .foregroundStyle(selected ? Color.white : .primary)
                .background { if selected { Circle().fill(.tint) } else { Circle().fill(.ultraThinMaterial) } }
                .overlay(alignment: .topTrailing) {
                    if badge > 0 { Text("\(badge)").font(.caption2.bold()).foregroundStyle(.white).padding(5).background(.orange, in: Circle()) }
                }
            Text(text).font(.caption2.weight(.medium)).foregroundStyle(.primary).padding(.horizontal, 5).background(.ultraThinMaterial, in: Capsule())
        }
        .frame(minWidth: 62)
        .contentShape(Rectangle())
        .accessibilityElement(children: .ignore)
        .accessibilityLabel(badge > 0 ? "\(text), \(badge) avisos" : text)
        .accessibilityAddTraits(selected ? [.isButton, .isSelected] : .isButton)
    }
}

/// Avance de un trabajo sobre la imagen.
struct WorkBar: View {
    let title: String
    var detail = ""
    let value: Double
    var stopping = false
    var stop: (() -> Void)?
    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            HStack {
                Text(title).font(.subheadline.weight(.semibold))
                Spacer()
                if let stop { Button(stopping ? "Parando…" : "Cancelar", action: stop).font(.subheadline).disabled(stopping) }
            }
            ProgressView(value: value).accessibilityLabel(title)
            Text(detail.isEmpty ? "Deja la app abierta." : "\(detail) Deja la app abierta.").font(.caption).foregroundStyle(.secondary)
        }
        .padding(12)
        .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 16))
    }
}
