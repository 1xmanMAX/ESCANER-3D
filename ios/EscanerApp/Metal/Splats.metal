#include <metal_stdlib>
using namespace metal;

// Rasterizado de Gaussian Splats (EWA splatting, Zwicker 2001 / Kerbl 2023):
// cada gaussiana 3D se proyecta a una elipse 2D y se dibuja como un quad instanciado,
// ordenadas de atrás hacia delante con mezcla alfa premultiplicada.

struct SplatUniforms {
    float4x4 view;        // mundo → cámara (cámara mirando a -Z)
    float4x4 proj;
    float2 viewport;      // píxeles
    float2 focal;         // fx, fy en píxeles
};

struct SplatOut {
    float4 position [[position]];
    float2 local;         // coordenadas en desviaciones típicas
    float4 color;
};

constant float kExtent = 3.0;   // dibujar hasta 3σ

vertex SplatOut splat_vertex(uint vid [[vertex_id]], uint iid [[instance_id]],
                             const device packed_float3 *positions [[buffer(0)]],
                             const device float4 *colors [[buffer(1)]],
                             const device float *covs [[buffer(2)]],
                             const device uint *order [[buffer(3)]],
                             constant SplatUniforms &u [[buffer(4)]]) {
    SplatOut out;
    uint i = order[iid];
    float4 pv = u.view * float4(float3(positions[i]), 1.0);
    float4 clip = u.proj * pv;
    float z = -pv.z;
    // Detrás de la cámara o fuera del frustum (con margen): degenerar el quad.
    if (z < 0.02 || abs(clip.x) > 1.3 * clip.w || abs(clip.y) > 1.3 * clip.w) {
        out.position = float4(0, 0, 2, 1);
        out.color = 0;
        out.local = 0;
        return out;
    }
    const device float *c = covs + i * 6;
    float3x3 S = float3x3(float3(c[0], c[1], c[2]), float3(c[1], c[3], c[4]), float3(c[2], c[4], c[5]));
    float3x3 W = float3x3(u.view[0].xyz, u.view[1].xyz, u.view[2].xyz);
    float3x3 V = W * S * transpose(W);
    // Jacobiano de la proyección perspectiva (en píxeles), filas: du/dt, dv/dt.
    float3 j0 = float3(u.focal.x / z, 0, u.focal.x * pv.x / (z * z));
    float3 j1 = float3(0, u.focal.y / z, u.focal.y * pv.y / (z * z));
    float a = dot(j0, V * j0) + 0.3;   // + filtro de paso bajo (antialiasing)
    float b = dot(j0, V * j1);
    float d = dot(j1, V * j1) + 0.3;
    float mid = 0.5 * (a + d);
    float rad = sqrt(max(0.25 * (a - d) * (a - d) + b * b, 1e-12));
    float l1 = mid + rad, l2 = max(mid - rad, 0.0);
    float2 e1 = abs(b) > 1e-8 ? normalize(float2(b, l1 - a)) : (a >= d ? float2(1, 0) : float2(0, 1));
    float2 e2 = float2(-e1.y, e1.x);
    float2 v1 = e1 * sqrt(l1), v2 = e2 * sqrt(l2);

    float2 corner = float2((vid & 1) ? 1.0 : -1.0, (vid & 2) ? 1.0 : -1.0) * kExtent;
    float2 offsetPx = corner.x * v1 + corner.y * v2;
    float2 offsetNdc = offsetPx * 2.0 / u.viewport;
    out.position = float4(clip.xy + offsetNdc * clip.w, clip.zw);
    out.local = corner;
    out.color = colors[i];
    return out;
}

fragment float4 splat_fragment(SplatOut in [[stage_in]]) {
    float r2 = dot(in.local, in.local);
    if (r2 > kExtent * kExtent) discard_fragment();
    float alpha = min(0.99, in.color.a * exp(-0.5 * r2));
    if (alpha < 1.0 / 255.0) discard_fragment();
    return float4(in.color.rgb * alpha, alpha);   // premultiplicado
}
