#include <metal_stdlib>
using namespace metal;

// Nitidez de un fotograma: varianza del Laplaciano sobre luminancia (detecta desenfoque por movimiento).
// Reducción en threadgroup (memoria compartida) y un único atómico float por grupo (Metal 3, A14+).
kernel void laplacian_variance(texture2d<float, access::read> luma [[texture(0)]],
                               device atomic_float *sums [[buffer(0)]],  // [Σ|L|, ΣL²]
                               uint2 gid [[thread_position_in_grid]],
                               uint tid [[thread_index_in_threadgroup]],
                               uint2 tsize [[threads_per_threadgroup]]) {
    uint tcount = tsize.x * tsize.y;
    threadgroup float2 partial[256];
    float2 v = float2(0);
    uint w = luma.get_width(), h = luma.get_height();
    if (gid.x >= 1 && gid.y >= 1 && gid.x < w - 1 && gid.y < h - 1) {
        float c = luma.read(gid).r;
        float l = luma.read(gid + uint2(1, 0)).r + luma.read(gid - uint2(1, 0)).r
                + luma.read(gid + uint2(0, 1)).r + luma.read(gid - uint2(0, 1)).r - 4.0 * c;
        v = float2(l, l * l);
    }
    partial[tid] = v;
    threadgroup_barrier(mem_flags::mem_threadgroup);
    for (uint s = tcount / 2; s > 0; s >>= 1) {
        if (tid < s) partial[tid] += partial[tid + s];
        threadgroup_barrier(mem_flags::mem_threadgroup);
    }
    if (tid == 0) {
        atomic_fetch_add_explicit(&sums[0], partial[0].x, memory_order_relaxed);
        atomic_fetch_add_explicit(&sums[1], partial[0].y, memory_order_relaxed);
    }
}

// Retroproyección de un mapa de profundidad LiDAR a una nube de puntos en mundo (vista previa en GPU).
struct UnprojectParams {
    float4x4 camToWorld;   // OpenCV
    float4 intrinsics;     // fx, fy, cx, cy
    uint minConfidence;
};

kernel void unproject_depth(texture2d<float, access::read> depth [[texture(0)]],
                            texture2d<uint, access::read> confidence [[texture(1)]],
                            constant UnprojectParams &p [[buffer(0)]],
                            device float4 *points [[buffer(1)]],        // xyz, w = 1 válido / 0 inválido
                            uint2 gid [[thread_position_in_grid]]) {
    uint w = depth.get_width(), h = depth.get_height();
    if (gid.x >= w || gid.y >= h) return;
    uint idx = gid.y * w + gid.x;
    float z = depth.read(gid).r;
    uint conf = confidence.read(gid).r;
    if (!(z > 0.0) || conf < p.minConfidence) { points[idx] = float4(0); return; }
    float3 pc = float3((float(gid.x) + 0.5 - p.intrinsics.z) / p.intrinsics.x * z,
                       (float(gid.y) + 0.5 - p.intrinsics.w) / p.intrinsics.y * z, z);
    points[idx] = float4((p.camToWorld * float4(pc, 1.0)).xyz, 1.0);
}
