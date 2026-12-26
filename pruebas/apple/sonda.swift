import Foundation
import Metal
import RealityKit

// ¿Puede este Mac ejecutar la fotogrametría de Apple?
let d = MTLCreateSystemDefaultDevice()
print("GPU:", d?.name ?? "ninguna", "memoria (MB):", (d?.recommendedMaxWorkingSetSize ?? 0) / 1_048_576, "raytracing:", d?.supportsRaytracing ?? false)
print("PhotogrammetrySession.isSupported:", PhotogrammetrySession.isSupported)
