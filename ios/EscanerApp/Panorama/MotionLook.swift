import CoreMotion
import simd
import UIKit

/// Hacia dónde apunta el iPhone, como giro de una cámara de SceneKit (y hacia arriba, mirando a −z).
final class MotionLook {
    private let manager = CMMotionManager()

    func start() {
        guard manager.isDeviceMotionAvailable, !manager.isDeviceMotionActive else { return }
        manager.deviceMotionUpdateInterval = 1 / 60
        manager.startDeviceMotionUpdates(using: .xArbitraryZVertical)
    }

    func stop() { manager.stopDeviceMotionUpdates() }

    /// `orientation`: la de la pantalla.
    func rotation(_ orientation: UIInterfaceOrientation) -> simd_quatf? {
        guard let q = manager.deviceMotion?.attitude.quaternion else { return nil }
        let device = simd_quatf(ix: Float(q.x), iy: Float(q.y), iz: Float(q.z), r: Float(q.w))
        // CoreMotion tiene z hacia arriba.
        let upright = simd_quatf(angle: -.pi / 2, axis: SIMD3(1, 0, 0))
        let turn: Float = switch orientation {
        case .landscapeRight: -.pi / 2
        case .landscapeLeft: .pi / 2
        case .portraitUpsideDown: .pi
        default: 0
        }
        return upright * device * simd_quatf(angle: turn, axis: SIMD3(0, 0, 1))
    }
}
