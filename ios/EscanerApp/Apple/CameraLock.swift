import ARKit
import AVFoundation

/// ARKit 6 (iOS 16+): acceso al AVCaptureDevice de la cámara que usa ARKit.
/// Bloquear foco, exposición y balance de blancos tras un ajuste inicial da fotos con
/// color y nitidez consistentes entre vistas: clave para Gaussian Splatting y texturas
/// (si la exposición cambia entre fotos, el splat "aprende" manchas de brillo).
enum CameraLock {
    static func lockAfterAutoAdjust(delay: TimeInterval = 1.5) {
        DispatchQueue.main.asyncAfter(deadline: .now() + delay) { lock() }
    }

    static func lock() {
        guard let device = ARWorldTrackingConfiguration.configurableCaptureDeviceForPrimaryCamera else { return }
        do {
            try device.lockForConfiguration()
            defer { device.unlockForConfiguration() }
            if device.isFocusModeSupported(.locked) { device.focusMode = .locked }
            if device.isExposureModeSupported(.locked) { device.exposureMode = .locked }
            if device.isWhiteBalanceModeSupported(.locked) { device.whiteBalanceMode = .locked }
        } catch {
            // Sin bloqueo se sigue escaneando con ajuste automático.
        }
    }

    static func unlock() {
        guard let device = ARWorldTrackingConfiguration.configurableCaptureDeviceForPrimaryCamera,
              (try? device.lockForConfiguration()) != nil else { return }
        defer { device.unlockForConfiguration() }
        if device.isFocusModeSupported(.continuousAutoFocus) { device.focusMode = .continuousAutoFocus }
        if device.isExposureModeSupported(.continuousAutoExposure) { device.exposureMode = .continuousAutoExposure }
        if device.isWhiteBalanceModeSupported(.continuousAutoWhiteBalance) { device.whiteBalanceMode = .continuousAutoWhiteBalance }
    }
}
