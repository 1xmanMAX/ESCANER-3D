import ARKit
import AVFoundation

/// ARKit 6 (iOS 16+): acceso al AVCaptureDevice de la cámara que usa ARKit.
/// Fijar exposición y balance de blancos da fotos del mismo color entre vistas (si cambian, el splat «aprende» manchas de
/// brillo). El enfoque NO se fija: al acercarse, todo quedaría borroso; cada foto guarda sus propios intrínsecos.
@MainActor enum CameraLock {
    private static var pending: Task<Void, Never>?

    /// Llamar al empezar a fundir, con la cámara ya apuntando a lo que se escanea.
    static func lockAfterAutoAdjust(delay: Duration = .milliseconds(700)) {
        pending?.cancel()
        pending = Task {
            try? await Task.sleep(for: delay)
            if !Task.isCancelled { set(locked: true) }
        }
    }

    static func unlock() {
        pending?.cancel()
        pending = nil
        set(locked: false)
    }

    /// Tope de exposición, para poder girar sin que las fotos salgan movidas; lo que falte de luz lo pone la sensibilidad. nil = el normal.
    static func limitExposure(_ seconds: Double?) {
        guard let device = ARWorldTrackingConfiguration.configurableCaptureDeviceForPrimaryCamera, (try? device.lockForConfiguration()) != nil else { return }
        defer { device.unlockForConfiguration() }
        guard let seconds else { device.activeMaxExposureDuration = .invalid; return }
        let t = CMTime(seconds: seconds, preferredTimescale: 100_000)
        if t >= device.activeFormat.minExposureDuration, t <= device.activeFormat.maxExposureDuration { device.activeMaxExposureDuration = t }
    }

    private static func set(locked: Bool) {
        guard let device = ARWorldTrackingConfiguration.configurableCaptureDeviceForPrimaryCamera,
              (try? device.lockForConfiguration()) != nil else { return }
        defer { device.unlockForConfiguration() }
        let exposure: AVCaptureDevice.ExposureMode = locked ? .locked : .continuousAutoExposure
        let white: AVCaptureDevice.WhiteBalanceMode = locked ? .locked : .continuousAutoWhiteBalance
        if device.isExposureModeSupported(exposure) { device.exposureMode = exposure }
        if device.isWhiteBalanceModeSupported(white) { device.whiteBalanceMode = white }
        if device.isFocusModeSupported(.continuousAutoFocus) { device.focusMode = .continuousAutoFocus }
    }
}
