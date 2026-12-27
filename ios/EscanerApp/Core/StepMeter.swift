import Darwin
import Foundation
import os

/// Lo que cuesta cada paso en este iPhone. Va en el informe del escaneo: es lo que dice qué conviene pasar a la GPU o al Neural Engine.
struct StepCost: Codable {
    var name: String
    var seconds = 0.0
    /// Segundos de procesador de toda la app: entre `seconds`, cuántos núcleos trabajaban. Si es poco, esperaba a la GPU o al Neural Engine.
    var cpuSeconds = 0.0
    var peakMB = 0
    var minFreeMB = 0
    /// Temperatura al empezar y la peor: 0 normal, 1 templado, 2 caliente (el iPhone frena), 3 crítico.
    var heatStart = 0
    var heatWorst = 0
}

enum StepMeter {
    /// `phys_footprint`, lo que cuenta iOS para cerrar una app.
    static var footprint: UInt64 {
        var info = task_vm_info_data_t(), n = mach_msg_type_number_t(MemoryLayout<task_vm_info_data_t>.size / MemoryLayout<natural_t>.size)
        let r = withUnsafeMutablePointer(to: &info) { p in
            p.withMemoryRebound(to: integer_t.self, capacity: Int(n)) { task_info(mach_task_self_, task_flavor_t(TASK_VM_INFO), $0, &n) }
        }
        return r == KERN_SUCCESS ? UInt64(info.phys_footprint) : 0
    }

    private static var cpu: Double {
        var u = rusage()
        getrusage(RUSAGE_SELF, &u)
        return Double(u.ru_utime.tv_sec + u.ru_stime.tv_sec) + Double(u.ru_utime.tv_usec + u.ru_stime.tv_usec) / 1e6
    }

    private struct Seen { var peak: UInt64 = 0, free = Int.max, heat = 0 }

    @MainActor static func measure<T>(_ name: String, _ folder: URL, _ work: () async -> T) async -> T {
        let seen = OSAllocatedUnfairLock(initialState: Seen())
        let look: @Sendable () -> Void = {
            let (used, free, heat) = (footprint, Int(os_proc_available_memory()), ProcessInfo.processInfo.thermalState.rawValue)
            seen.withLock { $0.peak = max($0.peak, used); $0.free = min($0.free, free); $0.heat = max($0.heat, heat) }
        }
        var cost = StepCost(name: name, heatStart: ProcessInfo.processInfo.thermalState.rawValue)
        let (start, spent) = (ContinuousClock.now, cpu)
        look()
        let watch = Task.detached(priority: .high) { while !Task.isCancelled { look(); try? await Task.sleep(for: .milliseconds(250)) } }
        let out = await work()
        watch.cancel()
        look()
        let t = (ContinuousClock.now - start).components
        (cost.seconds, cost.cpuSeconds) = (Double(t.seconds) + Double(t.attoseconds) / 1e18, cpu - spent)
        let s = seen.withLock { $0 }
        (cost.peakMB, cost.minFreeMB, cost.heatWorst) = (Int(s.peak / 1_048_576), s.free / 1_048_576, s.heat)
        ScanReport.note(folder, cost)
        return out
    }
}
