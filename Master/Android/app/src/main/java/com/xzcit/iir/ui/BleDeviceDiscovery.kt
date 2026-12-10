package com.xzcit.iir.ui

import com.xzcit.iir.ble.BleDevice
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Job
import kotlinx.coroutines.ensureActive
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.catch
import kotlinx.coroutines.launch

/** Owns one screen's discovery job and reports each address once per scan. */
internal class BleDeviceDiscovery(
    private val scope: CoroutineScope,
    private val scan: () -> Flow<BleDevice>,
) {
    private var job: Job? = null

    fun toggle(onStart: () -> Unit, onDevice: (BleDevice) -> Unit, onStop: (String?) -> Unit) {
        if (job?.isActive == true) {
            job?.cancel()
            job = null
            onStop(null)
            return
        }

        onStart()
        job = scope.launch {
            val addresses = mutableSetOf<String>()
            var failure: String? = null
            scan().catch { error ->
                failure = error.message ?: "BLE 扫描失败"
            }.collect { device ->
                if (addresses.add(device.address)) onDevice(device)
            }
            ensureActive()
            onStop(failure)
        }
    }
}
