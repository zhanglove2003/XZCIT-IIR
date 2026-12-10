package com.xzcit.iir.ble

import kotlinx.coroutines.flow.Flow

/** A robot discoverable over BLE for provisioning. 可经 BLE 发现的配网设备。 */
data class BleDevice(val name: String, val address: String)

/**
 * BLE provisioning boundary consumed by the settings UI.
 * 供设置页消费的 BLE 配网边界。
 */
interface BleProvisioner {
    fun scan(): Flow<BleDevice>
    suspend fun connect(device: BleDevice)
    suspend fun readStatus(): String
    suspend fun scanWifi(): String
    suspend fun writeConfig(json: ByteArray)
    val provResult: Flow<String>
}