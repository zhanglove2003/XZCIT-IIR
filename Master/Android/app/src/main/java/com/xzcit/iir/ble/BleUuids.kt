package com.xzcit.iir.ble

import java.util.UUID

/**
 * Phase 2 BLE GATT identifiers shared with the provisioning firmware.
 * 与配网固件共享的 Phase 2 BLE GATT 标识。
 */
object BleUuids {
    val SERVICE: UUID = UUID.fromString("5f0c0001-9d2a-4e6b-8c3f-0a1b2c3d4e5f")
    val STATUS: UUID = UUID.fromString("5f0c0002-9d2a-4e6b-8c3f-0a1b2c3d4e5f")
    val WIFI_SCAN: UUID = UUID.fromString("5f0c0003-9d2a-4e6b-8c3f-0a1b2c3d4e5f")
    val WIFI_CONFIG: UUID = UUID.fromString("5f0c0004-9d2a-4e6b-8c3f-0a1b2c3d4e5f")
    val PROV_RESULT: UUID = UUID.fromString("5f0c0005-9d2a-4e6b-8c3f-0a1b2c3d4e5f")

    /** Advertising name prefix used to filter robot provisioners. 过滤配网设备的广播名前缀。 */
    const val ADVERTISE_PREFIX: String = "XZCIT-IIR-"

    /** Standard Client Characteristic Configuration descriptor. 标准 CCCD 描述符。 */
    val CCCD: UUID = UUID.fromString("00002902-0000-1000-8000-00805f9b34fb")
}