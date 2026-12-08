package com.xzcit.iir.ble

import android.annotation.SuppressLint
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothGatt
import android.bluetooth.BluetoothGattCallback
import android.bluetooth.BluetoothGattCharacteristic
import android.bluetooth.BluetoothGattDescriptor
import android.bluetooth.BluetoothGattService
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothProfile
import android.bluetooth.le.ScanCallback
import android.bluetooth.le.ScanResult
import android.bluetooth.le.ScanSettings
import android.content.Context
import kotlinx.coroutines.CancellableContinuation
import kotlinx.coroutines.channels.awaitClose
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.flow.callbackFlow
import kotlinx.coroutines.suspendCancellableCoroutine
import kotlinx.coroutines.withTimeout
import java.util.UUID
import java.util.concurrent.ConcurrentHashMap
import kotlin.coroutines.resume
import kotlin.coroutines.resumeWithException

/**
 * Android BLE implementation of [BleProvisioner] over the Phase 2 GATT protocol.
 *
 * Scans only `XZCIT-IIR-*` devices, negotiates MTU, then reads/writes the four
 * provisioning characteristics with [ChunkProcessor] framing. The connection is
 * retried at most [MAX_RECONNECT] times; a failed read/write surfaces as an
 * exception instead of crashing the process.
 * Android 侧 [BleProvisioner] 实现：仅扫描 `XZCIT-IIR-*`，协商 MTU，并以
 * [ChunkProcessor] 分片读写四个配网特征。断连最多重连 [MAX_RECONNECT] 次，
 * 读写失败以异常暴露而不崩溃。
 */
class AndroidBleProvisioner(context: Context) : BleProvisioner {

    private val appContext: Context = context.applicationContext
    private val bluetoothManager: BluetoothManager? =
        appContext.getSystemService(Context.BLUETOOTH_SERVICE) as? BluetoothManager
    private val adapter get() = bluetoothManager?.adapter

    private var gatt: BluetoothGatt? = null

    @Volatile
    private var connected = false

    @Volatile
    private var connectionState = BluetoothProfile.STATE_DISCONNECTED

    @Volatile
    private var negotiatedMtu = DEFAULT_MTU

    private val provChunks = ChunkProcessor()
    private val provChunkLock = Any()

    private val readWaiters = ConcurrentHashMap<UUID, CancellableContinuation<ByteArray>>()
    private val writeWaiters = ConcurrentHashMap<UUID, CancellableContinuation<Unit>>()

    @Volatile
    private var connectionCont: CancellableContinuation<Unit>? = null

    @Volatile
    private var servicesCont: CancellableContinuation<BluetoothGattService>? = null

    @Volatile
    private var mtuCont: CancellableContinuation<Int>? = null

    private val _provResult = MutableSharedFlow<String>(extraBufferCapacity = 16)
    override val provResult: Flow<String> = _provResult.asSharedFlow()

    @SuppressLint("MissingPermission")
    override fun scan(): Flow<BleDevice> = callbackFlow {
        val currentAdapter = adapter
        val scanner = currentAdapter?.bluetoothLeScanner
        if (currentAdapter == null || !currentAdapter.isEnabled || scanner == null) {
            close(IllegalStateException("Bluetooth unavailable"))
            return@callbackFlow
        }
        val callback = object : ScanCallback() {
            override fun onScanResult(callbackType: Int, result: ScanResult) {
                val name = result.device?.name ?: result.scanRecord?.deviceName ?: return
                if (name.startsWith(BleUuids.ADVERTISE_PREFIX)) {
                    trySend(BleDevice(name, result.device.address))
                }
            }

            override fun onScanFailed(errorCode: Int) {
                close(IllegalStateException("BLE scan failed: $errorCode"))
            }
        }
        val settings = ScanSettings.Builder()
            .setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY)
            .build()
        scanner.startScan(null, settings, callback)
        awaitClose { runCatching { scanner.stopScan(callback) } }
    }

    @SuppressLint("MissingPermission")
    override suspend fun connect(device: BleDevice) {
        val currentAdapter = adapter ?: throw IllegalStateException("Bluetooth unavailable")
        var lastError: Throwable? = null
        repeat(MAX_RECONNECT) { attempt ->
            try {
                disconnect()
                val remote = currentAdapter.getRemoteDevice(device.address)
                val newGatt = remote.connectGatt(appContext, false, gattCallback, BluetoothDevice.TRANSPORT_LE)
                    ?: throw IllegalStateException("connectGatt returned null")
                gatt = newGatt
                withTimeout(CONNECT_TIMEOUT_MS) { awaitConnection() }
                val service = withTimeout(SETUP_TIMEOUT_MS) { awaitServices(newGatt) }
                withTimeout(SETUP_TIMEOUT_MS) { awaitMtu(newGatt) }
                enableNotifications(newGatt, service)
                connected = true
                return
            } catch (t: Throwable) {
                lastError = t
                connected = false
                runCatching { gatt?.close() }
                gatt = null
                if (attempt < MAX_RECONNECT - 1) {
                    delay(RECONNECT_DELAY_MS)
                }
            }
        }
        throw IllegalStateException("BLE connect failed after $MAX_RECONNECT attempts", lastError)
    }

    @SuppressLint("MissingPermission")
    override suspend fun readStatus(): String {
        val g = requireGatt()
        val characteristic = serviceCharacteristic(g, BleUuids.STATUS)
        return decodePayload(readCharacteristic(g, characteristic))
    }

    @SuppressLint("MissingPermission")
    override suspend fun scanWifi(): String {
        val g = requireGatt()
        val characteristic = serviceCharacteristic(g, BleUuids.WIFI_SCAN)
        return decodePayload(readCharacteristic(g, characteristic))
    }

    @SuppressLint("MissingPermission")
    override suspend fun writeConfig(json: ByteArray) {
        val g = requireGatt()
        val characteristic = serviceCharacteristic(g, BleUuids.WIFI_CONFIG)
        ChunkProcessor().encode(json, mtuPayload()).forEach { frame ->
            writeCharacteristic(g, characteristic, frame)
        }
    }

    /** Close the GATT link and release callback resources. 断开 GATT 并释放回调资源。 */
    @SuppressLint("MissingPermission")
    fun close() {
        disconnect()
    }

    private fun requireGatt(): BluetoothGatt =
        gatt?.takeIf { connected } ?: throw IllegalStateException("BLE not connected")

    private fun mtuPayload(): Int = (negotiatedMtu - ATT_OVERHEAD).coerceIn(MIN_MTU_PAYLOAD, MAX_MTU_PAYLOAD)

    private fun serviceCharacteristic(g: BluetoothGatt, uuid: UUID): BluetoothGattCharacteristic {
        val service = g.getService(BleUuids.SERVICE)
            ?: throw IllegalStateException("provisioning service missing")
        return service.getCharacteristic(uuid)
            ?: throw IllegalStateException("characteristic $uuid missing")
    }

    private fun decodePayload(raw: ByteArray): String {
        if (raw.isEmpty()) return ""
        return try {
            val complete = ChunkProcessor().feed(raw)
            when {
                complete != null -> complete.decodeToString()
                raw.size > 1 -> raw.copyOfRange(1, raw.size).decodeToString()
                else -> ""
            }
        } catch (e: ChunkProcessor.FragmentError) {
            // Peripheral answered with plain UTF-8 instead of framed payload.
            // 外设直接返回未分片的 UTF-8 文本时按原文解码。
            raw.decodeToString()
        }
    }

    private suspend fun awaitConnection() = suspendCancellableCoroutine<Unit> { cont ->
        if (connectionState == BluetoothProfile.STATE_CONNECTED) {
            cont.resume(Unit)
            return@suspendCancellableCoroutine
        }
        connectionCont = cont
        cont.invokeOnCancellation { connectionCont = null }
    }

    @SuppressLint("MissingPermission")
    private suspend fun awaitServices(g: BluetoothGatt): BluetoothGattService =
        suspendCancellableCoroutine { cont ->
            servicesCont = cont
            cont.invokeOnCancellation { servicesCont = null }
            if (!g.discoverServices()) {
                servicesCont = null
                cont.resumeWithException(IllegalStateException("discoverServices failed"))
            }
        }

    @SuppressLint("MissingPermission")
    private suspend fun awaitMtu(g: BluetoothGatt): Int = suspendCancellableCoroutine { cont ->
        mtuCont = cont
        cont.invokeOnCancellation { mtuCont = null }
        if (!g.requestMtu(REQUEST_MTU)) {
            mtuCont = null
            cont.resume(negotiatedMtu)
        }
    }

    @SuppressLint("MissingPermission")
    private fun enableNotifications(g: BluetoothGatt, service: BluetoothGattService) {
        listOf(BleUuids.STATUS, BleUuids.PROV_RESULT).forEach { uuid ->
            val characteristic = service.getCharacteristic(uuid) ?: return@forEach
            g.setCharacteristicNotification(characteristic, true)
            characteristic.getDescriptor(BleUuids.CCCD)?.let { descriptor ->
                descriptor.value = BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE
                g.writeDescriptor(descriptor)
            }
        }
    }

    @SuppressLint("MissingPermission")
    private suspend fun readCharacteristic(
        g: BluetoothGatt,
        characteristic: BluetoothGattCharacteristic,
    ): ByteArray = suspendCancellableCoroutine { cont ->
        readWaiters[characteristic.uuid] = cont
        cont.invokeOnCancellation { readWaiters.remove(characteristic.uuid) }
        if (!g.readCharacteristic(characteristic)) {
            readWaiters.remove(characteristic.uuid)
            cont.resumeWithException(IllegalStateException("read failed for ${characteristic.uuid}"))
        }
    }

    @SuppressLint("MissingPermission")
    private suspend fun writeCharacteristic(
        g: BluetoothGatt,
        characteristic: BluetoothGattCharacteristic,
        value: ByteArray,
    ) = suspendCancellableCoroutine<Unit> { cont ->
        writeWaiters[characteristic.uuid] = cont
        cont.invokeOnCancellation { writeWaiters.remove(characteristic.uuid) }
        characteristic.writeType = BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT
        characteristic.value = value
        if (!g.writeCharacteristic(characteristic)) {
            writeWaiters.remove(characteristic.uuid)
            cont.resumeWithException(IllegalStateException("write failed for ${characteristic.uuid}"))
        }
    }

    private val gattCallback = object : BluetoothGattCallback() {
        override fun onConnectionStateChange(g: BluetoothGatt, status: Int, newState: Int) {
            connectionState = newState
            when (newState) {
                BluetoothProfile.STATE_CONNECTED -> connectionCont?.let {
                    connectionCont = null
                    it.resume(Unit)
                }

                BluetoothProfile.STATE_DISCONNECTED -> {
                    connected = false
                    connectionCont?.let {
                        connectionCont = null
                        it.resumeWithException(IllegalStateException("GATT disconnected (status $status)"))
                    }
                }
            }
        }

        override fun onServicesDiscovered(g: BluetoothGatt, status: Int) {
            val cont = servicesCont ?: return
            servicesCont = null
            if (status != BluetoothGatt.GATT_SUCCESS) {
                cont.resumeWithException(IllegalStateException("service discovery status $status"))
                return
            }
            val service = g.getService(BleUuids.SERVICE)
            if (service == null) {
                cont.resumeWithException(IllegalStateException("provisioning service not found"))
            } else {
                cont.resume(service)
            }
        }

        override fun onMtuChanged(g: BluetoothGatt, mtu: Int, status: Int) {
            negotiatedMtu = mtu
            mtuCont?.let {
                mtuCont = null
                it.resume(mtu)
            }
        }

        override fun onCharacteristicRead(
            g: BluetoothGatt,
            characteristic: BluetoothGattCharacteristic,
            status: Int,
        ) {
            val cont = readWaiters.remove(characteristic.uuid) ?: return
            if (status == BluetoothGatt.GATT_SUCCESS) {
                cont.resume(characteristic.value ?: ByteArray(0))
            } else {
                cont.resumeWithException(IllegalStateException("read status $status"))
            }
        }

        override fun onCharacteristicWrite(
            g: BluetoothGatt,
            characteristic: BluetoothGattCharacteristic,
            status: Int,
        ) {
            val cont = writeWaiters.remove(characteristic.uuid) ?: return
            if (status == BluetoothGatt.GATT_SUCCESS) {
                cont.resume(Unit)
            } else {
                cont.resumeWithException(IllegalStateException("write status $status"))
            }
        }

        override fun onCharacteristicChanged(g: BluetoothGatt, characteristic: BluetoothGattCharacteristic) {
            if (characteristic.uuid != BleUuids.PROV_RESULT) return
            val value = characteristic.value ?: return
            val complete = synchronized(provChunkLock) {
                runCatching { provChunks.feed(value) }.getOrNull()
            } ?: return
            _provResult.tryEmit(complete.decodeToString())
        }
    }

    @SuppressLint("MissingPermission")
    private fun disconnect() {
        connected = false
        connectionState = BluetoothProfile.STATE_DISCONNECTED
        connectionCont = null
        runCatching { gatt?.disconnect() }
        runCatching { gatt?.close() }
        gatt = null
    }

    companion object {
        private const val MAX_RECONNECT = 3
        private const val RECONNECT_DELAY_MS = 600L
        private const val CONNECT_TIMEOUT_MS = 10_000L
        private const val SETUP_TIMEOUT_MS = 10_000L
        private const val REQUEST_MTU = 517
        private const val DEFAULT_MTU = 23
        private const val ATT_OVERHEAD = 3
        private const val MIN_MTU_PAYLOAD = 20
        private const val MAX_MTU_PAYLOAD = 512
    }
}