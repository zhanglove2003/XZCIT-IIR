package com.xzcit.iir.ui.settings

import androidx.lifecycle.ViewModel
import androidx.lifecycle.ViewModelProvider
import androidx.lifecycle.viewModelScope
import com.xzcit.iir.AppContainer
import com.xzcit.iir.ble.BleDevice
import com.xzcit.iir.ble.BleProvisioner
import com.xzcit.iir.data.SecureStore
import com.xzcit.iir.network.ApiJson
import com.xzcit.iir.network.IirHttpClient
import com.xzcit.iir.network.PrefsPatch
import com.xzcit.iir.network.WifiScanEntry
import com.xzcit.iir.network.WifiScanResponse
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.catch
import kotlinx.coroutines.flow.update

import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.booleanOrNull
import kotlinx.serialization.json.buildJsonObject
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.put

/**
 * Settings screen state, covering both REST and BLE provisioning sources.
 * 设置页状态，同时覆盖 REST 与 BLE 配网两种来源。
 */
data class SettingsUiState(
    val useRest: Boolean = true,
    val bleDevices: List<BleDevice> = emptyList(),
    val scanningBle: Boolean = false,
    val bleConnected: Boolean = false,
    val scanningWifi: Boolean = false,
    val networks: List<WifiScanEntry> = emptyList(),
    val ssid: String = "",
    val password: String = "",
    val token: String = "",
    val staticIp: Boolean = false,
    val ipCidr: String = "",
    val gateway: String = "",
    val dns: String = "",
    val webPort: String = "8443",
    val forceHttps: Boolean = true,
    val rtspUrl: String = "",
    val rotationDeg: Int = 180,
    val steerInvert: Boolean = false,
    val hasHost: Boolean = false,
    val busy: Boolean = false,
    val message: String = "",
)

/**
 * Settings ViewModel: Wi-Fi scan/connect (REST or BLE with optional static IP),
 * web port/HTTPS, camera RTSP/rotation and `manual_steer_invert`.
 * 设置 ViewModel：Wi-Fi 扫描/连接（REST 或 BLE，可选静态 IP）、Web 端口/HTTPS、
 * 摄像头 RTSP/旋转与 `manual_steer_invert`。
 */
class SettingsViewModel(
    private val ble: BleProvisioner,
    private val store: SecureStore,
    private val clientProvider: () -> IirHttpClient?,
) : ViewModel() {

    private val _state = MutableStateFlow(SettingsUiState())
    val state: StateFlow<SettingsUiState> = _state.asStateFlow()

    private var loadJob: Job? = null
    private var bleScanJob: Job? = null

    init {
        attach()
    }

    /** Reload prefs and rebind the BLE result listener. 重新加载偏好并重绑 BLE 结果监听。 */
    fun attach() {
        loadJob?.cancel()
        val client = clientProvider()
        _state.update { it.copy(hasHost = client != null) }
        loadJob = viewModelScope.launch {
            launch {
                ble.provResult
                    .catch { }
                    .collect { raw -> applyProvResult(raw) }
            }
            if (client != null) {
                runCatching { client.getPrefs() }
                    .onSuccess { prefs ->
                        _state.update {
                            it.copy(
                                webPort = prefs.webPort.toString(),
                                forceHttps = prefs.forceHttps,
                                rtspUrl = prefs.rtspPublishUrl,
                                rotationDeg = prefs.cameraRotationDeg,
                                steerInvert = prefs.manualSteerInvert,
                            )
                        }
                    }
            }
        }
    }

    fun setUseRest(value: Boolean) = _state.update { it.copy(useRest = value) }
    fun setSsid(value: String) = _state.update { it.copy(ssid = value) }
    fun setPassword(value: String) = _state.update { it.copy(password = value) }
    fun setToken(value: String) = _state.update { it.copy(token = value) }
    fun setStaticIp(value: Boolean) = _state.update { it.copy(staticIp = value) }
    fun setIpCidr(value: String) = _state.update { it.copy(ipCidr = value) }
    fun setGateway(value: String) = _state.update { it.copy(gateway = value) }
    fun setDns(value: String) = _state.update { it.copy(dns = value) }
    fun setWebPort(value: String) = _state.update { it.copy(webPort = value) }
    fun setForceHttps(value: Boolean) = _state.update { it.copy(forceHttps = value) }
    fun setRtspUrl(value: String) = _state.update { it.copy(rtspUrl = value) }
    fun setRotation(deg: Int) = _state.update { it.copy(rotationDeg = deg) }

    fun toggleBleScan() {
        if (bleScanJob?.isActive == true) {
            bleScanJob?.cancel()
            bleScanJob = null
            _state.update { it.copy(scanningBle = false) }
            return
        }
        _state.update { it.copy(scanningBle = true, bleDevices = emptyList(), message = "") }
        bleScanJob = viewModelScope.launch {
            ble.scan()
                .catch { error ->
                    _state.update { it.copy(scanningBle = false, message = error.message ?: "BLE 扫描失败") }
                }
                .collect { device ->
                    _state.update { current ->
                        if (current.bleDevices.any { it.address == device.address }) {
                            current
                        } else {
                            current.copy(bleDevices = current.bleDevices + device)
                        }
                    }
                }
            _state.update { it.copy(scanningBle = false) }
        }
    }

    fun connectBle(device: BleDevice) {
        viewModelScope.launch {
            _state.update { it.copy(busy = true, message = "BLE 连接 ${device.name}…") }
            runCatching { withContext(Dispatchers.IO) { ble.connect(device) } }
                .onSuccess {
                    _state.update { it.copy(busy = false, bleConnected = true, message = "BLE 已连接") }
                }
                .onFailure { error ->
                    _state.update { it.copy(busy = false, bleConnected = false, message = error.message ?: "BLE 连接失败") }
                }
        }
    }

    fun scanWifi() {
        if (_state.value.scanningWifi) return
        viewModelScope.launch {
            _state.update { it.copy(scanningWifi = true, message = "") }
            runCatching { withContext(Dispatchers.IO) { loadNetworks() } }
                .onSuccess { networks ->
                    _state.update { it.copy(networks = networks, scanningWifi = false) }
                }
                .onFailure { error ->
                    _state.update { it.copy(scanningWifi = false, message = error.message ?: "Wi-Fi 扫描失败") }
                }
        }
    }

    private suspend fun loadNetworks(): List<WifiScanEntry> {
        if (_state.value.useRest) {
            val client = clientProvider() ?: throw IllegalStateException("请先在首页连接主机")
            return client.wifiScan()
        }
        if (!_state.value.bleConnected) throw IllegalStateException("请先连接 BLE 设备")
        val raw = ble.scanWifi()
        return ApiJson.json.decodeFromString(WifiScanResponse.serializer(), raw).networks
    }

    /** Connect the robot to the selected Wi-Fi via REST or BLE. 经 REST 或 BLE 让小车连接所选 Wi-Fi。 */
    fun connectWifi() {
        val snapshot = _state.value
        if (snapshot.ssid.isBlank()) {
            _state.update { it.copy(message = "请选择或填写 SSID") }
            return
        }
        val ipCidr = snapshot.ipCidr.trim().ifBlank { null }
        if (snapshot.staticIp && ipCidr == null) {
            _state.update { it.copy(message = "静态 IP 需填写 CIDR，如 192.168.1.50/24") }
            return
        }
        viewModelScope.launch {
            _state.update { it.copy(busy = true, message = "提交配网配置…") }
            runCatching {
                withContext(Dispatchers.IO) {
                    if (snapshot.useRest) {
                        val client = clientProvider() ?: throw IllegalStateException("请先在首页连接主机")
                        val response = client.wifiConnect(
                            ssid = snapshot.ssid,
                            password = snapshot.password,
                            ipCidr = if (snapshot.staticIp) ipCidr else null,
                            gateway = if (snapshot.staticIp) snapshot.gateway.trim().ifBlank { null } else null,
                            dns = if (snapshot.staticIp) snapshot.dns.trim().ifBlank { null } else null,
                        )
                        if ((response["ok"] as? JsonPrimitive)?.booleanOrNull == false) {
                            throw IllegalStateException(
                                response.stringField("error")
                                    ?: response.stringField("message")
                                    ?: "配网失败",
                            )
                        }
                    } else {
                        if (!snapshot.bleConnected) throw IllegalStateException("请先连接 BLE 设备")
                        val token = snapshot.token.ifBlank { store.loadHost()?.token.orEmpty() }
                        if (token.isBlank()) throw IllegalStateException("需要管理员 Token")
                        val payload = buildJsonObject {
                            put("token", token)
                            put("ssid", snapshot.ssid)
                            put("password", snapshot.password)
                            if (snapshot.staticIp) {
                                ipCidr?.let { put("ip_cidr", it) }
                                snapshot.gateway.trim().ifBlank { null }?.let { put("gateway", it) }
                                snapshot.dns.trim().ifBlank { null }?.let { put("dns", it) }
                            }
                        }
                        ble.writeConfig(payload.toString().toByteArray(Charsets.UTF_8))
                    }
                }
            }.onSuccess {
                _state.update {
                    it.copy(
                        busy = false,
                        password = "",
                        token = "",
                        message = if (snapshot.useRest) {
                            "已提交连接；小车切网后请用新 IP 重新连接"
                        } else {
                            "已通过 BLE 提交，等待配网结果"
                        },
                    )
                }
            }.onFailure { error ->
                _state.update { it.copy(busy = false, message = error.message ?: "配网失败") }
            }
        }
    }

    fun saveWebSettings() {
        val port = SettingsValidation.parseWebPort(_state.value.webPort)
        if (port == null) {
            _state.update { it.copy(message = "Web 端口需为 1-65535") }
            return
        }
        val client = clientProvider()
        if (client == null) {
            _state.update { it.copy(message = "请先在首页连接主机") }
            return
        }
        viewModelScope.launch {
            _state.update { it.copy(busy = true, message = "保存 Web 设置…") }
            runCatching { client.putWeb(port, _state.value.forceHttps) }
                .onSuccess { response ->
                    _state.update {
                        it.copy(
                            busy = false,
                            message = response.message ?: "Web 端口/HTTPS 已保存（端口变更后需重连）",
                        )
                    }
                }
                .onFailure { error ->
                    _state.update { it.copy(busy = false, message = error.message ?: "保存失败") }
                }
        }
    }

    fun savePrefs() {
        val client = clientProvider()
        if (client == null) {
            _state.update { it.copy(message = "请先在首页连接主机") }
            return
        }
        val snapshot = _state.value
        viewModelScope.launch {
            _state.update { it.copy(busy = true, message = "保存设置…") }
            runCatching {
                client.putPrefs(
                    PrefsPatch(
                        manualSteerInvert = snapshot.steerInvert,
                        cameraRotationDeg = snapshot.rotationDeg,
                        rtspPublishUrl = snapshot.rtspUrl.trim(),
                    ),
                )
            }.onSuccess {
                _state.update { it.copy(busy = false, message = "摄像头/转向设置已保存") }
            }.onFailure { error ->
                _state.update { it.copy(busy = false, message = error.message ?: "保存失败") }
            }
        }
    }

    /** Toggle `manual_steer_invert` and persist it immediately. 切换并立即保存 `manual_steer_invert`。 */
    fun toggleSteerInvert(value: Boolean) {
        _state.update { it.copy(steerInvert = value) }
        savePrefs()
    }

    private fun applyProvResult(raw: String) {
        val result = runCatching { ApiJson.json.parseToJsonElement(raw).jsonObject }.getOrNull()
        val stateText = result?.stringField("state") ?: "unknown"
        val ipv4 = result?.stringField("ipv4")
        val error = result?.stringField("error")
        val message = when {
            error != null -> "配网失败：$error"
            ipv4 != null -> "配网成功：$ipv4"
            else -> "配网状态：$stateText"
        }
        _state.update { it.copy(message = message) }
    }

    companion object {
        fun factory(container: AppContainer): ViewModelProvider.Factory =
            object : ViewModelProvider.Factory {
                @Suppress("UNCHECKED_CAST")
                override fun <T : ViewModel> create(modelClass: Class<T>): T = SettingsViewModel(
                    ble = container.bleProvisioner,
                    store = container.secureStore,
                    clientProvider = { container.httpClientOrNull },
                ) as T
            }
    }
}

private fun JsonObject.stringField(key: String): String? =
    (this[key] as? JsonPrimitive)?.contentOrNull?.takeIf { it.isNotBlank() }