package com.xzcit.iir.ui.home

import android.content.Context
import androidx.lifecycle.ViewModel
import androidx.lifecycle.ViewModelProvider
import androidx.lifecycle.viewModelScope
import com.xzcit.iir.AppContainer
import com.xzcit.iir.ble.BleDevice
import com.xzcit.iir.ble.BleProvisioner
import com.xzcit.iir.data.HostConfig
import com.xzcit.iir.data.SecureStore
import com.xzcit.iir.network.ApiJson
import com.xzcit.iir.network.IirHttpClient
import com.xzcit.iir.network.OtaProgress
import com.xzcit.iir.network.OtaStatusResponse
import com.xzcit.iir.network.SelfTestReport
import com.xzcit.iir.network.StatusFrame
import com.xzcit.iir.ota.LatestManifest
import com.xzcit.iir.ota.OtaCoordinator
import com.xzcit.iir.ota.OtaState
import com.xzcit.iir.ota.VersionCompare
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.catch
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.intOrNull
import kotlinx.serialization.json.jsonObject

/**
 * Home screen state. Local/remote version pairs drive the OTA card.
 * 首页状态；本地/远端版本对用于驱动 OTA 卡片。
 */
data class HomeUiState(
    val host: HostConfig? = null,
    val ip: String = "",
    val port: String = "",
    val token: String = "",
    val connecting: Boolean = false,
    val message: String = "",
    val bleDevices: List<BleDevice> = emptyList(),
    val scanningBle: Boolean = false,
    val status: StatusFrame? = null,
    val otaStatus: OtaStatusResponse? = null,
    val selfTest: SelfTestReport? = null,
    val selfTestRunning: Boolean = false,
    val manifest: LatestManifest? = null,
    val mirror: String = "",
    val otaFetching: Boolean = false,
    val otaStage: String = "",
    val otaPercent: Int = 0,
    val otaBusy: Boolean = false,
    val updaterRunning: Boolean = false,
    val otaMessage: String = "",
    val appVersion: String = "",
) {
    val firmwareLocal: String? get() = otaStatus?.versions?.get("firmware")
    val hostLocal: String? get() = otaStatus?.versions?.get("master")
    val appNeedsUpdate: Boolean get() = VersionCompare.needsUpdate(appVersion, manifest?.app?.version)
    val firmwareNeedsUpdate: Boolean get() = VersionCompare.needsUpdate(firmwareLocal, manifest?.firmware?.version)
    val hostNeedsUpdate: Boolean get() = VersionCompare.needsUpdate(hostLocal, manifest?.host?.version)
}

/**
 * Home ViewModel: BLE/manual host connection, live status, one-click self-test
 * and the Phone-Relay OTA flow. All dependencies are constructor-injected from
 * [AppContainer]; tokens loaded from [SecureStore] are never logged.
 * 首页 ViewModel：BLE/手动连接、实时状态、一键自检与 Phone-Relay OTA。
 * 依赖由 [AppContainer] 构造注入；从 [SecureStore] 读取的 Token 绝不写入日志。
 */
class HomeViewModel(
    private val ble: BleProvisioner,
    private val store: SecureStore,
    private val context: Context,
    private val appVersion: String,
    private val clientProvider: () -> IirHttpClient?,
    private val otaProvider: () -> OtaCoordinator?,
    private val connectHost: (String, Int, String) -> IirHttpClient,
) : ViewModel() {

    private val initialHost: HostConfig? = runCatching { store.loadHost() }.getOrNull()

    private val _state = MutableStateFlow(
        HomeUiState(
            host = initialHost,
            ip = initialHost?.ip ?: DEFAULT_IP,
            port = initialHost?.port?.toString() ?: DEFAULT_PORT,
            appVersion = appVersion,
        ),
    )
    val state: StateFlow<HomeUiState> = _state.asStateFlow()

    private var monitorJob: Job? = null
    private var scanJob: Job? = null
    private var testJob: Job? = null
    private var otaJob: Job? = null

    init {
        attach()
    }

    /** Rebind to the current host client; also refreshes the saved host fields. 重新绑定当前主机客户端并刷新已保存主机字段。 */
    fun attach() {
        val host = runCatching { store.loadHost() }.getOrNull()
        _state.update {
            it.copy(
                host = host,
                ip = host?.ip ?: it.ip,
                port = host?.port?.toString() ?: it.port,
                appVersion = appVersion,
            )
        }
        if (host == null) {
            monitorJob?.cancel()
            monitorJob = null
        } else {
            startMonitor()
        }
    }

    fun setIp(value: String) = _state.update { it.copy(ip = value) }
    fun setPort(value: String) = _state.update { it.copy(port = value) }
    fun setToken(value: String) = _state.update { it.copy(token = value) }
    fun setMirror(value: String) = _state.update { it.copy(mirror = value) }

    /** Persist the manual host and switch REST/WS to it. 保存手动主机并切换 REST/WS。 */
    fun connect() {
        val snapshot = _state.value
        val port = snapshot.port.trim().toIntOrNull()
        if (port == null || port !in 1..65535) {
            _state.update { it.copy(message = "端口需为 1-65535") }
            return
        }
        val ip = snapshot.ip.trim()
        if (ip.isBlank()) {
            _state.update { it.copy(message = "请填写主机 IP") }
            return
        }
        val token = snapshot.token.ifBlank { store.loadHost()?.token.orEmpty() }
        if (token.isBlank()) {
            _state.update { it.copy(message = "需要管理员 Token") }
            return
        }
        viewModelScope.launch {
            _state.update { it.copy(connecting = true, message = "连接中…") }
            val result = withContext(Dispatchers.IO) { runCatching { connectHost(ip, port, token) } }
            result.onSuccess {
                _state.update { current ->
                    current.copy(
                        connecting = false,
                        host = runCatching { store.loadHost() }.getOrNull(),
                        ip = ip,
                        port = port.toString(),
                        token = "",
                        message = "已连接 $ip:$port",
                    )
                }
                startMonitor()
            }.onFailure { error ->
                _state.update { it.copy(connecting = false, message = error.message ?: "连接失败") }
            }
        }
    }

    /** Toggle BLE discovery of `XZCIT-IIR-*` devices. 开始/停止 BLE 设备扫描。 */
    fun toggleBleScan() {
        if (scanJob?.isActive == true) {
            scanJob?.cancel()
            scanJob = null
            _state.update { it.copy(scanningBle = false) }
            return
        }
        _state.update { it.copy(scanningBle = true, bleDevices = emptyList(), message = "") }
        scanJob = viewModelScope.launch {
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

    /**
     * Connect over BLE, read the provisioning status and switch the REST/WS
     * channel to the reported Wi-Fi address.
     * 经 BLE 连接后读取配网状态，并切换到上报的 Wi-Fi 地址。
     */
    fun connectBle(device: BleDevice) {
        val token = _state.value.token.ifBlank { runCatching { store.loadHost()?.token }.getOrNull().orEmpty() }
        if (token.isBlank()) {
            _state.update { it.copy(message = "需要管理员 Token（可先手动连接保存）") }
            return
        }
        viewModelScope.launch {
            _state.update { it.copy(connecting = true, message = "BLE 连接 ${device.name}…") }
            val result = withContext(Dispatchers.IO) {
                runCatching {
                    ble.connect(device)
                    val status = ApiJson.json.parseToJsonElement(ble.readStatus()).jsonObject
                    val ip = status.stringField("ipv4")
                        ?: throw IllegalStateException("设备未上报 Wi-Fi IPv4")
                    val port = status.intField("web_port") ?: DEFAULT_PORT.toInt()
                    connectHost(ip, port, token)
                    ip to port
                }
            }
            result.onSuccess { (ip, port) ->
                _state.update { current ->
                    current.copy(
                        connecting = false,
                        host = runCatching { store.loadHost() }.getOrNull(),
                        ip = ip,
                        port = port.toString(),
                        token = "",
                        message = "BLE 已连接，切换到 Wi-Fi $ip:$port",
                    )
                }
                startMonitor()
            }.onFailure { error ->
                _state.update { it.copy(connecting = false, message = error.message ?: "BLE 连接失败") }
            }
        }
    }

    fun runSelfTest() {
        if (_state.value.selfTestRunning) return
        val client = clientProvider()
        if (client == null) {
            _state.update { it.copy(message = "请先连接主机") }
            return
        }
        testJob = viewModelScope.launch {
            _state.update { it.copy(selfTestRunning = true, message = "") }
            runCatching { client.selfTest() }
                .onSuccess { report ->
                    _state.update { it.copy(selfTest = report, selfTestRunning = false) }
                }
                .onFailure { error ->
                    _state.update { it.copy(selfTestRunning = false, message = error.message ?: "自检失败") }
                }
        }
    }

    fun refreshOtaStatus() {
        val client = clientProvider() ?: return
        viewModelScope.launch {
            runCatching { client.otaStatus() }
                .onSuccess { response -> _state.update { it.copy(otaStatus = response) } }
        }
    }

    fun fetchLatest() {
        val ota = otaProvider()
        if (ota == null) {
            _state.update { it.copy(otaMessage = "请先连接主机") }
            return
        }
        otaJob?.cancel()
        otaJob = viewModelScope.launch {
            _state.update { it.copy(otaFetching = true, otaMessage = "获取 latest.json…") }
            runCatching { ota.fetchLatest(_state.value.mirror.trim().ifBlank { null }) }
                .onSuccess { manifest ->
                    _state.update { it.copy(manifest = manifest, otaFetching = false, otaMessage = "已获取更新清单") }
                }
                .onFailure { error ->
                    _state.update { it.copy(otaFetching = false, otaMessage = error.message ?: "获取清单失败") }
                }
        }
    }

    fun installAppUpdate() = applyEntry(OtaScope.APP)

    fun updateFirmware() = applyEntry(OtaScope.FIRMWARE)

    fun updateHost() = applyEntry(OtaScope.HOST)

    fun rollback() {
        val ota = otaProvider()
        if (ota == null) {
            _state.update { it.copy(otaMessage = "请先连接主机") }
            return
        }
        otaJob?.cancel()
        otaJob = viewModelScope.launch {
            _state.update { it.copy(updaterRunning = true, otaFetching = false, otaMessage = "回滚中…") }
            runCatching { ota.rollback() }
                .onSuccess {
                    _state.update { it.copy(updaterRunning = false, otaMessage = "回滚完成") }
                    refreshOtaStatus()
                }
                .onFailure { error ->
                    _state.update { it.copy(updaterRunning = false, otaMessage = error.message ?: "回滚失败") }
                }
        }
    }

    private fun applyEntry(scope: OtaScope) {
        val ota = otaProvider()
        if (ota == null) {
            _state.update { it.copy(otaMessage = "请先连接主机") }
            return
        }
        val manifest = _state.value.manifest
        val entry = when (scope) {
            OtaScope.APP -> manifest?.app
            OtaScope.FIRMWARE -> manifest?.firmware
            OtaScope.HOST -> manifest?.host
        }
        if (entry == null) {
            _state.update { it.copy(otaMessage = "清单中没有该范围产物") }
            return
        }
        if (_state.value.otaBusy || _state.value.updaterRunning) {
            _state.update { it.copy(otaMessage = "已有 OTA 任务在进行") }
            return
        }
        otaJob?.cancel()
        otaJob = viewModelScope.launch {
            _state.update { it.copy(updaterRunning = true, otaFetching = false, otaMessage = "下载 ${entry.version}…") }
            runCatching {
                val file = ota.download(entry)
                when (scope) {
                    OtaScope.APP -> ota.installApk(context, file)
                    OtaScope.FIRMWARE -> ota.applyFirmware(file)
                    OtaScope.HOST -> ota.applyHost(file)
                }
            }.onSuccess {
                _state.update {
                    it.copy(
                        updaterRunning = false,
                        otaMessage = if (scope == OtaScope.APP) "已启动系统安装器" else "更新完成",
                    )
                }
                refreshOtaStatus()
            }.onFailure { error ->
                _state.update { it.copy(updaterRunning = false, otaMessage = error.message ?: "更新失败") }
            }
        }
    }

    private fun startMonitor() {
        monitorJob?.cancel()
        val client = clientProvider() ?: return
        val ota = otaProvider()
        monitorJob = viewModelScope.launch {
            if (ota != null) {
                launch { ota.state.collect { applyOtaState(it) } }
                launch { ota.progressFlow().collect { applyOtaProgress(it) } }
            }
            launch { client.controlFlow().collect { applyControlFrame(it) } }
            launch {
                while (isActive) {
                    runCatching { client.otaStatus() }
                        .onSuccess { response -> _state.update { it.copy(otaStatus = response) } }
                    delay(OTA_STATUS_POLL_MS)
                }
            }
        }
    }

    private fun applyControlFrame(frame: JsonObject) {
        if (frame.stringField("t") != "status") return
        val status = runCatching {
            ApiJson.json.decodeFromString(StatusFrame.serializer(), frame.toString())
        }.getOrNull() ?: return
        _state.update { it.copy(status = status) }
    }

    private fun applyOtaProgress(frame: JsonObject) {
        val progress = runCatching {
            ApiJson.json.decodeFromString(OtaProgress.serializer(), frame.toString())
        }.getOrNull() ?: return
        _state.update {
            it.copy(
                otaStage = progress.stage,
                otaPercent = progress.percent.coerceIn(0, 100),
                otaBusy = progress.busy,
            )
        }
    }

    private fun applyOtaState(state: OtaState) {
        val text = when (state) {
            OtaState.Idle -> ""
            OtaState.Fetching -> "获取/下载中…"
            is OtaState.Downloaded -> "已校验 ${state.entry.version}"
            is OtaState.Uploading -> "上传中 ${state.pct}%"
            is OtaState.Applying -> "应用中 ${state.scope}"
            OtaState.Done -> "完成"
            is OtaState.Failed -> "失败：${state.msg}"
            OtaState.RollingBack -> "回滚中…"
        }
        _state.update { it.copy(otaMessage = text) }
    }

    private enum class OtaScope { APP, FIRMWARE, HOST }

    companion object {
        private const val DEFAULT_IP = "192.168.1.100"
        private const val DEFAULT_PORT = "8443"
        private const val OTA_STATUS_POLL_MS = 5_000L

        fun factory(container: AppContainer): ViewModelProvider.Factory =
            object : ViewModelProvider.Factory {
                @Suppress("UNCHECKED_CAST")
                override fun <T : ViewModel> create(modelClass: Class<T>): T = HomeViewModel(
                    ble = container.bleProvisioner,
                    store = container.secureStore,
                    context = container.applicationContext,
                    appVersion = appVersion(container.applicationContext),
                    clientProvider = { container.httpClientOrNull },
                    otaProvider = { container.otaCoordinatorOrNull },
                    connectHost = { ip, port, token -> container.connectHost(ip, port, token) },
                ) as T
            }

        private fun appVersion(context: Context): String = runCatching {
            context.packageManager.getPackageInfo(context.packageName, 0).versionName
        }.getOrNull().orEmpty()
    }
}

private fun JsonObject.stringField(key: String): String? =
    (this[key] as? JsonPrimitive)?.contentOrNull?.takeIf { it.isNotBlank() }

private fun JsonObject.intField(key: String): Int? = (this[key] as? JsonPrimitive)?.intOrNull