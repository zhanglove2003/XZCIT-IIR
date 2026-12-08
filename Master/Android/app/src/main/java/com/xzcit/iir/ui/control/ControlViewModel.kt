package com.xzcit.iir.ui.control

import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.util.Base64
import androidx.lifecycle.ViewModel
import androidx.lifecycle.ViewModelProvider
import androidx.lifecycle.viewModelScope
import com.xzcit.iir.AppContainer
import com.xzcit.iir.data.SecureStore
import com.xzcit.iir.network.ApiJson
import com.xzcit.iir.network.ControlCommands
import com.xzcit.iir.network.IirHttpClient
import com.xzcit.iir.network.StatusFrame
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.booleanOrNull
import kotlinx.serialization.json.buildJsonObject
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.longOrNull
import kotlinx.serialization.json.put

private const val DEFAULT_SPEED = 0.4f
private const val MAX_SPEED = 0.8f
private const val HEARTBEAT_MS = 150L

/**
 * Control screen state. Frames are decoded off the main thread; the current
 * direction is the last pressed key so overlapping presses behave like the web
 * teleop page.
 * 控制页状态；帧在主线程外解码；当前方向取最后按下的键，与 Web 遥操作一致。
 */
data class ControlUiState(
    val videoFrame: Bitmap? = null,
    val batteryPercent: Int? = null,
    val batteryVoltage: Double? = null,
    val latencyMs: Long? = null,
    val safetyState: String = "unknown",
    val safetyAllowed: Boolean? = null,
    val safetyReason: String? = null,
    val authed: Boolean = false,
    val message: String = "",
    val speed: Float = DEFAULT_SPEED,
    val pressedDirection: String? = null,
    val hasHost: Boolean = false,
)

/**
 * Control ViewModel: consumes `/ws/video` frames and sends the manual protocol
 * (`manual_login`/`manual_start`/`manual_heartbeat`/`manual_stop`/`motion_stop`).
 * 控制 ViewModel：消费 `/ws/video` 帧并发送手动协议
 * （`manual_login`/`manual_start`/`manual_heartbeat`/`manual_stop`/`motion_stop`）。
 */
class ControlViewModel(
    private val store: SecureStore,
    private val clientProvider: () -> IirHttpClient?,
) : ViewModel() {

    private val _state = MutableStateFlow(ControlUiState())
    val state: StateFlow<ControlUiState> = _state.asStateFlow()

    private val pressed = LinkedHashSet<String>()
    private var connectionJob: Job? = null
    private var heartbeatJob: Job? = null

    init {
        attach()
    }

    /** Rebind to the current host client. 重新绑定当前主机客户端。 */
    fun attach() {
        connectionJob?.cancel()
        stopHeartbeat()
        pressed.clear()
        _state.update { it.copy(pressedDirection = null, authed = false) }

        val client = clientProvider()
        if (client == null) {
            _state.update { it.copy(hasHost = false, message = "请先在首页连接主机") }
            return
        }
        val token = runCatching { store.loadHost()?.token }.getOrNull().orEmpty()
        _state.update { it.copy(hasHost = true, message = "") }

        connectionJob = viewModelScope.launch {
            // Start collectors first so the auth reply cannot be dropped.
            // 先启动收集器，避免鉴权回执在收集前被丢弃。
            launch { client.controlFlow().collect { handleControlFrame(it) } }
            launch { client.videoFlow().collect { handleVideoFrame(it) } }
            client.sendControl(viewFrame())
            launch {
                while (isActive) {
                    if (!_state.value.authed) client.sendControl(ControlCommands.manualLogin(token))
                    delay(2_000)
                }
            }
            launch {
                while (isActive) {
                    client.sendControl(viewFrame())
                    delay(1_000)
                }
            }
            launch {
                while (isActive) {
                    client.sendControl(pingFrame())
                    delay(2_000)
                }
            }
        }
    }

    fun setSpeed(value: Float) {
        val speed = value.coerceIn(0f, MAX_SPEED)
        _state.update { it.copy(speed = speed) }
        val direction = pressed.lastOrNull() ?: return
        if (_state.value.authed) {
            clientProvider()?.sendControl(ControlCommands.manualStart(speed.toDouble(), direction))
        }
    }

    /** Press-and-hold start for a direction. 方向键按下并保持。 */
    fun press(direction: String) {
        val client = clientProvider()
        if (client == null) {
            _state.update { it.copy(message = "请先在首页连接主机") }
            return
        }
        if (!_state.value.authed) {
            client.sendControl(ControlCommands.manualLogin(runCatching { store.loadHost()?.token }.getOrNull().orEmpty()))
            _state.update { it.copy(message = "鉴权中…") }
        }
        pressed.remove(direction)
        pressed.add(direction)
        _state.update { it.copy(pressedDirection = direction) }
        client.sendControl(ControlCommands.manualStart(_state.value.speed.toDouble(), direction))
        startHeartbeat(client)
    }

    /** Release one direction; stop only when no direction remains. 松开方向键；全部松开才停车。 */
    fun release(direction: String) {
        pressed.remove(direction)
        val client = clientProvider()
        val last = pressed.lastOrNull()
        if (last == null) {
            stopHeartbeat()
            client?.sendControl(ControlCommands.manualStop())
            _state.update { it.copy(pressedDirection = null) }
        } else {
            _state.update { it.copy(pressedDirection = last) }
            client?.sendControl(ControlCommands.manualStart(_state.value.speed.toDouble(), last))
        }
    }

    /** Stop every held direction and send `manual_stop`. 停止全部按键并发送 `manual_stop`。 */
    fun stopAll() {
        val wasActive = pressed.isNotEmpty()
        pressed.clear()
        stopHeartbeat()
        if (wasActive) clientProvider()?.sendControl(ControlCommands.manualStop())
        _state.update { it.copy(pressedDirection = null) }
    }

    /** Emergency stop always sends `motion_stop`. 急停始终发送 `motion_stop`。 */
    fun estop() {
        pressed.clear()
        stopHeartbeat()
        clientProvider()?.sendControl(ControlCommands.motionStop())
        _state.update { it.copy(pressedDirection = null, message = "急停已发送") }
    }

    private fun startHeartbeat(client: IirHttpClient) {
        if (heartbeatJob?.isActive == true) return
        heartbeatJob = viewModelScope.launch {
            while (isActive) {
                client.sendControl(ControlCommands.manualHeartbeat())
                delay(HEARTBEAT_MS)
            }
        }
    }

    private fun stopHeartbeat() {
        heartbeatJob?.cancel()
        heartbeatJob = null
    }

    private fun handleControlFrame(frame: JsonObject) {
        when (frame.stringField("t")) {
            "manual_auth" -> {
                val ok = (frame["ok"] as? JsonPrimitive)?.booleanOrNull ?: false
                _state.update {
                    it.copy(
                        authed = ok,
                        message = if (ok) "" else "控制鉴权失败，请检查 Token",
                    )
                }
                if (ok) {
                    pressed.lastOrNull()?.let { direction ->
                        clientProvider()?.sendControl(
                            ControlCommands.manualStart(_state.value.speed.toDouble(), direction),
                        )
                    }
                }
            }

            "pong" -> {
                val sent = frame.longField("ts") ?: return
                val latency = (System.currentTimeMillis() - sent).coerceAtLeast(0L)
                _state.update { it.copy(latencyMs = latency) }
            }

            "status" -> applyStatus(frame)
            "manual_error" -> {
                val message = frame.stringField("message") ?: "控制错误"
                _state.update { it.copy(message = message) }
            }
        }
    }

    private fun applyStatus(frame: JsonObject) {
        val status = runCatching {
            ApiJson.json.decodeFromString(StatusFrame.serializer(), frame.toString())
        }.getOrNull() ?: return
        val battery = status.battery
        val safety = status.driveSafety
        _state.update {
            it.copy(
                batteryPercent = battery?.percent,
                batteryVoltage = battery?.voltageV,
                safetyState = safety?.state ?: "unknown",
                safetyAllowed = safety?.allowed,
                safetyReason = safety?.reason,
            )
        }
    }

    private suspend fun handleVideoFrame(frame: JsonObject) {
        if (frame.stringField("t") != "img") return
        val mime = frame.stringField("mime")
        if (mime != null && !mime.startsWith("image/")) return
        val data = frame.stringField("d") ?: return
        val bitmap = withContext(Dispatchers.Default) { decodeImage(data) }
        if (bitmap != null) {
            _state.update { it.copy(videoFrame = bitmap) }
        }
    }

    private fun decodeImage(data: String): Bitmap? = runCatching {
        val bytes = Base64.decode(data, Base64.DEFAULT)
        if (bytes.isEmpty()) null else BitmapFactory.decodeByteArray(bytes, 0, bytes.size)
    }.getOrNull()

    private fun viewFrame(): JsonObject = buildJsonObject {
        put("t", "view")
        put("page", "control")
    }

    private fun pingFrame(): JsonObject = buildJsonObject {
        put("t", "ping")
        put("ts", System.currentTimeMillis())
    }

    override fun onCleared() {
        if (pressed.isNotEmpty()) clientProvider()?.sendControl(ControlCommands.manualStop())
        stopHeartbeat()
        connectionJob?.cancel()
        super.onCleared()
    }

    companion object {
        fun factory(container: AppContainer): ViewModelProvider.Factory =
            object : ViewModelProvider.Factory {
                @Suppress("UNCHECKED_CAST")
                override fun <T : ViewModel> create(modelClass: Class<T>): T = ControlViewModel(
                    store = container.secureStore,
                    clientProvider = { container.httpClientOrNull },
                ) as T
            }
    }
}

private fun JsonObject.stringField(key: String): String? =
    (this[key] as? JsonPrimitive)?.contentOrNull?.takeIf { it.isNotBlank() }

private fun JsonObject.longField(key: String): Long? = (this[key] as? JsonPrimitive)?.longOrNull