package com.xzcit.iir.network

import kotlinx.serialization.SerialName
import kotlinx.serialization.Serializable
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonElement
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.buildJsonObject
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.put

/**
 * Wire models for the Phase 1 REST and Phase 2 WebSocket protocol.
 * Unknown fields are ignored so the app tolerates host-side additions.
 * Phase 1 REST 与 Phase 2 WebSocket 协议线上模型；忽略未知字段以兼容上位机扩展。
 */
object ApiJson {
    val json: Json = Json {
        ignoreUnknownKeys = true
        encodeDefaults = false
        isLenient = true
    }
}

internal fun JsonObject.stringField(key: String): String? =
    (this[key] as? JsonPrimitive)?.contentOrNull?.takeIf { it.isNotBlank() }

// ---------------------------------------------------------------------------
// Settings / preferences
// ---------------------------------------------------------------------------

@Serializable
data class Prefs(
    @SerialName("manual_steer_invert") val manualSteerInvert: Boolean = false,
    @SerialName("camera_rotation_deg") val cameraRotationDeg: Int = 180,
    @SerialName("rtsp_publish_url") val rtspPublishUrl: String = "",
    @SerialName("web_port") val webPort: Int = 8443,
    @SerialName("force_https") val forceHttps: Boolean = true,
)

@Serializable
data class PrefsPatch(
    @SerialName("manual_steer_invert") val manualSteerInvert: Boolean? = null,
    @SerialName("camera_rotation_deg") val cameraRotationDeg: Int? = null,
    @SerialName("rtsp_publish_url") val rtspPublishUrl: String? = null,
    @SerialName("web_port") val webPort: Int? = null,
    @SerialName("force_https") val forceHttps: Boolean? = null,
)

@Serializable
data class PrefsEnvelope(
    val ok: Boolean = false,
    val prefs: Prefs? = null,
    val error: String? = null,
    val message: String? = null,
    @SerialName("camera_reload") val cameraReload: String? = null,
)

@Serializable
data class WebSettingsRequest(
    @SerialName("web_port") val webPort: Int,
    @SerialName("force_https") val forceHttps: Boolean,
)

@Serializable
data class WebSettingsResponse(
    val ok: Boolean = false,
    val error: String? = null,
    val message: String? = null,
    @SerialName("web_port") val webPort: Int? = null,
    @SerialName("force_https") val forceHttps: Boolean? = null,
    val caddy: String? = null,
    val reload: String? = null,
)

// ---------------------------------------------------------------------------
// Self-test
// ---------------------------------------------------------------------------

@Serializable
data class SelfTestItem(
    val id: String = "",
    val name: String = "",
    val status: String = "",
    val detail: JsonObject? = null,
    @SerialName("latency_ms") val latencyMs: Long = 0,
)

@Serializable
data class SelfTestReport(
    val ok: Boolean = false,
    val items: List<SelfTestItem> = emptyList(),
    @SerialName("total_ms") val totalMs: Long = 0,
)

// ---------------------------------------------------------------------------
// OTA REST
// ---------------------------------------------------------------------------

@Serializable
data class InterlockStatus(
    @SerialName("lock_id") val lockId: String = "",
    val name: String = "",
    val passed: Boolean = false,
    val detail: String = "",
)

@Serializable
data class OtaStatusResponse(
    val versions: Map<String, String> = emptyMap(),
    val interlocks: List<InterlockStatus> = emptyList(),
    val busy: Boolean = false,
    @SerialName("last_job") val lastJob: JsonObject? = null,
    val history: List<JsonObject> = emptyList(),
    val stage: String = "IDLE",
    val percent: Int = 0,
)

@Serializable
data class UploadPreview(
    @SerialName("package_id") val packageId: String = "",
    @SerialName("release_version") val releaseVersion: String = "",
    val target: JsonObject? = null,
    val artifacts: JsonObject? = null,
    val warnings: List<String> = emptyList(),
    val detail: JsonElement? = null,
)

@Serializable
data class ApplyRequest(
    val scope: String = "all",
    @SerialName("package_id") val packageId: String = "",
)

// ---------------------------------------------------------------------------
// Wi-Fi / network settings
// ---------------------------------------------------------------------------

@Serializable
data class WifiScanEntry(
    val ssid: String = "",
    val signal: Int = 0,
    val security: String = "",
    @SerialName("in_use") val inUse: Boolean = false,
)

@Serializable
data class WifiScanResponse(
    val ok: Boolean = false,
    val networks: List<WifiScanEntry> = emptyList(),
    val error: String? = null,
    val message: String? = null,
)

@Serializable
data class NetworkStatus(
    val state: String? = null,
    val ipv4: String? = null,
    val gateway: String? = null,
    val dns: List<String> = emptyList(),
)

@Serializable
data class NetworkResponse(
    val ok: Boolean = false,
    val network: NetworkStatus? = null,
    val error: String? = null,
    val message: String? = null,
)

@Serializable
data class WifiConnectRequest(
    val ssid: String,
    val password: String,
    @SerialName("ip_cidr") val ipCidr: String? = null,
    val gateway: String? = null,
    val dns: String? = null,
)

// ---------------------------------------------------------------------------
// /ws status frame (subset consumed by the UI)
// ---------------------------------------------------------------------------

@Serializable
data class BatteryView(
    @SerialName("voltage_v") val voltageV: Double? = null,
    val percent: Int? = null,
    val charging: Boolean = false,
    val state: String = "unknown",
    val text: String = "",
)

@Serializable
data class ChassisView(
    val state: String = "unknown",
    val age: Double? = null,
    @SerialName("voltage_v") val voltageV: Double? = null,
    @SerialName("mileage_m") val mileageM: Double? = null,
    val hz: Double? = null,
)

@Serializable
data class NodesView(
    @SerialName("camera_node") val cameraNode: String = "unknown",
    @SerialName("lidar_node") val lidarNode: String = "unknown",
    @SerialName("c50c_uart3_node") val c50cUart3Node: String = "unknown",
    @SerialName("chassis_status_node") val chassisStatusNode: String = "unknown",
    @SerialName("web_bridge") val webBridge: String = "unknown",
)

@Serializable
data class DriveSafetyView(
    val state: String = "unknown",
    val allowed: Boolean? = null,
    val reason: String? = null,
    val age: Double? = null,
)

@Serializable
data class TaskView(val state: String = "idle", val text: String = "")

@Serializable
data class StatusFrame(
    val t: String = "status",
    val mode: String = "",
    val chassis: ChassisView? = null,
    val battery: BatteryView? = null,
    val nodes: NodesView? = null,
    @SerialName("drive_safety") val driveSafety: DriveSafetyView? = null,
    val task: TaskView? = null,
    val host: JsonObject? = null,
) {
    companion object {
        internal fun fromMessage(message: JsonObject): StatusFrame? {
            if (message.stringField("t") != "status") return null
            return runCatching {
                ApiJson.json.decodeFromString(serializer(), message.toString())
            }.getOrNull()
        }
    }
}

// ---------------------------------------------------------------------------
// /ws/video and /ws/ota/progress frames
// ---------------------------------------------------------------------------

@Serializable
data class VideoFrame(
    val t: String = "img",
    val d: String = "",
    val w: Int = 0,
    val h: Int = 0,
    val fps: Double? = null,
    val mime: String = "image/png",
)

@Serializable
data class OtaProgress(
    val t: String = "",
    val stage: String = "IDLE",
    val percent: Int = 0,
    val busy: Boolean = false,
    val job: JsonObject? = null,
)

/**
 * Builders for `/ws` control frames, aligned with `web/js/app-teleop.js`.
 * 与 `web/js/app-teleop.js` 对齐的 `/ws` 控制帧构造器。
 */
object ControlCommands {
    fun manualLogin(token: String): JsonObject = buildJsonObject {
        put("t", "manual_login")
        put("token", token)
    }

    fun manualStart(speed: Double, direction: String, id: Int = 1): JsonObject = buildJsonObject {
        put("t", "manual_start")
        put("id", id)
        put("speed", speed)
        put("mode", "hold")
        put("direction", direction)
    }

    fun manualHeartbeat(): JsonObject = buildJsonObject { put("t", "manual_heartbeat") }
    fun manualStop(): JsonObject = buildJsonObject { put("t", "manual_stop") }
    fun motionStop(): JsonObject = buildJsonObject { put("t", "motion_stop") }
}
