package com.xzcit.iir.network

import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.onStart
import kotlinx.coroutines.withContext
import kotlinx.serialization.DeserializationStrategy
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.jsonObject
import okhttp3.MediaType.Companion.toMediaType
import okhttp3.MultipartBody
import okhttp3.OkHttpClient
import okhttp3.Request
import okhttp3.RequestBody.Companion.asRequestBody
import okhttp3.RequestBody.Companion.toRequestBody
import java.io.File
import java.net.URI
import java.security.SecureRandom
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.TimeUnit
import javax.net.ssl.SSLContext
import javax.net.ssl.TrustManager

/** Raised for non-2xx REST responses; the body never contains the token. 非 2xx REST 响应异常；响应体不含 Token。 */
class NetworkException(val code: Int, val body: String) : Exception("HTTP $code: ${body.take(200)}")

/**
 * OkHttp client for the Phase 1 REST API and the Phase 2 WebSocket channels.
 *
 * All requests carry `Authorization: Bearer <token>`. When [lanTrust] is enabled
 * the client trusts a self-signed certificate only for this configured host, keeps
 * the strict hostname check, and accepts that certificate further only while its
 * fingerprint matches the pin kept in [pinStore].
 * 面向 Phase 1 REST 与 Phase 2 WebSocket 的 OkHttp 客户端；所有请求携带
 * `Authorization: Bearer <token>`。启用 [lanTrust] 时仅对本配置主机信任自签名证书，
 * 保留严格主机名校验，并且要求该证书指纹与 [pinStore] 中固定的指纹一致。
 */
class IirHttpClient(
    baseUrl: String,
    private val token: String,
    lanTrust: Boolean = true,
    private val pinStore: CertPinStore = InMemoryCertPinStore(),
) {
    private val base: String = baseUrl.trimEnd('/')
    private val host: String = runCatching { URI(base).host }.getOrNull()?.takeIf { it.isNotBlank() } ?: base
    private val jsonMediaType = "application/json; charset=utf-8".toMediaType()
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)
    private val client: OkHttpClient = buildClient(lanTrust)
    private val channels = ConcurrentHashMap<String, WsChannel>()

    // -----------------------------------------------------------------------
    // REST
    // -----------------------------------------------------------------------

    suspend fun getPrefs(): Prefs {
        val envelope = decodeBody("GET", PREF_PATH, null, PrefsEnvelope.serializer())
        return envelope.prefs ?: throw NetworkException(0, envelope.error ?: "prefs_unavailable")
    }

    suspend fun putPrefs(patch: PrefsPatch): Prefs {
        val envelope = decodeBody(
            "PUT",
            PREF_PATH,
            ApiJson.json.encodeToString(PrefsPatch.serializer(), patch),
            PrefsEnvelope.serializer(),
        )
        return envelope.prefs ?: throw NetworkException(0, envelope.error ?: "prefs_update_failed")
    }

    suspend fun selfTest(): SelfTestReport =
        decodeBody("POST", SELF_TEST_PATH, "{}", SelfTestReport.serializer())

    suspend fun otaStatus(): OtaStatusResponse =
        decodeBody("GET", OTA_STATUS_PATH, null, OtaStatusResponse.serializer())

    suspend fun otaUpload(packageFile: File): UploadPreview {
        val multipart = MultipartBody.Builder()
            .setType(MultipartBody.FORM)
            .addFormDataPart(
                "file",
                packageFile.name,
                packageFile.asRequestBody("application/gzip".toMediaType()),
            )
            .build()
        val text = execute(requestBuilder(OTA_UPLOAD_PATH).post(multipart).build())
        return ApiJson.json.decodeFromString(UploadPreview.serializer(), text)
    }

    suspend fun otaApply(scope: String, packageId: String = ""): JsonObject = executeObject(
        "POST",
        OTA_APPLY_PATH,
        ApiJson.json.encodeToString(ApplyRequest.serializer(), ApplyRequest(scope, packageId)),
    )

    suspend fun otaRollback(): JsonObject = executeObject("POST", OTA_ROLLBACK_PATH, "{}")

    suspend fun wifiScan(): List<WifiScanEntry> =
        decodeBody("GET", WIFI_SCAN_PATH, null, WifiScanResponse.serializer()).networks

    suspend fun networkStatus(): NetworkStatus {
        val response = decodeBody("GET", NETWORK_STATUS_PATH, null, NetworkResponse.serializer())
        return response.network ?: throw NetworkException(0, response.error ?: "network_status_unavailable")
    }

    suspend fun wifiConnect(
        ssid: String,
        password: String,
        ipCidr: String? = null,
        gateway: String? = null,
        dns: String? = null,
    ): JsonObject = executeObject(
        "POST",
        WIFI_CONNECT_PATH,
        ApiJson.json.encodeToString(
            WifiConnectRequest.serializer(),
            WifiConnectRequest(ssid, password, ipCidr, gateway, dns),
        ),
    )

    suspend fun putWeb(webPort: Int, forceHttps: Boolean): WebSettingsResponse = decodeBody(
        "PUT",
        WEB_SETTINGS_PATH,
        ApiJson.json.encodeToString(WebSettingsRequest.serializer(), WebSettingsRequest(webPort, forceHttps)),
        WebSettingsResponse.serializer(),
    )

    // -----------------------------------------------------------------------
    // WebSocket
    // -----------------------------------------------------------------------

    fun controlFlow(): Flow<JsonObject> = channel(CONTROL_PATH).let { ch ->
        ch.messages.onStart { ch.ensureConnected() }
    }

    fun videoFlow(): Flow<JsonObject> = channel(VIDEO_PATH).let { ch ->
        ch.messages.onStart { ch.ensureConnected() }
    }

    fun otaProgressFlow(): Flow<JsonObject> = channel(OTA_PROGRESS_PATH).let { ch ->
        ch.messages.onStart { ch.ensureConnected() }
    }

    fun sendControl(payload: JsonObject): Boolean = sendControl(payload.toString())

    fun sendControl(payload: String): Boolean = channel(CONTROL_PATH).send(payload)

    /** Close sockets and release the shared worker pool. 关闭套接字并释放共享线程池。 */
    fun close() {
        channels.values.forEach { it.close() }
        channels.clear()
        scope.cancel()
        client.dispatcher.executorService.shutdown()
        client.connectionPool.evictAll()
    }

    // -----------------------------------------------------------------------
    // Internals
    // -----------------------------------------------------------------------

    private fun buildClient(lanTrust: Boolean): OkHttpClient {
        val builder = OkHttpClient.Builder()
            .connectTimeout(10, TimeUnit.SECONDS)
            .readTimeout(30, TimeUnit.SECONDS)
            .writeTimeout(60, TimeUnit.SECONDS)
        if (lanTrust) {
            val trustManager = LanTrust.trustManagerFor(host, pinStore)
            val sslContext = SSLContext.getInstance("TLS")
            sslContext.init(null, arrayOf<TrustManager>(trustManager), SecureRandom())
            builder.sslSocketFactory(sslContext.socketFactory, trustManager)
            // Keep the strict hostname check: the peer certificate must be valid
            // for this exact host, so the configured robot cannot be impersonated.
            // 保留严格主机名校验：对端证书必须对该主机有效，配置的小车不可被冒充。
            builder.hostnameVerifier(LanTrust.hostnameVerifierFor(host))
        }
        return builder.build()
    }

    private fun requestBuilder(path: String): Request.Builder =
        Request.Builder().url(base + path).apply {
            if (token.isNotBlank()) header("Authorization", "Bearer $token")
        }

    private fun buildRequest(method: String, path: String, body: String?): Request {
        val builder = requestBuilder(path)
        return when (method.uppercase()) {
            "GET" -> builder.get().build()
            "POST" -> builder.post((body ?: "").toRequestBody(jsonMediaType)).build()
            "PUT" -> builder.put((body ?: "").toRequestBody(jsonMediaType)).build()
            else -> throw IllegalArgumentException("unsupported method $method")
        }
    }

    private suspend fun execute(request: Request): String = withContext(Dispatchers.IO) {
        client.newCall(request).execute().use { response ->
            val body = response.body?.string().orEmpty()
            if (!response.isSuccessful) throw NetworkException(response.code, body)
            body
        }
    }

    private suspend fun <T> decodeBody(
        method: String,
        path: String,
        body: String?,
        deserializer: DeserializationStrategy<T>,
    ): T {
        val text = execute(buildRequest(method, path, body))
        return ApiJson.json.decodeFromString(deserializer, text)
    }

    private suspend fun executeObject(method: String, path: String, body: String?): JsonObject {
        val text = execute(buildRequest(method, path, body))
        return ApiJson.json.parseToJsonElement(text).jsonObject
    }

    private fun channel(path: String): WsChannel = channels.getOrPut(path) {
        WsChannel(client, wsUrl(path), token, scope)
    }

    private fun wsUrl(path: String): String {
        val root = when {
            base.startsWith("https://") -> "wss://" + base.removePrefix("https://")
            base.startsWith("http://") -> "ws://" + base.removePrefix("http://")
            else -> "ws://$base"
        }
        return root + path
    }

    private companion object {
        const val PREF_PATH = "/api/settings/prefs"
        const val SELF_TEST_PATH = "/api/self-test"
        const val OTA_STATUS_PATH = "/api/ota/status"
        const val OTA_UPLOAD_PATH = "/api/ota/upload"
        const val OTA_APPLY_PATH = "/api/ota/apply"
        const val OTA_ROLLBACK_PATH = "/api/ota/rollback"
        const val WIFI_SCAN_PATH = "/api/settings/wifi/scan"
        const val NETWORK_STATUS_PATH = "/api/settings/network"
        const val WIFI_CONNECT_PATH = "/api/settings/wifi/connect"
        const val WEB_SETTINGS_PATH = "/api/settings/web"

        const val CONTROL_PATH = "/ws"
        const val VIDEO_PATH = "/ws/video"
        const val OTA_PROGRESS_PATH = "/ws/ota/progress"
    }
}