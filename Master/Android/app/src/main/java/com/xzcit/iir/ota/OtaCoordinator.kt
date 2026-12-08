package com.xzcit.iir.ota

import android.content.Context
import com.xzcit.iir.network.IirHttpClient
import com.xzcit.iir.network.NetworkException
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.withContext
import kotlinx.serialization.json.JsonObject
import okhttp3.OkHttpClient
import okhttp3.Request
import java.io.File
import java.security.MessageDigest
import java.util.concurrent.TimeUnit

/**
 * Finite states of the Phone-Relay OTA flow.
 * Phone-Relay OTA 流程的有限状态。
 */
sealed interface OtaState {
    data object Idle : OtaState
    data object Fetching : OtaState
    data class Downloaded(val entry: ReleaseEntry) : OtaState
    data class Uploading(val pct: Int) : OtaState
    data class Applying(val scope: String) : OtaState
    data object Done : OtaState
    data class Failed(val msg: String) : OtaState
    data object RollingBack : OtaState
}

/**
 * Drives the Phone-Relay OTA path: pull `latest.json` from the public release,
 * cache the download and verify SHA-256, then hand the package to the robot's
 * REST apply/rollback endpoints. The injected [IirHttpClient] is bound to the
 * robot host + token and is used only for upload/apply/rollback; manifest fetch
 * and artifact download use a separate token-free client so the public release
 * is reached directly (never through the LAN-trust robot connection).
 * 驱动 Phone-Relay OTA：从公网 Release 拉 `latest.json`，缓存下载并校验 SHA-256，
 * 再把包交给小车 REST 的应用/回滚端点。注入的 [IirHttpClient] 绑定小车主机与
 * Token，仅用于上传/应用/回滚；清单获取与产物下载使用独立的无 Token 客户端，
 * 直连公网 Release（绝不走小车 LAN 信任连接）。
 */
class OtaCoordinator(
    private val client: IirHttpClient,
    private val downloadDir: File = File(System.getProperty("java.io.tmpdir") ?: ".", "xzcit-iir-ota"),
) {
    private val _state = MutableStateFlow<OtaState>(OtaState.Idle)
    val state: StateFlow<OtaState> = _state.asStateFlow()

    private val publicClient: OkHttpClient = OkHttpClient.Builder()
        .connectTimeout(15, TimeUnit.SECONDS)
        .readTimeout(120, TimeUnit.SECONDS)
        .build()

    /**
     * Fetch and parse the release manifest, optionally via a mirror base that
     * also serves the artifacts.
     * 获取并解析 Release 清单；可选通过同时托管产物的镜像基址访问。
     */
    suspend fun fetchLatest(mirror: String? = null): LatestManifest = withContext(Dispatchers.IO) {
        _state.value = OtaState.Fetching
        try {
            val manifestUrl = if (mirror.isNullOrBlank()) LatestManifest.GITHUB_LATEST_URL else mirror.trimEnd('/') + "/latest.json"
            val text = publicClient.newCall(Request.Builder().url(manifestUrl).get().build()).execute().use { response ->
                if (!response.isSuccessful) throw NetworkException(response.code, "manifest fetch failed")
                response.body?.string() ?: throw NetworkException(response.code, "empty manifest")
            }
            val manifest = LatestManifest.parse(text, mirror)
            _state.value = OtaState.Idle
            manifest
        } catch (error: Exception) {
            _state.value = OtaState.Failed(error.message ?: "fetch failed")
            throw error
        }
    }

    /**
     * Download [entry] into the cache and verify its SHA-256 before returning.
     * A mismatch deletes the partial file and fails without installing.
     * 下载 [entry] 到缓存并在返回前校验 SHA-256；不匹配则删除临时文件且不安装。
     */
    suspend fun download(entry: ReleaseEntry): File = withContext(Dispatchers.IO) {
        _state.value = OtaState.Fetching
        val directory = downloadDir.apply { mkdirs() }
        val target = File(directory, cacheFileName(entry))
        try {
            // Fail closed before any network access: a manifest entry whose SHA-256
            // is missing or malformed can never be verified, so it must not download.
            // 联网前先失败：清单条目缺少或格式错误的 SHA-256 永远无法校验，不得下载。
            val expected = entry.sha256.trim()
            if (!SHA256_HEX.matches(expected)) {
                throw IllegalStateException("missing or invalid SHA-256 in release manifest")
            }
            publicClient.newCall(Request.Builder().url(entry.url).get().build()).execute().use { response ->
                if (!response.isSuccessful) throw NetworkException(response.code, "download failed")
                val body = response.body ?: throw NetworkException(response.code, "empty body")
                val digest = MessageDigest.getInstance("SHA-256")
                target.outputStream().use { output ->
                    body.byteStream().use { input ->
                        val buffer = ByteArray(DEFAULT_BUFFER_SIZE)
                        while (true) {
                            val read = input.read(buffer)
                            if (read < 0) break
                            digest.update(buffer, 0, read)
                            output.write(buffer, 0, read)
                        }
                    }
                }
                val actual = digest.digest().joinToString("") { "%02x".format(it.toInt() and 0xff) }
                // Unconditional: the digest is always compared, never skipped.
                // 无条件比对：摘要始终比对，不存在跳过的情况。
                if (!actual.equals(expected, ignoreCase = true)) {
                    target.delete()
                    throw IllegalStateException("SHA-256 mismatch: expected=$expected actual=$actual")
                }
            }
            _state.value = OtaState.Downloaded(entry)
            target
        } catch (error: Exception) {
            _state.value = OtaState.Failed(error.message ?: "download failed")
            throw error
        }
    }

    /** Upload then apply a firmware-scope package. 上传并应用 firmware 范围包。 */
    suspend fun applyFirmware(file: File) = applyScope("firmware", file)

    /** Upload then apply a host-scope package (backend maps host to master). 上传并应用 host 范围包（后端映射 master）。 */
    suspend fun applyHost(file: File) = applyScope("host", file)

    /** Ask the robot to roll back the last applied package. 请求小车回滚上次应用的包。 */
    suspend fun rollback() {
        _state.value = OtaState.RollingBack
        try {
            client.otaRollback()
            _state.value = OtaState.Done
        } catch (error: Exception) {
            _state.value = OtaState.Failed(failureMessage(error))
            throw error
        }
    }

    /** Subscribe to `/ws/ota/progress` frames for upload/apply progress. 订阅 `/ws/ota/progress` 进度帧。 */
    fun progressFlow(): Flow<JsonObject> = client.otaProgressFlow()

    /** Install a downloaded APK through the system installer. 通过系统安装器安装已下载的 APK。 */
    fun installApk(context: Context, apk: File) = ApkInstaller.install(context, apk)

    private suspend fun applyScope(scope: String, file: File) {
        _state.value = OtaState.Uploading(0)
        try {
            val preview = client.otaUpload(file)
            _state.value = OtaState.Applying(scope)
            client.otaApply(scope, preview.packageId)
            _state.value = OtaState.Done
        } catch (error: Exception) {
            _state.value = OtaState.Failed(failureMessage(error))
            throw error
        }
    }

    private fun failureMessage(error: Exception): String {
        if (error is NetworkException && error.code == HTTP_CONFLICT) return "robot busy (409)"
        return error.message ?: "ota failed"
    }

    private fun cacheFileName(entry: ReleaseEntry): String {
        val fromUrl = entry.url.substringAfterLast('/').substringBefore('?')
        val version = entry.version.ifBlank { "unknown" }
        return when {
            fromUrl.endsWith(".apk", ignoreCase = true) -> "xzcit-iir-app-$version.apk"
            fromUrl.endsWith(".tar.gz", ignoreCase = true) -> "xzcit-iir-ota-$version.tar.gz"
            else -> "xzcit-iir-ota-$version.tar.gz"
        }
    }

    private companion object {
        const val HTTP_CONFLICT = 409

        /** Exactly 64 hex characters; anything else is rejected before downloading. 仅接受 64 位十六进制。 */
        val SHA256_HEX = Regex("^[0-9a-fA-F]{64}$")
    }
}