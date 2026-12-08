package com.xzcit.iir

import android.content.Context
import com.xzcit.iir.ble.AndroidBleProvisioner
import com.xzcit.iir.ble.BleProvisioner
import com.xzcit.iir.data.HostConfig
import com.xzcit.iir.data.SecureStore
import com.xzcit.iir.network.IirHttpClient
import com.xzcit.iir.ota.OtaCoordinator
import java.io.File

/**
 * Manual dependency container, held by [IirApplication].
 *
 * Hilt/KSP are intentionally not used; BLE, network, OTA and encrypted storage
 * singletons are exposed here as plain `val`s / factory methods so screens
 * receive them through constructor injection. The network and OTA singletons
 * are rebuilt together whenever [connectHost] switches to a new robot host.
 * 手工依赖容器，由 [IirApplication] 持有。按设计不引入 Hilt/KSP：在此以普通
 * `val`/工厂方法暴露 BLE、网络、OTA 与加密存储单例，页面通过构造注入获得依赖。
 * 切换主机时 [connectHost] 会同步重建网络与 OTA 单例。
 */
class AppContainer(context: Context) {

    val applicationContext: Context = context.applicationContext

    val secureStore: SecureStore by lazy { SecureStore(applicationContext) }

    val bleProvisioner: BleProvisioner by lazy { AndroidBleProvisioner(applicationContext) }

    @Volatile
    private var httpClientRef: IirHttpClient? = null

    @Volatile
    private var otaCoordinatorRef: OtaCoordinator? = null

    /**
     * Network singleton for the configured host, restoring the last saved host
     * on first access; null when no host has ever been configured.
     * 已配置主机的网络单例，首次访问时恢复上次保存的主机；从未配置则返回 null。
     */
    val httpClientOrNull: IirHttpClient?
        get() = httpClientRef ?: synchronized(this) {
            httpClientRef ?: runCatching { secureStore.loadHost() }.getOrNull()?.let { host ->
                buildClient(host.ip, host.port, host.token, lanTrust = true).also { httpClientRef = it }
            }
        }

    /** Non-null network singleton; throws when no host is configured. 非空网络单例；未配置主机则抛异常。 */
    val httpClient: IirHttpClient
        get() = httpClientOrNull ?: throw IllegalStateException("host not configured; call connectHost() first")

    /** OTA coordinator bound to the current host client, or null if unconfigured. 绑定当前主机的 OTA 协调器；未配置则为 null。 */
    val otaCoordinatorOrNull: OtaCoordinator?
        get() {
            val client = httpClientOrNull ?: return null
            return otaCoordinatorRef ?: synchronized(this) {
                otaCoordinatorRef ?: OtaCoordinator(client, downloadDir()).also { otaCoordinatorRef = it }
            }
        }

    /** Non-null OTA coordinator; throws when no host is configured. 非空 OTA 协调器；未配置主机则抛异常。 */
    val otaCoordinator: OtaCoordinator
        get() = otaCoordinatorOrNull ?: throw IllegalStateException("host not configured; call connectHost() first")

    /**
     * Persist [ip]/[port]/[token] and rebuild the network + OTA singletons for
     * that host. The previous client is closed so stale sockets cannot leak.
     * 持久化主机并为其重建网络与 OTA 单例；旧客户端会关闭以避免套接字残留。
     */
    fun connectHost(ip: String, port: Int, token: String, lanTrust: Boolean = true): IirHttpClient =
        synchronized(this) {
            secureStore.saveHost(ip, port, token)
            httpClientRef?.close()
            buildClient(ip, port, token, lanTrust).also { client ->
                httpClientRef = client
                otaCoordinatorRef = OtaCoordinator(client, downloadDir())
            }
        }

    /** Backwards-compatible alias of [connectHost]. [connectHost] 的兼容别名。 */
    fun updateHost(ip: String, port: Int, token: String, lanTrust: Boolean = true): IirHttpClient =
        connectHost(ip, port, token, lanTrust)

    fun currentHost(): HostConfig? = secureStore.loadHost()

    private fun downloadDir(): File = File(applicationContext.cacheDir, OTA_DOWNLOAD_DIR).apply { mkdirs() }

    /**
     * Build the client for [ip]. Pins live in [secureStore], so the TLS trust-on-
     * first-use decision for a host survives app restarts.
     * 为 [ip] 构建客户端；指纹存于 [secureStore]，因此主机的 TLS 首次使用信任决定
     * 可跨应用重启保留。
     */
    private fun buildClient(ip: String, port: Int, token: String, lanTrust: Boolean): IirHttpClient =
        IirHttpClient(
            baseUrl = "https://$ip:$port",
            token = token,
            lanTrust = lanTrust,
            pinStore = secureStore,
        )

    private companion object {
        const val OTA_DOWNLOAD_DIR = "xzcit-iir-ota"
    }
}