package com.xzcit.iir.data

import android.content.Context
import android.content.SharedPreferences
import androidx.security.crypto.EncryptedSharedPreferences
import androidx.security.crypto.MasterKey
import com.xzcit.iir.network.CertPinStore

/**
 * Persisted robot connection target. [toString] redacts the token so accidental
 * logging never leaks the credential.
 * 持久化的机器人连接目标；[toString] 对 Token 脱敏，避免误打印泄露。
 */
data class HostConfig(val ip: String, val port: Int, val token: String) {
    override fun toString(): String = "HostConfig(ip=$ip, port=$port, token=***)"
}

/**
 * Encrypted host-credential storage backed by [EncryptedSharedPreferences].
 * The admin token is encrypted at rest and never written to Logcat.
 * Also keeps the per-host TLS leaf-certificate pins ([CertPinStore]) so the pin
 * survives restarts and cannot be reset by a full power cycle.
 * 基于 [EncryptedSharedPreferences] 的主机凭据加密存储；管理员 Token 静态加密且不进日志。
 * 同时保存每台主机的 TLS 叶证书指纹（[CertPinStore]），使指纹跨重启保留、不能靠断电重置。
 */
class SecureStore(context: Context) : CertPinStore {

    private val prefs: SharedPreferences by lazy {
        val masterKey = MasterKey.Builder(context.applicationContext)
            .setKeyScheme(MasterKey.KeyScheme.AES256_GCM)
            .build()
        EncryptedSharedPreferences.create(
            context.applicationContext,
            FILE_NAME,
            masterKey,
            EncryptedSharedPreferences.PrefKeyEncryptionScheme.AES256_SIV,
            EncryptedSharedPreferences.PrefValueEncryptionScheme.AES256_GCM,
        )
    }

    fun saveHost(ip: String, port: Int, token: String) {
        prefs.edit()
            .putString(KEY_IP, ip)
            .putInt(KEY_PORT, port)
            .putString(KEY_TOKEN, token)
            .apply()
    }

    fun loadHost(): HostConfig? {
        val ip = prefs.getString(KEY_IP, null)?.takeIf { it.isNotBlank() } ?: return null
        val port = prefs.getInt(KEY_PORT, 0).takeIf { it in 1..65535 } ?: return null
        val token = prefs.getString(KEY_TOKEN, null) ?: return null
        return HostConfig(ip, port, token)
    }

    fun clear() {
        prefs.edit().clear().apply()
    }

    override fun getPin(host: String): String? =
        prefs.getString(pinKey(host), null)?.takeIf { it.isNotBlank() }

    override fun savePin(host: String, sha256Hex: String) {
        prefs.edit().putString(pinKey(host), sha256Hex.lowercase()).apply()
    }

    override fun clearPin(host: String) {
        prefs.edit().remove(pinKey(host)).apply()
    }

    private fun pinKey(host: String): String = "$PIN_KEY_PREFIX${host.trim().lowercase()}"

    private companion object {
        const val FILE_NAME = "iir_secure_prefs"
        const val KEY_IP = "host_ip"
        const val KEY_PORT = "host_port"
        const val KEY_TOKEN = "host_token"
        const val PIN_KEY_PREFIX = "tls_pin_"
    }
}