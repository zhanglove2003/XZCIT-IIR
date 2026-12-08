package com.xzcit.iir.network

import java.security.GeneralSecurityException
import java.security.KeyStore
import java.security.MessageDigest
import java.security.cert.CertificateException
import java.security.cert.X509Certificate
import java.util.concurrent.ConcurrentHashMap
import javax.net.ssl.HostnameVerifier
import javax.net.ssl.HttpsURLConnection
import javax.net.ssl.SSLSession
import javax.net.ssl.TrustManagerFactory
import javax.net.ssl.X509TrustManager

/**
 * Per-host store of pinned TLS leaf-certificate fingerprints (SHA-256 hex).
 * 按主机保存的 TLS 叶证书指纹（SHA-256 十六进制）仓库。
 */
interface CertPinStore {
    /** Pinned lowercase SHA-256 hex for [host], or null when nothing is pinned yet. 该主机已固定的指纹；未固定时为 null。 */
    fun getPin(host: String): String?

    /** Remember [sha256Hex] as the only acceptable leaf fingerprint for [host]. 把该指纹固定为该主机唯一可接受的叶证书指纹。 */
    fun savePin(host: String, sha256Hex: String)

    /** Forget the pin for [host]. 清除该主机的指纹。 */
    fun clearPin(host: String)
}

/**
 * Process-local [CertPinStore]. The app binds [com.xzcit.iir.data.SecureStore]
 * instead so pins survive restarts; this one backs unit tests and default
 * constructor arguments.
 * 进程内 [CertPinStore]。应用实际绑定 [com.xzcit.iir.data.SecureStore] 使指纹可跨
 * 重启保留；本实现用于单测与默认构造参数。
 */
class InMemoryCertPinStore : CertPinStore {

    private val pins = ConcurrentHashMap<String, String>()

    override fun getPin(host: String): String? = pins[normalize(host)]

    override fun savePin(host: String, sha256Hex: String) {
        pins[normalize(host)] = sha256Hex.lowercase()
    }

    override fun clearPin(host: String) {
        pins.remove(normalize(host))
    }

    private fun normalize(host: String): String = host.trim().lowercase()
}

/**
 * Trust manager and hostname verifier scoped to a single configured robot host.
 *
 * The platform trust manager stays authoritative. A self-signed leaf is accepted
 * only as a fallback, only when it is the sole certificate of the chain, verifies
 * against its own public key and is currently valid — and then only when its
 * SHA-256 fingerprint matches the one pinned for that host. The first accepted
 * certificate is pinned (trust on first use), so a swapped certificate on the
 * same host is rejected instead of silently trusted.
 * 仅面向单台已配置小车主机的信任管理器与主机名校验器。平台信任链始终有效；自签
 * 名叶证书仅作兜底，且必须满足：链中只有这一张、能用自身公钥验签、当前在有效期
 * 内，并且其 SHA-256 指纹与该主机已固定的指纹一致。首次通过即固定（首次使用即
 * 信任），此后同一主机换成另一张证书会被拒绝，而不是被默默信任。
 */
object LanTrust {

    /** Platform verifier: SAN/IP-SAN aware on Android, JDK verifier in unit tests. 平台校验器：Android 上按 SAN/IP SAN 校验，单测中为 JDK 实现。 */
    private val platformHostnameVerifier: HostnameVerifier =
        HttpsURLConnection.getDefaultHostnameVerifier()

    fun trustManagerFor(host: String, pinStore: CertPinStore): X509TrustManager {
        val delegate = defaultTrustManager()
        val normalizedHost = host.trim().lowercase()
        return object : X509TrustManager {
            override fun checkClientTrusted(chain: Array<out X509Certificate>?, authType: String?) {
                delegate.checkClientTrusted(chain, authType)
            }

            override fun checkServerTrusted(chain: Array<out X509Certificate>?, authType: String?) {
                try {
                    delegate.checkServerTrusted(chain, authType)
                } catch (platformFailure: CertificateException) {
                    // The platform rejected the chain; only a matching pinned
                    // self-signed leaf may still be accepted.
                    // 平台拒绝该链时，只有指纹匹配的自签名叶证书才可接受。
                    acceptSelfSignedLeaf(normalizedHost, pinStore, chain)
                }
            }

            override fun getAcceptedIssuers(): Array<X509Certificate> = delegate.acceptedIssuers
        }
    }

    /**
     * Strict verifier for the configured host: the URL host must be that host and
     * the peer certificate must be valid for it. Delegating the SAN check keeps the
     * platform rules (DNS/IP SAN, no CN fallback) instead of a lax verifier.
     * 面向已配置主机的严格校验：URL 主机必须就是该主机，且对端证书必须对其有效；
     * 把 SAN 校验交给平台规则（DNS/IP SAN，不回退到 CN），而不是放宽校验。
     */
    fun hostnameVerifierFor(expectedHost: String): HostnameVerifier {
        val host = expectedHost.trim()
        return object : HostnameVerifier {
            override fun verify(hostname: String?, session: SSLSession?): Boolean {
                if (hostname == null || session == null) return false
                if (!hostname.equals(host, ignoreCase = true)) return false
                return platformHostnameVerifier.verify(hostname, session)
            }
        }
    }

    /**
     * Accept or reject a fallback self-signed leaf, pinning it on first use.
     * 兜底的自签名叶证书：满足全部条件才接受，并在首次使用时固定其指纹。
     */
    private fun acceptSelfSignedLeaf(
        host: String,
        pinStore: CertPinStore,
        chain: Array<out X509Certificate>?,
    ) {
        val leaf: X509Certificate = chain?.singleOrNull()
            ?: throw CertificateException("$host: chain is not a single self-signed leaf certificate")
        try {
            if (leaf.subjectX500Principal != leaf.issuerX500Principal) {
                throw CertificateException("$host: leaf certificate is not self-signed")
            }
            leaf.verify(leaf.publicKey)
            leaf.checkValidity()
        } catch (ex: CertificateException) {
            throw ex
        } catch (ex: GeneralSecurityException) {
            throw CertificateException("$host: invalid self-signed leaf certificate: ${ex.message}", ex)
        }

        val pin = fingerprint(leaf)
        val pinned = pinStore.getPin(host)
        if (pinned == null) {
            pinStore.savePin(host, pin)
            return
        }
        if (!pin.equals(pinned, ignoreCase = true)) {
            throw CertificateException("$host: TLS certificate pin mismatch")
        }
    }

    /** Lowercase SHA-256 hex of the DER encoding. DER 编码的小写 SHA-256 十六进制指纹。 */
    fun fingerprint(certificate: X509Certificate): String =
        MessageDigest.getInstance("SHA-256")
            .digest(certificate.encoded)
            .joinToString("") { "%02x".format(it.toInt() and 0xff) }

    private fun defaultTrustManager(): X509TrustManager {
        val factory = TrustManagerFactory.getInstance(TrustManagerFactory.getDefaultAlgorithm())
        factory.init(null as KeyStore?)
        return factory.trustManagers.filterIsInstance<X509TrustManager>().firstOrNull()
            ?: throw IllegalStateException("no default X509TrustManager")
    }
}
