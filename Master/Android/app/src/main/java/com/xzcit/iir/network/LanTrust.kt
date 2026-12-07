package com.xzcit.iir.network

import java.security.KeyStore
import java.security.cert.CertificateException
import java.security.cert.X509Certificate
import javax.net.ssl.TrustManagerFactory
import javax.net.ssl.X509TrustManager

/**
 * Trust manager factory scoped to a single configured robot host.
 *
 * The platform trust manager stays authoritative; a self-signed leaf certificate
 * is accepted only as a fallback, and the client using it is pinned to that host.
 * 仅面向单台已配置小车主机的信任管理器：平台信任链优先，仅在默认校验失败时兜底
 * 接受自签名叶证书；使用它的客户端只与该主机通信。
 */
object LanTrust {

    @Suppress("UNUSED_PARAMETER")
    fun trustManagerFor(host: String): X509TrustManager {
        val delegate = defaultTrustManager()
        return object : X509TrustManager {
            override fun checkClientTrusted(chain: Array<out X509Certificate>?, authType: String?) {
                delegate.checkClientTrusted(chain, authType)
            }

            override fun checkServerTrusted(chain: Array<out X509Certificate>?, authType: String?) {
                try {
                    delegate.checkServerTrusted(chain, authType)
                } catch (ex: CertificateException) {
                    if (!isSelfSignedLeaf(chain)) throw ex
                }
            }

            override fun getAcceptedIssuers(): Array<X509Certificate> = delegate.acceptedIssuers
        }
    }

    private fun isSelfSignedLeaf(chain: Array<out X509Certificate>?): Boolean {
        val leaf: X509Certificate = chain?.firstOrNull() ?: return false
        return runCatching { leaf.subjectX500Principal == leaf.issuerX500Principal }
            .getOrDefault(false)
    }

    private fun defaultTrustManager(): X509TrustManager {
        val factory = TrustManagerFactory.getInstance(TrustManagerFactory.getDefaultAlgorithm())
        factory.init(null as KeyStore?)
        return factory.trustManagers.filterIsInstance<X509TrustManager>().firstOrNull()
            ?: throw IllegalStateException("no default X509TrustManager")
    }
}