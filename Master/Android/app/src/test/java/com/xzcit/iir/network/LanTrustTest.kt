package com.xzcit.iir.network

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.ByteArrayInputStream
import java.lang.reflect.Proxy
import java.security.cert.Certificate
import java.security.cert.CertificateException
import java.security.cert.CertificateFactory
import java.security.cert.X509Certificate
import java.util.Base64
import javax.net.ssl.SSLSession
import javax.net.ssl.X509TrustManager

/**
 * Behaviour of the LAN trust fallback and the strict hostname verifier.
 *
 * Every case runs on the plain JVM: only `java.security` / `javax.net.ssl` types
 * are touched, so the same rules that the phone applies are pinned by unit tests.
 * 局域网信任兜底与严格主机名校验的行为。所有用例都在纯 JVM 上运行，只触碰
 * `java.security` / `javax.net.ssl` 类型，因此手机端生效的规则由单测固定住。
 */
class LanTrustTest {

    private val host = "192.168.1.10"

    private val valid: X509Certificate = certificate(VALID_PEM)
    private val other: X509Certificate = certificate(OTHER_PEM)
    private val forged: X509Certificate = certificate(FORGED_PEM)
    private val expired: X509Certificate = certificate(EXPIRED_PEM)
    private val foreign: X509Certificate = certificate(FOREIGN_PEM)

    @Test
    fun firstSelfSignedConnectionIsAcceptedAndPinned() {
        val pins = InMemoryCertPinStore()
        assertNull(pins.getPin(host))

        trustManager(pins).checkServerTrusted(arrayOf(valid), "ECDHE_RSA")

        assertEquals(LanTrust.fingerprint(valid), pins.getPin(host))
    }

    @Test
    fun reconnectingWithTheSameCertificateSucceeds() {
        val pins = InMemoryCertPinStore()
        val manager = trustManager(pins)

        manager.checkServerTrusted(arrayOf(valid), "ECDHE_RSA")
        manager.checkServerTrusted(arrayOf(valid), "ECDHE_RSA")

        assertEquals(LanTrust.fingerprint(valid), pins.getPin(host))
    }

    @Test
    fun aReplacedCertificateIsRejectedAndThePinIsKept() {
        val pins = InMemoryCertPinStore()
        val manager = trustManager(pins)
        manager.checkServerTrusted(arrayOf(valid), "ECDHE_RSA")

        val failure = assertThrows(CertificateException::class.java) {
            manager.checkServerTrusted(arrayOf(other), "ECDHE_RSA")
        }

        assertTrue(failure.message.orEmpty().contains("pin mismatch"))
        assertEquals(LanTrust.fingerprint(valid), pins.getPin(host))
    }

    @Test
    fun anExpiredSelfSignedLeafIsRejectedWithoutBeingPinned() {
        val pins = InMemoryCertPinStore()

        assertThrows(CertificateException::class.java) {
            trustManager(pins).checkServerTrusted(arrayOf(expired), "ECDHE_RSA")
        }

        assertNull(pins.getPin(host))
    }

    @Test
    fun aForgedSelfSignedLeafIsRejectedWithoutBeingPinned() {
        val pins = InMemoryCertPinStore()

        assertThrows(CertificateException::class.java) {
            trustManager(pins).checkServerTrusted(arrayOf(forged), "ECDHE_RSA")
        }

        assertNull(pins.getPin(host))
    }

    @Test
    fun aCertificateForAnotherHostIsRejectedBeforeAnythingIsPinned() {
        // 握手先跑 checkServerTrusted 再跑 HostnameVerifier；SAN 不匹配的证书若在
        // 这里就固化了指纹，真机器之后会永远 pin mismatch，等于被伪造证书锁死。
        val pins = InMemoryCertPinStore()
        val manager = trustManager(pins)

        val thrown = assertThrows(CertificateException::class.java) {
            manager.checkServerTrusted(arrayOf(foreign), "ECDHE_RSA")
        }

        assertTrue(thrown.message!!.contains("subjectAltName"))
        assertNull(pins.getPin(host))

        // 随后合法证书仍能正常 TOFU 固化并通过。
        manager.checkServerTrusted(arrayOf(valid), "ECDHE_RSA")
        assertEquals(LanTrust.fingerprint(valid), pins.getPin(host))
    }

    @Test
    fun aChainWithMoreThanTheLeafIsRejected() {
        val pins = InMemoryCertPinStore()

        assertThrows(CertificateException::class.java) {
            trustManager(pins).checkServerTrusted(arrayOf(valid, other), "ECDHE_RSA")
        }

        assertNull(pins.getPin(host))
    }

    @Test
    fun pinsAreScopedPerHost() {
        val pins = InMemoryCertPinStore()

        // 第二台主机用 b 证书实际覆盖的名字（robot.local）：SAN 不覆盖主机名的证书
        // 现在会在固化指纹之前被拒绝，因此不能再拿 192.168.1.11 当第二台主机。
        trustManager(pins).checkServerTrusted(arrayOf(valid), "ECDHE_RSA")
        trustManager(pins, "robot.local").checkServerTrusted(arrayOf(other), "ECDHE_RSA")

        assertEquals(LanTrust.fingerprint(valid), pins.getPin(host))
        assertEquals(LanTrust.fingerprint(other), pins.getPin("robot.local"))
    }

    @Test
    fun hostnameVerifierAcceptsTheConfiguredHostWithAMatchingCertificate() {
        assertTrue(LanTrust.hostnameVerifierFor(host).verify(host, session(valid)))
        assertTrue(LanTrust.hostnameVerifierFor("robot.local").verify("robot.local", session(valid)))
    }

    @Test
    fun hostnameVerifierRejectsAnotherHost() {
        assertFalse(LanTrust.hostnameVerifierFor(host).verify("192.168.1.11", session(valid)))
    }

    @Test
    fun hostnameVerifierRejectsACertificateIssuedForAnotherName() {
        assertFalse(LanTrust.hostnameVerifierFor("robot.local").verify("robot.local", session(foreign)))
    }

    @Test
    fun hostnameVerifierRejectsAMissingSession() {
        assertFalse(LanTrust.hostnameVerifierFor(host).verify(host, null))
    }

    private fun trustManager(pins: CertPinStore, forHost: String = host): X509TrustManager =
        LanTrust.trustManagerFor(forHost, pins)

    private fun certificate(encoded: String): X509Certificate =
        CertificateFactory.getInstance("X.509")
            .generateCertificate(ByteArrayInputStream(Base64.getDecoder().decode(encoded)))
            as X509Certificate

    /** Minimal [SSLSession] exposing only the peer certificate. 只暴露对端证书的最小 [SSLSession]。 */
    private fun session(certificate: X509Certificate): SSLSession {
        val certificates = java.lang.reflect.Array.newInstance(Certificate::class.java, 1)
        java.lang.reflect.Array.set(certificates, 0, certificate)
        return Proxy.newProxyInstance(
            LanTrustTest::class.java.classLoader,
            arrayOf(SSLSession::class.java),
        ) { _, method, _ ->
            when (method.name) {
                "getPeerCertificates" -> certificates
                else -> throw UnsupportedOperationException(method.name)
            }
        } as SSLSession
    }

    private companion object {
        // DER fixtures for the trust cases; public certificates only, no keys.
        // 信任用例的 DER 固定样本：仅公钥证书，不含私钥。
        private const val VALID_PEM =
            "MIIC5zCCAc+gAwIBAgICdYMwDQYJKoZIhvcNAQELBQAwFjEUMBIGA1UEAwwLcm9ib3QubG9jYWwwHhcNMjAw" +
            "MTAxMDAwMDAwWhcNMzYwMTAxMDAwMDAwWjAWMRQwEgYDVQQDDAtyb2JvdC5sb2NhbDCCASIwDQYJKoZIhvcN" +
            "AQEBBQADggEPADCCAQoCggEBAO1B/tXpWzyPquDa/jgldAB91AzChbi953ZIGZl4OD+txjzRQeg7KNt52d/1" +
            "zRh8vx02IZEt5vLwe5EtpXV7KdGXQb40tbpN1kl7+NOLAt1kB81H5+ukIFQZKKX48FVypOyc+G/psJcSUVar" +
            "WKgioflJaShi6yM4FHuIS7/HZhKWFMq+P2BEjmaMJZ78aw30MBKBglZXQgoFsbXqrm5PeU+1s/HtIwD9p9dg" +
            "fvGS1Yk17JAf2EKaKOEKonHcaoZ7DG6iLvACVBiEg5Mx3qekJXUdPhTnp3qidaWKVL35Hoo+5d6a+PnWAOrp" +
            "16RS3ZmTloIOm9hkfnI2Tv26WgCHSd8CAwEAAaM/MD0wHAYDVR0RBBUwE4ILcm9ib3QubG9jYWyHBMCoAQow" +
            "HQYDVR0OBBYEFHQZCJAUSq3uuTvHHoaVUMxaV+wUMA0GCSqGSIb3DQEBCwUAA4IBAQBOSqMaKvDUVfMZAiNs" +
            "gJFNvpuHrGqAmYZAoBUgXbgNTjHTkXstmtr3Veiq/Cu4ACKRaqjtNJ/NzstKpLrtZ8KDYk9zIRXQPceSJIVH" +
            "HntYjptrAozyHk1oE0qqk51hxNqsRYPPvnKlhLdeItZgdOlyzogr11DavQt0kSTMrwXCKlGeziFX7CBV1HnL" +
            "daHBJ5F62nbeogMlnnAxHbPqcHZ004aXyvmx8e+nA5/PRVyIN2manbi884E2fwbZluOQORcwuPqfw50lEtrI" +
            "mM/tPJk+fWqvCGGRs52kMf4P4CVK3zOOz/NtLrUlcyXJtPLHfSIDtB3HwQf9esk9yBrN2Q8O"

        private const val OTHER_PEM =
            "MIIC5zCCAc+gAwIBAgICZGQwDQYJKoZIhvcNAQELBQAwFjEUMBIGA1UEAwwLcm9ib3QubG9jYWwwHhcNMjAw" +
            "MTAxMDAwMDAwWhcNMzYwMTAxMDAwMDAwWjAWMRQwEgYDVQQDDAtyb2JvdC5sb2NhbDCCASIwDQYJKoZIhvcN" +
            "AQEBBQADggEPADCCAQoCggEBALnatvBSb0BP8hP/1gI8DCo77RV+9o9FYcD2Slhfnjt9nPaSJmG3fwQ+BU3n" +
            "7KEcmHzvpJ7YXqgl5BguIwFnaclNyZfULcPtWT6MFRSw1EA+nuwo9Fd//9nKORpcbKqLNE7ajvxdpJKQmHL9" +
            "D3DkzpGkNRJJpivcfMJlOE5chok1eU0KJg4spiiywLQlnj9pnt9iES4n3Fj83UzVA5BK19cxVoB6MXuEh77y" +
            "S6umKHjmESz8KhGuyJrigOCb31ZW0CswpHH8N1AMS0MHTvbdNUJFKgHl22Xqo9xeJXmdUX+GbqnoGVbyPp/O" +
            "vYrxJ3P6IWDoKSm3rPz8qiyjkcMEtl8CAwEAAaM/MD0wHAYDVR0RBBUwE4ILcm9ib3QubG9jYWyHBMCoAQow" +
            "HQYDVR0OBBYEFK0fn4W5TUHcQ8KcSY9/6YLmdeqUMA0GCSqGSIb3DQEBCwUAA4IBAQAW2jGnaat3oDMNvWh1" +
            "MtrwBrNzmJDIKrJOXADYWJNHDXajovRk0pCiRS9Cc1S4Tgw8xVgQQNLSlnxAmuECVa5OUeblPsF667H+LTs/" +
            "Q9ufLtvxKLuBoIrndA5Be0e1nNLRILdKHeZ72Vq+E0CQ76PuJ3nhRTYg8CSPSx5gybe2x2JXFRC/VhhdYmVo" +
            "HoSePihkSXGO6XRXSNdMkbglQbnmEB7iflfCnbfMnm0B413+j2V4yOVfVSOvMzwWQEmTEDHMRuZ03ixVYR7v" +
            "Nt3VGbzeF7lHa9pxAvMXGcBWMA6XRUtPxJltEZwMGhHHknjn8s0Nx6vMvi7vw2dS23kkCfQO"

        private const val FORGED_PEM =
            "MIIDCDCCAfCgAwIBAgICJpkwDQYJKoZIhvcNAQELBQAwFjEUMBIGA1UEAwwLcm9ib3QubG9jYWwwHhcNMjAw" +
            "MTAxMDAwMDAwWhcNMzYwMTAxMDAwMDAwWjAWMRQwEgYDVQQDDAtyb2JvdC5sb2NhbDCCASIwDQYJKoZIhvcN" +
            "AQEBBQADggEPADCCAQoCggEBALnatvBSb0BP8hP/1gI8DCo77RV+9o9FYcD2Slhfnjt9nPaSJmG3fwQ+BU3n" +
            "7KEcmHzvpJ7YXqgl5BguIwFnaclNyZfULcPtWT6MFRSw1EA+nuwo9Fd//9nKORpcbKqLNE7ajvxdpJKQmHL9" +
            "D3DkzpGkNRJJpivcfMJlOE5chok1eU0KJg4spiiywLQlnj9pnt9iES4n3Fj83UzVA5BK19cxVoB6MXuEh77y" +
            "S6umKHjmESz8KhGuyJrigOCb31ZW0CswpHH8N1AMS0MHTvbdNUJFKgHl22Xqo9xeJXmdUX+GbqnoGVbyPp/O" +
            "vYrxJ3P6IWDoKSm3rPz8qiyjkcMEtl8CAwEAAaNgMF4wHAYDVR0RBBUwE4ILcm9ib3QubG9jYWyHBMCoAQow" +
            "HQYDVR0OBBYEFK0fn4W5TUHcQ8KcSY9/6YLmdeqUMB8GA1UdIwQYMBaAFHQZCJAUSq3uuTvHHoaVUMxaV+wU" +
            "MA0GCSqGSIb3DQEBCwUAA4IBAQAnYOnbZz8OIe2G+R7fEySwSm8y8hOZMsYWd2Hjh2uwsCcg2TZbSVilAAGi" +
            "ua0a3fW5vSLGMp1KZ80traspZ8qOTB1Uio8HVGOf8n5fL6519t68azyLyeJsoszgGcVdWO70osqtbE+bswpX" +
            "CO+d1xr9mlnwZBXLanOHJUlHwKrwHM8g00uF4aX0SgF2NbCuns+b25U/mIvsknwBs4EDBGDEVA1uZjb7Q75s" +
            "s8GbwRKjGoS5JfzIc92dZHCpZo5mB1rgqcGmmZpXe3TH6QAnfWxASH84pUkoo+eKJMV1POJtjZDPfQ7RaBov" +
            "oEoXZOv8m+Q9mkkzg3uYgpUi0npxxUtF"

        private const val EXPIRED_PEM =
            "MIIC5zCCAc+gAwIBAgICEAAwDQYJKoZIhvcNAQELBQAwFjEUMBIGA1UEAwwLcm9ib3QubG9jYWwwHhcNMjAw" +
            "MTAxMDAwMDAwWhcNMjAwMTAyMDAwMDAwWjAWMRQwEgYDVQQDDAtyb2JvdC5sb2NhbDCCASIwDQYJKoZIhvcN" +
            "AQEBBQADggEPADCCAQoCggEBALHQKJ3mO46QTd2PW1rsc7/EdBiAEckq42hL4lHS6hX9+2+TGk83C8R8JLKR" +
            "el7+WaCatJAl6PBbitGJOgwRTioq1dBZfF9p5eMiv73gGxIzSYAAIFba8C+vtoBQT5V57+rz4eLZlu3jPaPN" +
            "zi55s7mlnRodH/r6E+qBA5eU7XuxqS5uKKwBDji1gwKfv0hE8xnaXLbKJR9pPLkGcfyq7So+jcyPr8GV3mZs" +
            "1vN2JljVq8rN10uUdqnBGR1l+/PtEbFc/C5khB44ApLNq3aJVxTY42KzYyGpPP5HatRdjADjdbjNVyYyjXf/" +
            "mGi/xAR0KtHvlXleJSBg7N2r2nQUVi8CAwEAAaM/MD0wHAYDVR0RBBUwE4ILcm9ib3QubG9jYWyHBMCoAQow" +
            "HQYDVR0OBBYEFPFFWKtBM+lr0E9NNClEC7G7saBhMA0GCSqGSIb3DQEBCwUAA4IBAQCYqD9Kt7BO0zNHuioe" +
            "8fSSj0hi+LlDd0WxHpKOZH257uIPew1P9aqvXklnUwmI5ZlupSCLSokArFKlN9KlVOVdztV5U/MuJTGyyT5T" +
            "wuv2Hl/Vym8tcT/Wu344Y5mseHitAMn/WFMHTkO+M6cBNPQKrKfO5JRn2NdP2/5Nky96vrgDE6gZN4iv0fSI" +
            "kFxbaAqp1dn+Ga+5avWPyU4wxbrbRMvxs46acsDUN8VPnG/kgPrJfeI5qa7PlFSoFwvsihjgZ3wuRy8mB+gC" +
            "BCn+uMsK9Sl2uRE8tZNvuqiO1/K8yqNd4nRgmq8Zx9rSPyDZI3lebR45YQSlyN6Ke5kqSixF"

        private const val FOREIGN_PEM =
            "MIIDKzCCAhOgAwIBAgIUYpPh7l2xYCGIEEb5KWng+mKexEMwDQYJKoZIhvcNAQELBQAwFjEUMBIGA1UEAwwL" +
            "b3RoZXIubG9jYWwwHhcNMjYxMjA4MDMyMjQ3WhcNMzYxMjA1MDMyMjQ3WjAWMRQwEgYDVQQDDAtvdGhlci5s" +
            "b2NhbDCCASIwDQYJKoZIhvcNAQEBBQADggEPADCCAQoCggEBAMPvVJ4SB1UzAdGEohiEn7x33FGgem0Qn055" +
            "nS6xt2jy02c8Ss9QdmJkZMHb1Y+3AKXrgxbbk5geDzayoYc2WiLafVt9uabGvTvGyMvfldaseuMekdGajRT8" +
            "SYlyPulTNK3X5o/wEKH3fyKANq3i6gyXE2IZWCGA9ameMis0PN9EXIPPVE3gW6k1Gu5fPkc8Mo3fu20+rcjr" +
            "HOvnG2hNAOWNfS3KHXSIBHQAOBnVhPorocvsns7sSWIGDAWWoC7X46B0E8t9YLJmVN/B2KLcgtKb46J1Z1AJ" +
            "G8LDRoUun/AD5BqcQGpHG1bJ4DGXyvLKVwpzML18c+UYmuqgy8KGpAMCAwEAAaNxMG8wHQYDVR0OBBYEFGz7" +
            "0r4FHwflX68ZQqSILQrGx6gNMB8GA1UdIwQYMBaAFGz70r4FHwflX68ZQqSILQrGx6gNMA8GA1UdEwEB/wQF" +
            "MAMBAf8wHAYDVR0RBBUwE4ILb3RoZXIubG9jYWyHBAoAAAUwDQYJKoZIhvcNAQELBQADggEBABuntDuqu2yT" +
            "sH0WKDGO3eoZPcBPKCEDG/lXbthdF2+ArJpd7kHfmepRmBj2R1tPMNter8yw/YSAEaVfZyzoKkG3fPvfIHg7" +
            "HGxY0HgJa/P1oM0W8Tf6iOApmnJXgxNneIY/gQrTdCutOtaZ3PglRDzixqgVL+VZi4LHNBZKqW+45TLhZa4v" +
            "JQlY7DZFtb58SQ9VCQwlv+r2cVw2Y9OCpUB2AIXFyCt3HcLs0ACqcHBsEuSuPptD6o/LLhKsAYmwl/i8aI4I" +
            "HMzcTojFvdUuz2Fe+/dxYbl7DKkQonBP8Tvs30hHloakccAEOvGc0DBkv4fE6j1Sx5dMLNBwCAtxEHI="
    }
}