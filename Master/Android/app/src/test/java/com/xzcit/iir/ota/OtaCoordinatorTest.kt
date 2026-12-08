package com.xzcit.iir.ota

import com.xzcit.iir.network.IirHttpClient
import com.xzcit.iir.network.InMemoryCertPinStore
import kotlinx.coroutines.runBlocking
import org.junit.After
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import java.io.File
import java.net.InetAddress
import java.net.ServerSocket
import java.net.Socket
import java.nio.file.Files
import java.security.MessageDigest
import kotlin.concurrent.thread

/**
 * SHA-256 gate of the Phone-Relay OTA download.
 *
 * A manifest entry without a well-formed SHA-256 must fail before any network
 * access, and an artifact whose digest does not match must never stay on disk.
 * Phone-Relay OTA 下载的 SHA-256 门禁：清单条目的 SHA-256 缺失或格式错误时必须在
 * 联网前失败；产物摘要不匹配时不得留在磁盘上。
 */
class OtaCoordinatorTest {

    private lateinit var downloadDir: File

    @Before
    fun setUp() {
        downloadDir = Files.createTempDirectory("iir-ota-test").toFile()
    }

    @After
    fun tearDown() {
        downloadDir.deleteRecursively()
    }

    @Test
    fun downloadRejectsAnInvalidSHA256WithoutTouchingTheNetwork() {
        val invalid = listOf("", "   ", "abc", "0".repeat(63), "0".repeat(65), "z".repeat(64))
        for (sha in invalid) {
            val coordinator = coordinator()
            val failure = runBlocking {
                runCatching { coordinator.download(entry(UNREACHABLE_URL, sha)) }.exceptionOrNull()
            }

            assertEquals(sha, "missing or invalid SHA-256 in release manifest", failure?.message)
            assertTrue(coordinator.state.value is OtaState.Failed)
            assertTrue(downloadDir.listFiles().orEmpty().isEmpty())
        }
    }

    @Test
    fun downloadRejectsAnArtifactThatDoesNotMatchTheManifest() = runBlocking {
        val payload = "iir-ota-payload".toByteArray()
        val coordinator = coordinator()

        val failure = runCatching {
            coordinator.download(entry(serve(payload), "0".repeat(64)))
        }.exceptionOrNull()

        assertTrue(failure is IllegalStateException)
        assertTrue(failure?.message.orEmpty().contains("SHA-256 mismatch"))
        assertFalse(File(downloadDir, CACHED_NAME).exists())
        assertTrue(coordinator.state.value is OtaState.Failed)
    }

    @Test
    fun downloadKeepsAnArtifactThatMatchesTheManifest() = runBlocking {
        val payload = "iir-ota-payload".toByteArray()
        val coordinator = coordinator()

        val file = coordinator.download(entry(serve(payload), sha256(payload)))

        assertTrue(file.exists())
        assertArrayEquals(payload, file.readBytes())
        assertTrue(coordinator.state.value is OtaState.Downloaded)
    }

    private fun coordinator(): OtaCoordinator =
        OtaCoordinator(
            IirHttpClient(
                baseUrl = "https://192.0.2.1:8443",
                token = "unit-test-token",
                pinStore = InMemoryCertPinStore(),
            ),
            downloadDir,
        )

    private fun entry(url: String, sha256: String): ReleaseEntry =
        ReleaseEntry(version = VERSION, sha256 = sha256, sizeBytes = 0, url = url)

    /** Single-shot HTTP server on loopback; returns the artifact URL. 回环地址上的一次性 HTTP 服务，返回产物地址。 */
    private fun serve(body: ByteArray): String {
        val server = ServerSocket(0, 1, InetAddress.getByName("127.0.0.1"))
        thread(isDaemon = true, name = "ota-test-server") {
            runCatching {
                server.accept().use { socket -> respond(socket, body) }
            }
            server.close()
        }
        return "http://127.0.0.1:${server.localPort}/asset.tar.gz"
    }

    private fun respond(socket: Socket, body: ByteArray) {
        val reader = socket.getInputStream().bufferedReader(Charsets.ISO_8859_1)
        while (true) {
            val line = reader.readLine() ?: break
            if (line.isEmpty()) break
        }
        val head = "HTTP/1.1 200 OK\r\n" +
            "Content-Type: application/octet-stream\r\n" +
            "Content-Length: ${body.size}\r\n" +
            "Connection: close\r\n\r\n"
        val output = socket.getOutputStream()
        output.write(head.toByteArray(Charsets.ISO_8859_1))
        output.write(body)
        output.flush()
    }

    private fun sha256(bytes: ByteArray): String =
        MessageDigest.getInstance("SHA-256")
            .digest(bytes)
            .joinToString("") { "%02x".format(it.toInt() and 0xff) }

    private companion object {
        const val VERSION = "1.2.3"
        const val CACHED_NAME = "xzcit-iir-ota-$VERSION.tar.gz"
        const val UNREACHABLE_URL = "http://127.0.0.1:1/asset.tar.gz"
    }
}