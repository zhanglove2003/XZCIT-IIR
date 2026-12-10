package com.xzcit.iir.network

import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.double
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Pure-JVM round-trip and decode tests for the wire models.
 * 线上模型的纯 JVM 编解码往返与解析测试。
 */
class ApiModelsTest {

    @Test
    fun controlCommandsUseTeleopWireSchema() {
        val start = ControlCommands.manualStart(speed = 0.35, direction = "forward", id = 7)
        assertEquals("manual_start", start["t"]!!.jsonPrimitive.content)
        assertEquals(7, start["id"]!!.jsonPrimitive.int)
        assertEquals(0.35, start["speed"]!!.jsonPrimitive.double, 1e-9)
        assertEquals("hold", start["mode"]!!.jsonPrimitive.content)
        assertEquals("forward", start["direction"]!!.jsonPrimitive.content)

        assertEquals("manual_heartbeat", ControlCommands.manualHeartbeat()["t"]!!.jsonPrimitive.content)
        assertEquals("manual_stop", ControlCommands.manualStop()["t"]!!.jsonPrimitive.content)
        assertEquals("motion_stop", ControlCommands.motionStop()["t"]!!.jsonPrimitive.content)
    }

    @Test
    fun prefsDecodeDefaultsWhenEmptyAndIgnoreUnknownKeys() {
        val defaults = ApiJson.json.decodeFromString(Prefs.serializer(), "{}")
        assertFalse(defaults.manualSteerInvert)
        assertEquals(180, defaults.cameraRotationDeg)
        assertEquals(8443, defaults.webPort)
        assertTrue(defaults.forceHttps)
        assertEquals("", defaults.rtspPublishUrl)

        val withUnknown = ApiJson.json.decodeFromString(
            Prefs.serializer(),
            """{"manual_steer_invert":true,"camera_rotation_deg":90,"future_field":"x"}""",
        )
        assertTrue(withUnknown.manualSteerInvert)
        assertEquals(90, withUnknown.cameraRotationDeg)
    }

    @Test
    fun prefsEnvelopeDecodesPersistedPreferences() {
        for (name in listOf("default", "updated")) {
            val record = requireNotNull(javaClass.getResourceAsStream("/$name.json"))
                .bufferedReader().use { it.readText() }
            val expected = ApiJson.json.parseToJsonElement(record).jsonObject
            val envelope = ApiJson.json.decodeFromString(
                PrefsEnvelope.serializer(),
                """{"ok":true,"prefs":$record}""",
            )
            assertTrue(envelope.ok)
            val prefs = requireNotNull(envelope.prefs)
            assertEquals(expected.getValue("manual_steer_invert").jsonPrimitive.boolean, prefs.manualSteerInvert)
            assertEquals(expected.getValue("camera_rotation_deg").jsonPrimitive.int, prefs.cameraRotationDeg)
            assertEquals(expected.getValue("rtsp_publish_url").jsonPrimitive.content, prefs.rtspPublishUrl)
            assertEquals(expected.getValue("web_port").jsonPrimitive.int, prefs.webPort)
            assertEquals(expected.getValue("force_https").jsonPrimitive.boolean, prefs.forceHttps)

            val encoded = ApiJson.json.encodeToString(Prefs.serializer(), prefs)
            assertEquals(prefs, ApiJson.json.decodeFromString(Prefs.serializer(), encoded))
        }
    }

    @Test
    fun prefsPatchOmitsNullFields() {
        val encoded = ApiJson.json.encodeToString(
            PrefsPatch.serializer(),
            PrefsPatch(webPort = 9000),
        )
        assertTrue(encoded.contains("\"web_port\":9000"))
        assertFalse(encoded.contains("force_https"))
        assertFalse(encoded.contains("manual_steer_invert"))
    }

    @Test
    fun statusFrameDecodesNestedPartialPayload() {
        val message = ApiJson.json.parseToJsonElement(
            """{
              "t":"status",
              "mode":"manual",
              "battery":{"percent":87,"charging":true,"state":"ok"},
              "nodes":{"camera_node":"ok"},
              "drive_safety":{"state":"ok","allowed":true},
              "future_field":"ignored"
            }""",
        ).jsonObject
        val frame = requireNotNull(StatusFrame.fromMessage(message))

        assertEquals("status", frame.t)
        assertEquals("manual", frame.mode)
        assertEquals(87, frame.battery?.percent)
        assertTrue(frame.battery?.charging == true)
        assertEquals("ok", frame.nodes?.cameraNode)
        assertEquals("unknown", frame.nodes?.lidarNode)
        assertTrue(frame.driveSafety?.allowed == true)
        assertNull(frame.chassis)
    }

    @Test
    fun statusFrameIgnoresUnrelatedAndMalformedMessages() {
        for (message in listOf(
            """{"t":"pong"}""",
            """{}""",
            """{"t":["status"]}""",
            """{"t":"status","battery":{"percent":"unknown"}}""",
        )) {
            assertNull(message, StatusFrame.fromMessage(ApiJson.json.parseToJsonElement(message).jsonObject))
        }
    }

    @Test
    fun otaStatusDecodesVersionsAndInterlocks() {
        val status = ApiJson.json.decodeFromString(
            OtaStatusResponse.serializer(),
            """{
              "versions":{"host":"1.2.3","firmware":"0.4.1"},
              "interlocks":[{"lock_id":"wifi","name":"Wi-Fi","passed":true,"detail":"ok"}],
              "busy":false,
              "stage":"IDLE",
              "percent":0
            }""",
        )

        assertEquals("1.2.3", status.versions["host"])
        assertEquals("0.4.1", status.versions["firmware"])
        assertEquals(1, status.interlocks.size)
        assertTrue(status.interlocks[0].passed)
        assertFalse(status.busy)
    }

    @Test
    fun videoFrameUsesDefaultsForOptionalFields() {
        val frame = ApiJson.json.decodeFromString(
            VideoFrame.serializer(),
            """{"t":"img","d":"AAAA","w":800,"h":600}""",
        )

        assertEquals("img", frame.t)
        assertEquals(800, frame.w)
        assertEquals(600, frame.h)
        assertNull(frame.fps)
        assertEquals("image/png", frame.mime)
    }

    @Test
    fun selfTestReportDecodesItemsAndLatency() {
        val report = ApiJson.json.decodeFromString(
            SelfTestReport.serializer(),
            """{
              "ok":true,
              "items":[{"id":"camera","name":"Camera","status":"pass","detail":{"fps":25},"latency_ms":12}],
              "total_ms":30
            }""",
        )

        assertTrue(report.ok)
        assertEquals(30L, report.totalMs)
        assertEquals(1, report.items.size)
        assertEquals("camera", report.items[0].id)
        assertEquals("pass", report.items[0].status)
        assertEquals(12L, report.items[0].latencyMs)
        assertEquals(25, report.items[0].detail?.get("fps")?.jsonPrimitive?.int)
    }

    @Test
    fun wifiScanResponseDecodesNetworks() {
        val response = ApiJson.json.decodeFromString(
            WifiScanResponse.serializer(),
            """{"ok":true,"networks":[{"ssid":"iir-lab","signal":-42,"security":"wpa2","in_use":true}]}""",
        )

        assertTrue(response.ok)
        assertEquals(1, response.networks.size)
        assertEquals("iir-lab", response.networks[0].ssid)
        assertEquals(-42, response.networks[0].signal)
        assertTrue(response.networks[0].inUse)
    }
}
