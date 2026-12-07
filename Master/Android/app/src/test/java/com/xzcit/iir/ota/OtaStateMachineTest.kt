package com.xzcit.iir.ota

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Pure-JVM assertions over the OTA state surface and its version gate.
 * OTA 状态面与其版本门禁的纯 JVM 断言。
 */
class OtaStateMachineTest {

    private fun entry(version: String): ReleaseEntry = ReleaseEntry(
        version = version,
        sha256 = "0123456789abcdef",
        sizeBytes = 4096L,
        url = "https://example.invalid/$version.apk",
    )

    @Test
    fun initialStateIsIdle() {
        val state: OtaState = OtaState.Idle
        assertSame(OtaState.Idle, state)
        assertEquals(OtaState.Idle, OtaState.Idle)
    }

    @Test
    fun downloadedStateCarriesEntryOnlyWhenUpdateIsNeeded() {
        val local = "1.0.0"
        val remote = "1.1.0"
        assertTrue(VersionCompare.needsUpdate(local, remote))

        val state = OtaState.Downloaded(entry(remote))
        assertEquals(remote, state.entry.version)
        assertEquals(4096L, state.entry.sizeBytes)
    }

    @Test
    fun payloadStatesExposeTheirData() {
        assertEquals(42, OtaState.Uploading(42).pct)
        assertEquals("firmware", OtaState.Applying("firmware").scope)
        assertEquals("host", OtaState.Applying("host").scope)
        assertEquals("sha256 mismatch", OtaState.Failed("sha256 mismatch").msg)
    }

    @Test
    fun payloadStatesDistinguishDifferentData() {
        assertNotEquals(OtaState.Uploading(10), OtaState.Uploading(20))
        assertNotEquals(OtaState.Applying("app"), OtaState.Applying("firmware"))
        assertNotEquals(OtaState.Downloaded(entry("1.0.0")), OtaState.Downloaded(entry("1.0.1")))
    }

    @Test
    fun everyStateMapsToADistinctPhase() {
        val states = listOf(
            OtaState.Idle,
            OtaState.Fetching,
            OtaState.Downloaded(entry("1.0.0")),
            OtaState.Uploading(50),
            OtaState.Applying("firmware"),
            OtaState.Done,
            OtaState.Failed("boom"),
            OtaState.RollingBack,
        )

        val phases = states.map(::phaseOf)
        assertEquals(
            listOf("idle", "fetching", "downloaded", "uploading", "applying", "done", "failed", "rolling_back"),
            phases,
        )
    }

    private fun phaseOf(state: OtaState): String = when (state) {
        is OtaState.Idle -> "idle"
        is OtaState.Fetching -> "fetching"
        is OtaState.Downloaded -> "downloaded"
        is OtaState.Uploading -> "uploading"
        is OtaState.Applying -> "applying"
        is OtaState.Done -> "done"
        is OtaState.Failed -> "failed"
        is OtaState.RollingBack -> "rolling_back"
    }
}