package com.xzcit.iir.ota

import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Pure-JVM tests for the semantic update decision.
 * 语义版本更新判定的纯 JVM 单测。
 */
class VersionCompareTest {

    @Test
    fun unknownLocalVersionUpdatesWhenRemoteIsKnown() {
        assertTrue(VersionCompare.needsUpdate(null, "1.2.3"))
        assertTrue(VersionCompare.needsUpdate("  ", "1.2.3"))
        assertTrue(VersionCompare.needsUpdate("not-a-version", "1.2.3"))
    }

    @Test
    fun unknownRemoteVersionNeverUpdates() {
        assertFalse(VersionCompare.needsUpdate("1.2.3", null))
        assertFalse(VersionCompare.needsUpdate("1.2.3", " "))
        assertFalse(VersionCompare.needsUpdate("1.2.3", "release-1"))
    }

    @Test
    fun comparesNumericComponents() {
        assertTrue(VersionCompare.needsUpdate("1.0.0", "1.0.1"))
        assertFalse(VersionCompare.needsUpdate("1.0.1", "1.0.0"))
        assertTrue(VersionCompare.needsUpdate("1.9.9", "2.0.0"))
        assertFalse(VersionCompare.needsUpdate("2.0.0", "1.99.99"))
        assertFalse(VersionCompare.needsUpdate("1.2.3", "1.2.3"))
    }

    @Test
    fun ignoresLeadingPrefixAndSuffix() {
        assertFalse(VersionCompare.needsUpdate("v1.2.3", "1.2.3"))
        assertFalse(VersionCompare.needsUpdate("V1.2.3", "v1.2.3"))
        assertTrue(VersionCompare.needsUpdate("v1.2.3", "V1.2.4"))
        assertFalse(VersionCompare.needsUpdate("1.2.3-beta.1", "1.2.3+build.7"))
    }

    @Test
    fun padsMissingTrailingComponentsWithZero() {
        assertFalse(VersionCompare.needsUpdate("1.2", "1.2.0"))
        assertFalse(VersionCompare.needsUpdate("1.2.0", "1.2"))
        assertTrue(VersionCompare.needsUpdate("1.2", "1.2.1"))
        assertTrue(VersionCompare.needsUpdate("1", "1.0.1"))
    }
}