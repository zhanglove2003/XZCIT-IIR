package com.xzcit.iir

import com.xzcit.iir.ui.settings.SettingsValidation
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Pure-JVM tests for the settings form validation helpers.
 * 设置表单校验工具的纯 JVM 单测。
 */
class SettingsValidationTest {

    @Test
    fun acceptsPortsInsideRange() {
        assertEquals(1, SettingsValidation.parseWebPort("1"))
        assertEquals(8443, SettingsValidation.parseWebPort(" 8443 "))
        assertEquals(65535, SettingsValidation.parseWebPort("65535"))
    }

    @Test
    fun rejectsPortsOutsideRangeOrNonNumeric() {
        assertNull(SettingsValidation.parseWebPort("0"))
        assertNull(SettingsValidation.parseWebPort("-1"))
        assertNull(SettingsValidation.parseWebPort("65536"))
        assertNull(SettingsValidation.parseWebPort("https"))
        assertNull(SettingsValidation.parseWebPort(""))
        assertNull(SettingsValidation.parseWebPort(null))
    }

    @Test
    fun staticIpRequiresNonBlankCidr() {
        assertTrue(SettingsValidation.isStaticIpUsable(staticIp = false, ipCidr = null))
        assertTrue(SettingsValidation.isStaticIpUsable(staticIp = false, ipCidr = ""))
        assertFalse(SettingsValidation.isStaticIpUsable(staticIp = true, ipCidr = null))
        assertFalse(SettingsValidation.isStaticIpUsable(staticIp = true, ipCidr = "   "))
        assertTrue(SettingsValidation.isStaticIpUsable(staticIp = true, ipCidr = "192.168.1.50/24"))
    }

    @Test
    fun rotationIsNormalizedToQuarters() {
        assertEquals(0, SettingsValidation.normalizeRotation(360))
        assertEquals(270, SettingsValidation.normalizeRotation(-90))
        assertEquals(90, SettingsValidation.normalizeRotation(450))
        assertTrue(SettingsValidation.isValidRotation(0))
        assertTrue(SettingsValidation.isValidRotation(270))
        assertFalse(SettingsValidation.isValidRotation(45))
    }
}