package com.xzcit.iir.ble

import com.xzcit.iir.ui.BleDeviceDiscovery
import kotlinx.coroutines.awaitCancellation
import kotlinx.coroutines.flow.flow
import kotlinx.coroutines.runBlocking
import kotlinx.coroutines.yield
import org.junit.Assert.assertEquals
import org.junit.Test

class BleDeviceDiscoveryTest {
    @Test
    fun stopCancelsDiscoveryAndRescanAcceptsTheSameAddress() = runBlocking<Unit> {
        val robot = BleDevice("robot", "same-address")
        var stopped = 0
        val discovery = BleDeviceDiscovery(this) {
            flow {
                try {
                    emit(robot)
                    emit(robot.copy(name = "updated"))
                    awaitCancellation()
                } finally {
                    stopped++
                }
            }
        }
        val devices = mutableListOf<BleDevice>()
        val messages = mutableListOf<String?>()
        var started = 0
        fun toggle() = discovery.toggle({ started++ }, { devices.add(it) }, { messages.add(it) })

        toggle()
        yield()
        assertEquals(listOf(robot), devices)
        toggle()
        toggle()
        yield()
        assertEquals(1, stopped)
        assertEquals(listOf<String?>(null), messages)
        toggle()
        yield()
        assertEquals(2, started)
        assertEquals(2, stopped)
        assertEquals(listOf(robot, robot), devices)
        assertEquals(listOf<String?>(null, null), messages)
    }

    @Test
    fun completionAndFailureBothAllowRestart() = runBlocking<Unit> {
        var calls = 0
        val discovery = BleDeviceDiscovery(this) {
            flow {
                when (++calls) {
                    1 -> throw IllegalStateException("Bluetooth unavailable")
                    2 -> throw IllegalStateException()
                }
            }
        }
        val messages = mutableListOf<String?>()
        repeat(3) {
            discovery.toggle({}, {}, { messages.add(it) })
            yield()
        }
        assertEquals(listOf("Bluetooth unavailable", "BLE 扫描失败", null), messages)
    }
}
