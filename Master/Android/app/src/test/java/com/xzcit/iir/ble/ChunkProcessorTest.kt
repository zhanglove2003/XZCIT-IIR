package com.xzcit.iir.ble

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertThrows
import org.junit.Test

/**
 * Pure-JVM tests for the BLE fragment encoder and reassembler.
 * BLE 分片编码器与重组器的纯 JVM 单测。
 */
class ChunkProcessorTest {

    @Test
    fun encodeEmptyPayloadProducesSingleLastFragment() {
        val chunks = ChunkProcessor().encode(ByteArray(0))

        assertEquals(1, chunks.size)
        assertEquals(1, chunks[0].size)
        assertEquals(ChunkProcessor.HEADER_LAST, chunks[0][0])
    }

    @Test
    fun fragmentsMatchProvisioningService() {
        // Shared with the Python receiver: name, MTU, payload hex, fragment hex.
        val fixture = requireNotNull(javaClass.getResourceAsStream("/ble-fragments.tsv"))
        val cases = fixture.bufferedReader().use { it.readLines() }
        assertFalse("BLE fragment fixture is empty", cases.isEmpty())
        for (line in cases) {
            val (name, mtu, payloadHex, fragmentsHex) = line.split('\t')
            val payload = decodeHex(payloadHex)
            val expected = fragmentsHex.split(' ').map(::decodeHex)
            val processor = ChunkProcessor()
            val actual = processor.encode(payload, mtuPayload = mtu.toInt())

            assertEquals(name, expected.size, actual.size)
            for ((index, fragment) in expected.withIndex()) {
                assertArrayEquals("$name fragment $index", fragment, actual[index])
                val result = processor.feed(fragment)
                if (index < expected.lastIndex) {
                    assertNull(name, result)
                } else {
                    assertArrayEquals(name, payload, result)
                }
            }
        }
    }

    private fun decodeHex(hex: String): ByteArray =
        hex.chunked(2).map { it.toInt(16).toByte() }.toByteArray()

    @Test
    fun encodeRejectsPayloadOverMaxPayload() {
        assertThrows(ChunkProcessor.PayloadTooLarge::class.java) {
            ChunkProcessor(maxPayload = 8).encode(ByteArray(9), mtuPayload = 20)
        }
    }

    @Test
    fun encodeRejectsMtuTooSmallForHeader() {
        assertThrows(IllegalArgumentException::class.java) {
            ChunkProcessor().encode(byteArrayOf(1), mtuPayload = 1)
        }
    }

    @Test
    fun feedReassemblesEncodedFragments() {
        val processor = ChunkProcessor()
        val payload = ByteArray(45) { (it * 7).toByte() }
        val chunks = processor.encode(payload, mtuPayload = 11)

        var result: ByteArray? = null
        for (index in chunks.indices) {
            val fed = processor.feed(chunks[index])
            if (index < chunks.lastIndex) {
                assertNull(fed)
            } else {
                result = fed
            }
        }

        assertArrayEquals(payload, result)
    }

    @Test
    fun feedEmptyFragmentFailsAndClearsBuffer() {
        val processor = ChunkProcessor()
        assertNull(processor.feed(byteArrayOf(ChunkProcessor.HEADER_MORE, 1)))

        assertThrows(ChunkProcessor.FragmentError::class.java) {
            processor.feed(ByteArray(0))
        }

        assertArrayEquals(byteArrayOf(2), processor.feed(byteArrayOf(ChunkProcessor.HEADER_LAST, 2)))
    }

    @Test
    fun feedRejectsUnknownHeaderAndClearsBuffer() {
        val processor = ChunkProcessor()
        assertNull(processor.feed(byteArrayOf(ChunkProcessor.HEADER_MORE, 1)))

        assertThrows(ChunkProcessor.FragmentError::class.java) {
            processor.feed(byteArrayOf(0x02, 9))
        }

        assertArrayEquals(byteArrayOf(3), processor.feed(byteArrayOf(ChunkProcessor.HEADER_LAST, 3)))
    }

    @Test
    fun feedRejectsReassembledPayloadOverLimit() {
        val processor = ChunkProcessor(maxPayload = 4)
        assertNull(processor.feed(byteArrayOf(ChunkProcessor.HEADER_MORE, 1, 2, 3)))

        assertThrows(ChunkProcessor.FragmentError::class.java) {
            processor.feed(byteArrayOf(ChunkProcessor.HEADER_MORE, 4, 5))
        }
    }

    @Test
    fun resetDropsPartialMessage() {
        val processor = ChunkProcessor()
        assertNull(processor.feed(byteArrayOf(ChunkProcessor.HEADER_MORE, 1, 2)))
        processor.reset()

        assertArrayEquals(byteArrayOf(9), processor.feed(byteArrayOf(ChunkProcessor.HEADER_LAST, 9)))
    }
}
