package com.xzcit.iir.ble

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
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
    fun encodeSplitsOnMtuBoundary() {
        val processor = ChunkProcessor()
        val fitsExactly = processor.encode(ByteArray(19) { it.toByte() }, mtuPayload = 20)
        assertEquals(1, fitsExactly.size)
        assertEquals(20, fitsExactly[0].size)
        assertEquals(ChunkProcessor.HEADER_LAST, fitsExactly[0][0])

        val overBoundary = processor.encode(ByteArray(20) { it.toByte() }, mtuPayload = 20)
        assertEquals(2, overBoundary.size)
        assertEquals(ChunkProcessor.HEADER_MORE, overBoundary[0][0])
        assertEquals(20, overBoundary[0].size)
        assertEquals(ChunkProcessor.HEADER_LAST, overBoundary[1][0])
        assertEquals(2, overBoundary[1].size)
    }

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