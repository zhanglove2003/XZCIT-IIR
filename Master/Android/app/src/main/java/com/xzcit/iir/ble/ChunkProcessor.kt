package com.xzcit.iir.ble

import java.io.ByteArrayOutputStream

/**
 * Application-level chunking for BLE characteristics.
 *
 * Every fragment starts with a one-byte header: [HEADER_MORE] means another
 * fragment follows, [HEADER_LAST] marks the final fragment of the payload.
 * 应用层分片：每个分片首字节为 [HEADER_MORE]（后续还有）或 [HEADER_LAST]（末片）。
 */
class ChunkProcessor(val maxPayload: Int = 2048) {

    private val buffer = ByteArrayOutputStream()

    /**
     * Split [payload] into fragments of at most [mtuPayload] bytes (header included).
     * 将 [payload] 拆分为不超过 [mtuPayload] 字节（含头）的分片列表。
     */
    fun encode(payload: ByteArray, mtuPayload: Int = 20): List<ByteArray> {
        require(mtuPayload >= 2) { "mtuPayload must fit the 1-byte header" }
        if (payload.size > maxPayload) {
            throw PayloadTooLarge("payload ${payload.size}B exceeds limit ${maxPayload}B")
        }
        val dataPerFragment = mtuPayload - 1
        if (payload.isEmpty()) {
            return listOf(byteArrayOf(HEADER_LAST))
        }
        val fragments = ArrayList<ByteArray>((payload.size + dataPerFragment - 1) / dataPerFragment)
        var offset = 0
        while (offset < payload.size) {
            val end = minOf(offset + dataPerFragment, payload.size)
            val isLast = end >= payload.size
            val fragment = ByteArray(1 + (end - offset))
            fragment[0] = if (isLast) HEADER_LAST else HEADER_MORE
            System.arraycopy(payload, offset, fragment, 1, end - offset)
            fragments.add(fragment)
            offset = end
        }
        return fragments
    }

    /**
     * Accumulate one received fragment. Returns the reassembled payload once a
     * [HEADER_LAST] fragment arrives, otherwise null. A malformed fragment clears
     * the buffer and raises [FragmentError].
     * 累积单个接收分片：收到 [HEADER_LAST] 时返回完整载荷，否则返回 null；
     * 坏片会清空缓冲并抛 [FragmentError]。
     */
    fun feed(chunk: ByteArray): ByteArray? {
        if (chunk.isEmpty()) {
            buffer.reset()
            throw FragmentError("empty fragment")
        }
        val header = chunk[0]
        if (header != HEADER_MORE && header != HEADER_LAST) {
            buffer.reset()
            throw FragmentError("bad header 0x%02x".format(header.toInt() and 0xFF))
        }
        val dataLength = chunk.size - 1
        if (buffer.size() + dataLength > maxPayload) {
            buffer.reset()
            throw FragmentError("reassembled payload exceeds ${maxPayload}B")
        }
        buffer.write(chunk, 1, dataLength)
        if (header == HEADER_MORE) {
            return null
        }
        val result = buffer.toByteArray()
        buffer.reset()
        return result
    }

    /** Drop any partially accumulated fragments. 清空未完成的重组缓冲。 */
    fun reset() = buffer.reset()

    class PayloadTooLarge(message: String) : Exception(message)
    class FragmentError(message: String) : Exception(message)

    companion object {
        const val HEADER_MORE: Byte = 0x01
        const val HEADER_LAST: Byte = 0x00
    }
}