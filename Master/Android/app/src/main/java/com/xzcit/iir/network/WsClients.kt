package com.xzcit.iir.network

import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.channels.BufferOverflow
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.SharedFlow
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.launch
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.jsonObject
import okhttp3.OkHttpClient
import okhttp3.Request
import okhttp3.Response
import okhttp3.WebSocket
import okhttp3.WebSocketListener
import okio.ByteString

/**
 * Reconnecting WebSocket channel that fans JSON frames into a hot [SharedFlow].
 *
 * Frames that are not JSON objects are dropped. On failure it reconnects with a
 * capped exponential backoff until [close] is called.
 * 可重连的 WebSocket 通道，将 JSON 帧汇入热 [SharedFlow]；非 JSON 对象帧丢弃。
 * 失败时按有上限的指数退避重连，直到调用 [close]。
 */
internal class WsChannel(
    private val client: OkHttpClient,
    private val url: String,
    private val token: String,
    private val scope: CoroutineScope,
) {
    private val json = ApiJson.json

    private val _messages = MutableSharedFlow<JsonObject>(
        extraBufferCapacity = 128,
        onBufferOverflow = BufferOverflow.DROP_OLDEST,
    )
    val messages: SharedFlow<JsonObject> = _messages.asSharedFlow()

    private val lock = Any()
    private var socket: WebSocket? = null
    private var closed = false
    private var attempts = 0

    private val listener = object : WebSocketListener() {
        override fun onOpen(webSocket: WebSocket, response: Response) {
            attempts = 0
        }

        override fun onMessage(webSocket: WebSocket, text: String) {
            runCatching { json.parseToJsonElement(text).jsonObject }
                .onSuccess { _messages.tryEmit(it) }
        }

        override fun onMessage(webSocket: WebSocket, bytes: ByteString) {
            onMessage(webSocket, bytes.utf8())
        }

        override fun onFailure(webSocket: WebSocket, t: Throwable, response: Response?) {
            scheduleReconnect()
        }

        override fun onClosed(webSocket: WebSocket, code: Int, reason: String) {
            scheduleReconnect()
        }
    }

    fun ensureConnected() {
        synchronized(lock) {
            if (closed || socket != null) return
            socket = client.newWebSocket(buildRequest(), listener)
        }
    }

    fun send(text: String): Boolean {
        ensureConnected()
        return synchronized(lock) { socket?.send(text) } ?: false
    }

    fun close() {
        closed = true
        synchronized(lock) {
            socket?.close(NORMAL_CLOSURE, null)
            socket = null
        }
    }

    private fun scheduleReconnect() {
        synchronized(lock) { socket = null }
        if (closed) return
        val backoff = minOf(MAX_BACKOFF_MS, BASE_BACKOFF_MS shl minOf(attempts++, MAX_BACKOFF_SHIFT))
        scope.launch {
            delay(backoff)
            ensureConnected()
        }
    }

    private fun buildRequest(): Request = Request.Builder()
        .url(url)
        .apply { if (token.isNotBlank()) header("Authorization", "Bearer $token") }
        .build()

    private companion object {
        const val NORMAL_CLOSURE = 1000
        const val BASE_BACKOFF_MS = 1_000L
        const val MAX_BACKOFF_MS = 30_000L
        const val MAX_BACKOFF_SHIFT = 5
    }
}