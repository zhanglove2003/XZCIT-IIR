package com.xzcit.iir.ota

/**
 * Semantic version comparison for the update prompt.
 *
 * A leading `v`/`V` and any pre-release/build suffix are ignored; missing
 * trailing components are treated as `0`. When the local version is unknown a
 * known remote version is considered an update; an unknown remote is never an
 * update (so a missing/broken manifest cannot trigger a spurious install).
 * 用于更新提示的语义版本比较：忽略前导 `v`/`V` 及预发布/构建后缀，缺失的尾段按
 * `0` 处理；本地版本未知而远端已知时视为需更新；远端未知则永不提示更新（避免
 * 损坏的清单触发误装）。
 */
object VersionCompare {

    fun needsUpdate(local: String?, remote: String?): Boolean {
        val remoteParts = parse(remote) ?: return false
        val localParts = parse(local) ?: return true
        val length = maxOf(remoteParts.size, localParts.size)
        for (index in 0 until length) {
            val remotePart = remoteParts.getOrElse(index) { 0 }
            val localPart = localParts.getOrElse(index) { 0 }
            if (remotePart != localPart) return remotePart > localPart
        }
        return false
    }

    private fun parse(version: String?): List<Int>? {
        val cleaned = version?.trim()
            ?.removePrefix("v")
            ?.removePrefix("V")
            ?.takeIf { it.isNotBlank() }
            ?: return null
        val core = cleaned.substringBefore('-').substringBefore('+')
        if (core.isBlank()) return null
        val parts = core.split('.')
        val numbers = ArrayList<Int>(parts.size)
        for (part in parts) {
            numbers.add(part.toIntOrNull() ?: return null)
        }
        return numbers
    }
}