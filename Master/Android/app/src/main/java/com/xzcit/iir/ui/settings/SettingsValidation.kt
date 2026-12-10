package com.xzcit.iir.ui.settings

/**
 * Pure validation helpers shared by the Settings screen and its JVM tests.
 * 设置页与其 JVM 单测共用的纯校验函数。
 */
object SettingsValidation {

    const val MIN_PORT: Int = 1
    const val MAX_PORT: Int = 65535

    private val ROTATIONS = listOf(0, 90, 180, 270)

    /** Parse a web port string, returning null unless it is a valid TCP port. 解析 Web 端口，非法时返回 null。 */
    fun parseWebPort(raw: String?): Int? {
        val value = raw?.trim()?.toIntOrNull() ?: return null
        return value.takeIf { it in MIN_PORT..MAX_PORT }
    }

    /** A static-IP connection requires an explicit CIDR; DHCP does not. 静态 IP 必须填写 CIDR，DHCP 不需要。 */
    fun isStaticIpUsable(staticIp: Boolean, ipCidr: String?): Boolean =
        !staticIp || !ipCidr.isNullOrBlank()

    /** Normalize any degree value into the 0..359 range. 将任意角度归一化到 0..359。 */
    fun normalizeRotation(deg: Int): Int = ((deg % 360) + 360) % 360

    /** Only the four quarter turns offered by the UI are valid. 仅 UI 提供的四个直角旋转有效。 */
    fun isValidRotation(deg: Int): Boolean = normalizeRotation(deg) in ROTATIONS
}