package com.xzcit.iir.ota

import com.xzcit.iir.network.ApiJson
import kotlinx.serialization.SerialName
import kotlinx.serialization.Serializable
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.longOrNull

/**
 * One downloadable artifact published in a GitHub Release.
 * GitHub Release 中单个可下载产物。
 */
@Serializable
data class ReleaseEntry(
    val version: String = "",
    val sha256: String = "",
    @SerialName("size_bytes") val sizeBytes: Long = 0L,
    val url: String = "",
)

/**
 * Parsed `latest.json` describing the three independently updatable scopes.
 *
 * Supports both the contract-shaped nested form (`app`/`firmware`/`host`
 * objects) and the flat form produced by `.github/workflows/release.yml`
 * (`package`+`package_sha256` -> host, `firmware`+`firmware_sha256` -> firmware,
 * optional `app`+`app_sha256` -> app). A `mirror` prefix rewrites every download
 * URL to the mirror base so the phone never hits github.com directly.
 * 解析后的 `latest.json`，描述三个可独立更新的范围。同时兼容契约的嵌套形态
 * （`app`/`firmware`/`host` 对象）与 release.yml 生成的扁平形态（`package` ->
 * host、`firmware` -> firmware、可选 `app` -> app）。`mirror` 前缀会把所有下载
 * 地址改写为镜像基址，避免手机直连 github.com。
 */
@Serializable
data class LatestManifest(
    val app: ReleaseEntry? = null,
    val firmware: ReleaseEntry? = null,
    val host: ReleaseEntry? = null,
) {
    companion object {
        /**
         * Public release repository hosting the OTA assets; it must match the
         * repository the release workflow publishes to.
         * 存放 OTA 产物的公网仓库；必须与发布工作流实际推送的仓库一致。
         */
        const val REPO: String = "zhanglove2003/XZCIT-IIR"
        const val GITHUB_ASSET_BASE: String = "https://github.com/$REPO/releases/download"
        const val GITHUB_LATEST_URL: String = "https://github.com/$REPO/releases/latest/download/latest.json"

        /**
         * Parse a `latest.json` document, resolving artifact URLs against
         * [mirror] when present, or the release tag directory on GitHub.
         * 解析 `latest.json`；有 [mirror] 时按镜像解析下载地址，否则按 GitHub 标签目录。
         */
        fun parse(json: String, mirror: String? = null): LatestManifest {
            val root = ApiJson.json.parseToJsonElement(json).jsonObject
            val tag = root.string("tag").orEmpty()
            val version = root.string("version").orEmpty()
            val base = if (mirror.isNullOrBlank()) "$GITHUB_ASSET_BASE/$tag" else mirror.trimEnd('/')
            val download = root.obj("download")

            val app = root.obj("app")?.let { entryFromObject(it, version, base) }
                ?: root.string("app")?.let { name ->
                    ReleaseEntry(
                        version = version,
                        sha256 = root.string("app_sha256").orEmpty(),
                        sizeBytes = root.number("app_size"),
                        url = download?.string("app")?.let { "$base/${it.substringAfterLast('/')}" } ?: "$base/$name",
                    )
                }

            val host = root.obj("host")?.let { entryFromObject(it, version, base) }
                ?: root.string("package")?.let { name ->
                    ReleaseEntry(
                        version = version,
                        sha256 = root.string("package_sha256").orEmpty(),
                        sizeBytes = root.number("package_size"),
                        url = "$base/$name",
                    )
                }

            val firmware = root.obj("firmware")?.let { entryFromObject(it, version, base) }
                ?: root.string("firmware")?.let { name ->
                    ReleaseEntry(
                        version = version,
                        sha256 = root.string("firmware_sha256").orEmpty(),
                        sizeBytes = root.number("firmware_size"),
                        url = download?.string("firmware")?.let { "$base/${it.substringAfterLast('/')}" } ?: "$base/$name",
                    )
                }

            return LatestManifest(app = app, firmware = firmware, host = host)
        }

        private fun entryFromObject(source: JsonObject, defaultVersion: String, base: String): ReleaseEntry {
            val name = source.string("name")
            val url = source.string("url") ?: name?.let { "$base/${it.substringAfterLast('/')}" }.orEmpty()
            return ReleaseEntry(
                version = source.string("version") ?: defaultVersion,
                sha256 = source.string("sha256").orEmpty().lowercase(),
                sizeBytes = source.number("size_bytes"),
                url = url,
            )
        }

        private fun JsonObject.string(key: String): String? =
            (this[key] as? JsonPrimitive)?.contentOrNull?.takeIf { it.isNotBlank() }

        private fun JsonObject.number(key: String): Long =
            (this[key] as? JsonPrimitive)?.longOrNull ?: 0L

        private fun JsonObject.obj(key: String): JsonObject? = this[key] as? JsonObject
    }
}