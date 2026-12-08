package com.xzcit.iir.ota

import android.content.Context
import android.content.Intent
import android.net.Uri
import androidx.core.content.FileProvider
import java.io.File

/**
 * Launches the system package installer for a downloaded APK through
 * [FileProvider].
 *
 * The APK is first staged under `filesDir/../cache/ota` so it always falls
 * inside the `cache-path` declared in `res/xml/file_paths.xml`; passing a file
 * outside every declared root would make [FileProvider.getUriForFile] throw.
 * 通过 [FileProvider] 启动系统安装器安装已下载的 APK。先将其暂存到 cache/ota，
 * 确保落在 `file_paths.xml` 声明的 `cache-path` 之内；否则
 * [FileProvider.getUriForFile] 会因路径越界抛异常。
 */
object ApkInstaller {

    const val AUTHORITY: String = "com.xzcit.iir.fileprovider"

    fun install(context: Context, apk: File) {
        val staged = stage(context, apk)
        val uri: Uri = FileProvider.getUriForFile(context, AUTHORITY, staged)
        val intent = Intent(Intent.ACTION_VIEW).apply {
            setDataAndType(uri, "application/vnd.android.package-archive")
            addFlags(Intent.FLAG_ACTIVITY_NEW_TASK)
            addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
        }
        context.startActivity(intent)
    }

    private fun stage(context: Context, apk: File): File {
        val directory = File(context.cacheDir, OTA_CACHE_DIR).apply { mkdirs() }
        val target = File(directory, apk.name)
        if (apk.canonicalFile != target.canonicalFile) {
            apk.copyTo(target, overwrite = true)
        }
        return target
    }

    private const val OTA_CACHE_DIR = "ota"
}