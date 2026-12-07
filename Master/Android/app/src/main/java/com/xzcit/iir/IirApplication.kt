package com.xzcit.iir

import android.app.Application

/**
 * Process entry point that owns the single [AppContainer] instance.
 * 进程入口，持有唯一的 [AppContainer] 实例。
 */
class IirApplication : Application() {

    lateinit var container: AppContainer
        private set

    override fun onCreate() {
        super.onCreate()
        container = AppContainer(this)
    }
}