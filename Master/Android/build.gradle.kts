plugins {
    id("com.android.application") version "8.6.1" apply false
    id("org.jetbrains.kotlin.android") version "1.9.24" apply false
    // Declared here so later commits can enable serialization per-module without
    // touching the root build script again.
    // 在此声明，后续提交可只在模块内启用序列化插件而无需再改根脚本。
    id("org.jetbrains.kotlin.plugin.serialization") version "1.9.24" apply false
}