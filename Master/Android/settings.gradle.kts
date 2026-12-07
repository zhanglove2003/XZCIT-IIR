pluginManagement {
    repositories {
        google()
        mavenCentral()
        gradlePluginPortal()
    }
}

dependencyResolutionManagement {
    repositoriesMode.set(RepositoriesMode.FAIL_ON_PROJECT_REPOS)
    repositories {
        google()
        mavenCentral()
    }
}

rootProject.name = "XZCIT-IIR-Android"

// Single-module project by design: no per-feature Gradle modules, no Hilt/KSP.
// 按设计保持单模块：不拆分 feature 模块，也不引入 Hilt/KSP。
include(":app")