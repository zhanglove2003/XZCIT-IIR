plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
    id("org.jetbrains.kotlin.plugin.serialization")
}

android {
    namespace = "com.xzcit.iir"
    compileSdk = 35

    defaultConfig {
        applicationId = "com.xzcit.iir"
        minSdk = 26
        targetSdk = 35
        versionCode = 1
        versionName = "0.1.0"
    }

    buildTypes {
        release {
            isMinifyEnabled = false
            proguardFiles(
                getDefaultProguardFile("proguard-android-optimize.txt"),
                "proguard-rules.pro",
            )
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    kotlinOptions {
        jvmTarget = "17"
    }

    sourceSets.getByName("test").resources.srcDir("../../BLE/tests/fixtures")
    sourceSets.getByName("test").resources.srcDir("../../Web-Next/deploy/fixtures/robot-prefs")

    buildFeatures {
        compose = true
    }

    composeOptions {
        // Matches Kotlin 1.9.24.
        // 与 Kotlin 1.9.24 配套。
        kotlinCompilerExtensionVersion = "1.5.14"
    }

    packaging {
        resources {
            excludes += "/META-INF/{AL2.0,LGPL2.1}"
        }
    }
}

dependencies {
    implementation("androidx.core:core-ktx:1.13.1")
    implementation("androidx.activity:activity-compose:1.9.0")
    implementation("androidx.lifecycle:lifecycle-runtime-ktx:2.8.0")
    implementation("androidx.lifecycle:lifecycle-runtime-compose:2.8.0")
    implementation("androidx.lifecycle:lifecycle-viewmodel-compose:2.8.0")
    // ViewModel scope/coroutine extensions used by the three screen ViewModels.
    // 三页 ViewModel 使用的 scope/协程扩展。
    implementation("androidx.lifecycle:lifecycle-viewmodel-ktx:2.8.0")
    implementation("org.jetbrains.kotlinx:kotlinx-coroutines-android:1.8.1")

    // Phase 1 REST / WS transport and JSON codec.
    // Phase 1 REST / WS 传输与 JSON 编解码。
    implementation("com.squareup.okhttp3:okhttp:4.12.0")
    implementation("org.jetbrains.kotlinx:kotlinx-serialization-json:1.6.3")

    // Encrypted storage for the admin token; alpha pinned for minSdk26/targetSdk35.
    // 管理员 Token 的加密存储；锁定 alpha 版本以兼容 minSdk26/targetSdk35。
    implementation("androidx.security:security-crypto:1.1.0-alpha06")

    val composeBom = platform("androidx.compose:compose-bom:2024.06.00")
    implementation(composeBom)
    implementation("androidx.compose.ui:ui")
    implementation("androidx.compose.ui:ui-graphics")
    implementation("androidx.compose.ui:ui-tooling-preview")
    implementation("androidx.compose.material3:material3")
    // Only the core icon set: three tab icons cover the shell and keep the APK lean.
    // 仅用 core 图标集：三 Tab 已够用，避免引入体积较大的 extended 图标包。
    implementation("androidx.compose.material:material-icons-core")
    implementation("androidx.navigation:navigation-compose:2.7.7")

    // Pure-JVM unit tests; they must not reference Android runtime classes.
    // 纯 JVM 单测；不得引用 Android 运行时类。
    testImplementation("junit:junit:4.13.2")

    debugImplementation("androidx.compose.ui:ui-tooling")
}
