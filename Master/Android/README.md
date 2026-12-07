# XZCIT-IIR Android App

Native Kotlin + Jetpack Compose companion app for the XZCIT-IIR inspection robot.

机器人巡检系统的原生 Android 伴生应用（Kotlin + Jetpack Compose）。

## Stack

- Kotlin 1.9.24, JDK 17, single `:app` Gradle module (Kotlin DSL)
- Jetpack Compose (Material3) + Navigation Compose
- minSdk 26, targetSdk 35, `applicationId` `com.xzcit.iir`
- No Hilt/KSP: dependencies are constructed in `AppContainer` and held by
  `IirApplication`.

## Module layout

```
app/src/main/java/com/xzcit/iir/
  IirApplication.kt   AppContainer.kt   MainActivity.kt
  ble/        BLE provisioning (GATT, chunking)
  network/    REST/WS clients and LAN trust
  ota/        Phone-Relay OTA coordinator
  data/       Encrypted local storage
  ui/theme/   Compose theme
  ui/nav/     IirApp shell + three-tab navigation
```

Empty packages are created by the commits that implement them; a package only
exists once it contains code.

空包由实现它的提交按需创建：只有包含代码时才会出现该目录。

## Build

This repository intentionally has no Gradle wrapper JAR. CI provisions Gradle
8.9 and the Android SDK on a GitHub runner and runs:

```bash
cd Master/Android
gradle testDebugUnitTest assembleDebug
```

The debug APK is uploaded as a workflow artifact. Developers with a local
Android SDK can run the same command; a local machine without JDK 17 and the
SDK cannot assemble the APK.

本仓库刻意不提交 Gradle wrapper JAR：CI 使用托管的 Gradle 8.9 与 Android SDK
构建并上传 debug APK。没有 JDK 17 与 Android SDK 的机器无法本地打包。

## Permissions

Declared in `AndroidManifest.xml`:

- `BLUETOOTH_SCAN` / `BLUETOOTH_CONNECT` (Android 12+ runtime permissions)
- `ACCESS_FINE_LOCATION` (API 30 and below, required for BLE scans)
- `POST_NOTIFICATIONS`
- `REQUEST_INSTALL_PACKAGES` (OTA APK installation)
- `INTERNET` / `ACCESS_NETWORK_STATE` / `ACCESS_WIFI_STATE` for the REST/WS
  links to the robot host

Runtime permission prompts are added by the screens that need them; the manifest
declares the full set up front so later commits do not re-edit it per feature.

运行时权限申请由需要它的页面负责；清单一次性声明完整集合，避免后续提交按功能反复修改。