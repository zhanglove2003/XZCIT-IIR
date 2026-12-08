package com.xzcit.iir.ui.home

import android.Manifest
import android.content.pm.PackageManager
import android.os.Build
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.input.PasswordVisualTransformation
import androidx.compose.ui.unit.dp
import androidx.core.content.ContextCompat
import androidx.compose.foundation.text.KeyboardOptions
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import com.xzcit.iir.ble.BleDevice
import com.xzcit.iir.network.SelfTestItem

/**
 * Home page: connection bar, live status, one-click self-test and Phone-Relay
 * OTA. Bluetooth runtime permissions are requested here for Android 12+.
 * 首页：连接条、实时状态、一键自检与 Phone-Relay OTA；Android 12+ 蓝牙运行时
 * 权限在此申请。
 */
@Composable
fun HomeScreen(vm: HomeViewModel) {
    val state by vm.state.collectAsStateWithLifecycle()
    RequestBluetoothPermissions()
    LaunchedEffect(Unit) { vm.attach() }

    LazyColumn(
        modifier = Modifier
            .fillMaxSize()
            .padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        item { ConnectionCard(state = state, vm = vm) }
        item { StatusCard(state = state, vm = vm) }
        item { SelfTestCard(state = state, vm = vm) }
        item { OtaCard(state = state, vm = vm) }
        if (state.message.isNotBlank()) {
            item { MessageText(state.message) }
        }
    }
}

@Composable
private fun RequestBluetoothPermissions() {
    val context = LocalContext.current
    val launcher = rememberLauncherForActivityResult(
        contract = ActivityResultContracts.RequestMultiplePermissions(),
    ) { }
    LaunchedEffect(Unit) {
        val permissions = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            arrayOf(Manifest.permission.BLUETOOTH_SCAN, Manifest.permission.BLUETOOTH_CONNECT)
        } else {
            arrayOf(Manifest.permission.ACCESS_FINE_LOCATION)
        }
        val missing = permissions.filter {
            ContextCompat.checkSelfPermission(context, it) != PackageManager.PERMISSION_GRANTED
        }
        if (missing.isNotEmpty()) launcher.launch(missing.toTypedArray())
    }
}

@Composable
private fun ConnectionCard(state: HomeUiState, vm: HomeViewModel) {
    Card(modifier = Modifier.fillMaxWidth()) {
        Column(
            modifier = Modifier.padding(16.dp),
            verticalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            Text(text = "设备连接", style = MaterialTheme.typography.titleMedium)
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                OutlinedTextField(
                    value = state.ip,
                    onValueChange = vm::setIp,
                    label = { Text("IP") },
                    singleLine = true,
                    modifier = Modifier.weight(2f),
                )
                OutlinedTextField(
                    value = state.port,
                    onValueChange = vm::setPort,
                    label = { Text("端口") },
                    singleLine = true,
                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                    modifier = Modifier.weight(1f),
                )
            }
            OutlinedTextField(
                value = state.token,
                onValueChange = vm::setToken,
                label = { Text("管理员 Token") },
                singleLine = true,
                visualTransformation = PasswordVisualTransformation(),
                keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Password),
                modifier = Modifier.fillMaxWidth(),
            )
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                Button(
                    onClick = vm::connect,
                    enabled = !state.connecting,
                ) {
                    Text(if (state.connecting) "连接中…" else "直连主机")
                }
                OutlinedButton(onClick = vm::toggleBleScan) {
                    Text(if (state.scanningBle) "停止扫描" else "BLE 扫描")
                }
            }
            state.host?.let { host ->
                Text(
                    text = "已保存：${host.ip}:${host.port}",
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
            state.bleDevices.take(8).forEach { device ->
                BleDeviceRow(device = device, vm = vm)
            }
        }
    }
}

@Composable
private fun BleDeviceRow(device: BleDevice, vm: HomeViewModel) {
    Row(
        modifier = Modifier.fillMaxWidth(),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Column(modifier = Modifier.weight(1f)) {
            Text(text = device.name, style = MaterialTheme.typography.bodyMedium)
            Text(
                text = device.address,
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
        TextButton(onClick = { vm.connectBle(device) }) { Text("连接") }
    }
}

@Composable
private fun StatusCard(state: HomeUiState, vm: HomeViewModel) {
    val status = state.status
    Card(modifier = Modifier.fillMaxWidth()) {
        Column(
            modifier = Modifier.padding(16.dp),
            verticalArrangement = Arrangement.spacedBy(6.dp),
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text(
                    text = "实时状态",
                    style = MaterialTheme.typography.titleMedium,
                    modifier = Modifier.weight(1f),
                )
                TextButton(onClick = vm::refreshOtaStatus) { Text("刷新") }
            }
            Text(text = "固件：${state.firmwareLocal ?: "-"}", style = MaterialTheme.typography.bodyMedium)
            Text(text = "上位机：${state.hostLocal ?: "-"}", style = MaterialTheme.typography.bodyMedium)
            Text(text = "App：${state.appVersion.ifBlank { "-" }}", style = MaterialTheme.typography.bodyMedium)

            val battery = status?.battery
            Text(
                text = "电池：${battery?.voltageV?.let { "%.2f V".format(it) } ?: "-"} / " +
                    "${battery?.percent?.let { "$it%" } ?: "-"}",
                style = MaterialTheme.typography.bodyMedium,
            )
            val mileage = status?.chassis?.mileageM
            Text(
                text = "里程：${mileage?.let { "%.2f km".format(it / 1000.0) } ?: "-"}",
                style = MaterialTheme.typography.bodyMedium,
            )

            val safety = status?.driveSafety
            Text(
                text = "安全门：${safety?.state ?: "unknown"}" +
                    (safety?.allowed?.let { if (it) "（允许）" else "（禁止）" } ?: ""),
                style = MaterialTheme.typography.bodyMedium,
                color = if (safety?.allowed == false) {
                    MaterialTheme.colorScheme.error
                } else {
                    MaterialTheme.colorScheme.onSurface
                },
            )
            safety?.reason?.takeIf { it.isNotBlank() }?.let {
                Text(
                    text = it,
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.error,
                )
            }

            status?.nodes?.let { nodes ->
                Text(
                    text = "节点：camera=${nodes.cameraNode} / lidar=${nodes.lidarNode} / " +
                        "c50c=${nodes.c50cUart3Node} / chassis=${nodes.chassisStatusNode} / " +
                        "web=${nodes.webBridge}",
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        }
    }
}

@Composable
private fun SelfTestCard(state: HomeUiState, vm: HomeViewModel) {
    Card(modifier = Modifier.fillMaxWidth()) {
        Column(
            modifier = Modifier.padding(16.dp),
            verticalArrangement = Arrangement.spacedBy(6.dp),
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text(
                    text = "一键自检",
                    style = MaterialTheme.typography.titleMedium,
                    modifier = Modifier.weight(1f),
                )
                Button(onClick = vm::runSelfTest, enabled = !state.selfTestRunning) {
                    Text(if (state.selfTestRunning) "自检中…" else "开始")
                }
            }
            state.selfTest?.items?.forEach { item -> SelfTestRow(item) }
            state.selfTest?.let {
                Text(
                    text = "总耗时 ${it.totalMs} ms",
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        }
    }
}

@Composable
private fun SelfTestRow(item: SelfTestItem) {
    Column(modifier = Modifier.fillMaxWidth()) {
        Text(
            text = "${item.name.ifBlank { item.id }}：${item.status}（${item.latencyMs} ms）",
            style = MaterialTheme.typography.bodyMedium,
            color = statusColor(item.status),
        )
        item.detail?.let { detail ->
            Text(
                text = detail.toString(),
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
    }
}

@Composable
private fun OtaCard(state: HomeUiState, vm: HomeViewModel) {
    Card(modifier = Modifier.fillMaxWidth()) {
        Column(
            modifier = Modifier.padding(16.dp),
            verticalArrangement = Arrangement.spacedBy(6.dp),
        ) {
            Text(text = "Phone-Relay OTA", style = MaterialTheme.typography.titleMedium)
            OutlinedTextField(
                value = state.mirror,
                onValueChange = vm::setMirror,
                label = { Text("镜像前缀（可选）") },
                singleLine = true,
                modifier = Modifier.fillMaxWidth(),
            )
            Button(onClick = vm::fetchLatest, enabled = !state.otaFetching) {
                Text(if (state.otaFetching) "获取中…" else "检查更新")
            }

            OtaVersionRow(
                label = "App",
                local = state.appVersion.ifBlank { "-" },
                remote = state.manifest?.app?.version,
                needsUpdate = state.appNeedsUpdate,
                action = "下载并安装",
                enabled = !state.updaterRunning && !state.otaBusy,
                onAction = vm::installAppUpdate,
            )
            OtaVersionRow(
                label = "固件",
                local = state.firmwareLocal ?: "-",
                remote = state.manifest?.firmware?.version,
                needsUpdate = state.firmwareNeedsUpdate,
                action = "下载并更新",
                enabled = !state.updaterRunning && !state.otaBusy,
                onAction = vm::updateFirmware,
            )
            OtaVersionRow(
                label = "上位机",
                local = state.hostLocal ?: "-",
                remote = state.manifest?.host?.version,
                needsUpdate = state.hostNeedsUpdate,
                action = "下载并更新",
                enabled = !state.updaterRunning && !state.otaBusy,
                onAction = vm::updateHost,
            )

            if (state.otaPercent in 1..99 || state.otaBusy || state.updaterRunning) {
                LinearProgressIndicator(
                    progress = (state.otaPercent / 100f).coerceIn(0f, 1f),
                    modifier = Modifier.fillMaxWidth(),
                )
            }
            if (state.otaStage.isNotBlank()) {
                Text(
                    text = "${state.otaStage} ${state.otaPercent}%",
                    style = MaterialTheme.typography.bodySmall,
                )
            }
            OutlinedButton(
                onClick = vm::rollback,
                enabled = !state.updaterRunning && !state.otaBusy,
            ) {
                Text("回滚上次更新")
            }
            if (state.otaMessage.isNotBlank()) {
                Text(
                    text = state.otaMessage,
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        }
    }
}

@Composable
private fun OtaVersionRow(
    label: String,
    local: String,
    remote: String?,
    needsUpdate: Boolean,
    action: String,
    enabled: Boolean,
    onAction: () -> Unit,
) {
    Row(
        modifier = Modifier.fillMaxWidth(),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Column(modifier = Modifier.weight(1f)) {
            Text(text = label, style = MaterialTheme.typography.bodyMedium)
            Text(
                text = "本地 $local → 远端 ${remote ?: "-"}",
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
        if (needsUpdate) {
            TextButton(onClick = onAction, enabled = enabled) { Text(action) }
        } else {
            Text(
                text = "最新",
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.primary,
            )
        }
    }
}

@Composable
private fun MessageText(message: String) {
    Surface(
        modifier = Modifier.fillMaxWidth(),
        color = MaterialTheme.colorScheme.surfaceVariant,
        shape = MaterialTheme.shapes.small,
    ) {
        Text(
            text = message,
            style = MaterialTheme.typography.bodySmall,
            modifier = Modifier.padding(12.dp),
        )
    }
}

@Composable
private fun statusColor(status: String): androidx.compose.ui.graphics.Color = when (status.lowercase()) {
    "ok", "pass", "passed", "true" -> MaterialTheme.colorScheme.primary
    "fail", "failed", "error" -> MaterialTheme.colorScheme.error
    else -> MaterialTheme.colorScheme.onSurfaceVariant
}