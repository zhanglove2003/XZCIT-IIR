package com.xzcit.iir.ui.settings

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.FilterChip
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Surface
import androidx.compose.material3.Switch
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.input.PasswordVisualTransformation
import androidx.compose.ui.unit.dp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import com.xzcit.iir.ble.BleDevice
import com.xzcit.iir.network.WifiScanEntry

/**
 * Settings page: Wi-Fi provisioning (REST/BLE), web port/HTTPS, camera RTSP and
 * rotation, plus the `manual_steer_invert` switch.
 * 设置页：Wi-Fi 配网（REST/BLE）、Web 端口/HTTPS、摄像头 RTSP 与旋转，以及
 * `manual_steer_invert` 开关。
 */
@Composable
fun SettingsScreen(vm: SettingsViewModel) {
    val state by vm.state.collectAsStateWithLifecycle()
    LaunchedEffect(Unit) { vm.attach() }

    Column(
        modifier = Modifier
            .fillMaxSize()
            .verticalScroll(rememberScrollState())
            .padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        WifiCard(state = state, vm = vm)
        WebCard(state = state, vm = vm)
        CameraCard(state = state, vm = vm)
        if (state.message.isNotBlank()) {
            Surface(
                modifier = Modifier.fillMaxWidth(),
                color = MaterialTheme.colorScheme.surfaceVariant,
                shape = MaterialTheme.shapes.small,
            ) {
                Text(
                    text = state.message,
                    style = MaterialTheme.typography.bodySmall,
                    modifier = Modifier.padding(12.dp),
                )
            }
        }
    }
}

@Composable
private fun WifiCard(state: SettingsUiState, vm: SettingsViewModel) {
    Card(modifier = Modifier.fillMaxWidth()) {
        Column(
            modifier = Modifier.padding(16.dp),
            verticalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            Text(text = "Wi-Fi 配网", style = MaterialTheme.typography.titleMedium)
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                FilterChip(
                    selected = state.useRest,
                    onClick = { vm.setUseRest(true) },
                    label = { Text("REST") },
                )
                FilterChip(
                    selected = !state.useRest,
                    onClick = { vm.setUseRest(false) },
                    label = { Text("BLE") },
                )
            }

            if (!state.useRest) {
                OutlinedTextField(
                    value = state.token,
                    onValueChange = vm::setToken,
                    label = { Text("管理员 Token（BLE 配网）") },
                    singleLine = true,
                    visualTransformation = PasswordVisualTransformation(),
                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Password),
                    modifier = Modifier.fillMaxWidth(),
                )
                OutlinedButton(onClick = vm::toggleBleScan) {
                    Text(if (state.scanningBle) "停止 BLE 扫描" else "扫描 BLE 设备")
                }
                state.bleDevices.take(6).forEach { device ->
                    BleDeviceRow(device = device, vm = vm)
                }
                if (state.bleConnected) {
                    Text(
                        text = "BLE 已连接",
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.primary,
                    )
                }
            }

            OutlinedButton(onClick = vm::scanWifi, enabled = !state.scanningWifi) {
                Text(if (state.scanningWifi) "扫描中…" else "扫描 Wi-Fi")
            }
            state.networks.take(15).forEach { network ->
                NetworkRow(network = network, onSelect = { vm.setSsid(network.ssid) })
            }

            OutlinedTextField(
                value = state.ssid,
                onValueChange = vm::setSsid,
                label = { Text("SSID") },
                singleLine = true,
                modifier = Modifier.fillMaxWidth(),
            )
            OutlinedTextField(
                value = state.password,
                onValueChange = vm::setPassword,
                label = { Text("Wi-Fi 密码") },
                singleLine = true,
                visualTransformation = PasswordVisualTransformation(),
                keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Password),
                modifier = Modifier.fillMaxWidth(),
            )
            SwitchRow(
                label = "静态 IP",
                checked = state.staticIp,
                onCheckedChange = vm::setStaticIp,
            )
            if (state.staticIp) {
                OutlinedTextField(
                    value = state.ipCidr,
                    onValueChange = vm::setIpCidr,
                    label = { Text("IP CIDR，如 192.168.1.50/24") },
                    singleLine = true,
                    modifier = Modifier.fillMaxWidth(),
                )
                OutlinedTextField(
                    value = state.gateway,
                    onValueChange = vm::setGateway,
                    label = { Text("网关") },
                    singleLine = true,
                    modifier = Modifier.fillMaxWidth(),
                )
                OutlinedTextField(
                    value = state.dns,
                    onValueChange = vm::setDns,
                    label = { Text("DNS") },
                    singleLine = true,
                    modifier = Modifier.fillMaxWidth(),
                )
            }
            Button(onClick = vm::connectWifi, enabled = !state.busy) {
                Text(if (state.busy) "提交中…" else "连接 Wi-Fi")
            }
        }
    }
}

@Composable
private fun BleDeviceRow(device: BleDevice, vm: SettingsViewModel) {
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
private fun NetworkRow(network: WifiScanEntry, onSelect: () -> Unit) {
    Row(
        modifier = Modifier.fillMaxWidth(),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Text(
            text = "${network.ssid}  ${network.signal} dBm  ${network.security}",
            style = MaterialTheme.typography.bodySmall,
            modifier = Modifier.weight(1f),
        )
        TextButton(onClick = onSelect) { Text(if (network.inUse) "当前" else "选择") }
    }
}

@Composable
private fun WebCard(state: SettingsUiState, vm: SettingsViewModel) {
    Card(modifier = Modifier.fillMaxWidth()) {
        Column(
            modifier = Modifier.padding(16.dp),
            verticalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            Text(text = "Web 服务", style = MaterialTheme.typography.titleMedium)
            OutlinedTextField(
                value = state.webPort,
                onValueChange = vm::setWebPort,
                label = { Text("Web 端口") },
                singleLine = true,
                keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                modifier = Modifier.fillMaxWidth(),
            )
            SwitchRow(
                label = "强制 HTTPS",
                checked = state.forceHttps,
                onCheckedChange = vm::setForceHttps,
            )
            Button(onClick = vm::saveWebSettings, enabled = !state.busy) {
                Text("保存 Web 设置")
            }
        }
    }
}

@Composable
private fun CameraCard(state: SettingsUiState, vm: SettingsViewModel) {
    Card(modifier = Modifier.fillMaxWidth()) {
        Column(
            modifier = Modifier.padding(16.dp),
            verticalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            Text(text = "摄像头与转向", style = MaterialTheme.typography.titleMedium)
            OutlinedTextField(
                value = state.rtspUrl,
                onValueChange = vm::setRtspUrl,
                label = { Text("rtsp_publish_url") },
                singleLine = true,
                modifier = Modifier.fillMaxWidth(),
            )
            RotationDropdown(current = state.rotationDeg, onSelect = vm::setRotation)
            SwitchRow(
                label = "manual_steer_invert（仅手动遥控）",
                checked = state.steerInvert,
                onCheckedChange = vm::toggleSteerInvert,
            )
            Button(onClick = vm::savePrefs, enabled = !state.busy) {
                Text("保存摄像头/转向设置")
            }
        }
    }
}

@Composable
private fun RotationDropdown(current: Int, onSelect: (Int) -> Unit) {
    var expanded by remember { mutableStateOf(false) }
    Box {
        OutlinedButton(onClick = { expanded = true }) {
            Text("画面旋转：$current°")
        }
        DropdownMenu(expanded = expanded, onDismissRequest = { expanded = false }) {
            listOf(0, 90, 180, 270).forEach { deg ->
                DropdownMenuItem(
                    text = { Text("$deg°") },
                    onClick = {
                        onSelect(deg)
                        expanded = false
                    },
                )
            }
        }
    }
}

@Composable
private fun SwitchRow(label: String, checked: Boolean, onCheckedChange: (Boolean) -> Unit) {
    Row(
        modifier = Modifier.fillMaxWidth(),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Text(text = label, style = MaterialTheme.typography.bodyMedium, modifier = Modifier.weight(1f))
        Switch(checked = checked, onCheckedChange = onCheckedChange)
    }
}