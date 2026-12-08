package com.xzcit.iir.ui.control

import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.gestures.detectTapGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Card
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Slider
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.unit.dp
import androidx.lifecycle.compose.collectAsStateWithLifecycle

/**
 * Control page: camera frames, speed slider, hold-to-drive D-pad and a
 * prominent emergency stop. Direction presses map to the web teleop protocol.
 * 控制页：相机画面、速度条、按住驱动的方向键与醒目急停；方向映射对齐 Web 遥操作。
 */
@Composable
fun ControlScreen(vm: ControlViewModel) {
    val state by vm.state.collectAsStateWithLifecycle()
    LaunchedEffect(Unit) { vm.attach() }
    DisposableEffect(Unit) {
        onDispose { vm.stopAll() }
    }

    Column(
        modifier = Modifier
            .fillMaxSize()
            .verticalScroll(rememberScrollState())
            .padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        StatusRow(state)
        VideoCard(state)
        SpeedCard(state = state, vm = vm)
        DPad(vm = vm, pressedDirection = state.pressedDirection)
        Button(
            onClick = vm::estop,
            modifier = Modifier
                .fillMaxWidth()
                .height(64.dp),
            colors = ButtonDefaults.buttonColors(
                containerColor = MaterialTheme.colorScheme.error,
                contentColor = MaterialTheme.colorScheme.onError,
            ),
        ) {
            Text(text = "急停 / E-STOP", style = MaterialTheme.typography.titleMedium)
        }
        if (state.message.isNotBlank()) {
            Text(
                text = state.message,
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
        if (state.safetyReason?.isNotBlank() == true) {
            Text(
                text = state.safetyReason ?: "",
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.error,
            )
        }
    }
}

@Composable
private fun StatusRow(state: ControlUiState) {
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        StatusCell(
            label = "电量",
            value = state.batteryPercent?.let { "$it%" }
                ?: state.batteryVoltage?.let { "%.2f V".format(it) }
                ?: "-",
            modifier = Modifier.weight(1f),
        )
        StatusCell(
            label = "延迟",
            value = state.latencyMs?.let { "$it ms" } ?: "-",
            modifier = Modifier.weight(1f),
        )
        StatusCell(
            label = "安全门",
            value = state.safetyState,
            modifier = Modifier.weight(1f),
        )
    }
}

@Composable
private fun StatusCell(label: String, value: String, modifier: Modifier = Modifier) {
    Surface(
        modifier = modifier,
        color = MaterialTheme.colorScheme.surfaceVariant,
        shape = RoundedCornerShape(8.dp),
    ) {
        Column(modifier = Modifier.padding(8.dp)) {
            Text(
                text = label,
                style = MaterialTheme.typography.labelSmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
            Text(text = value, style = MaterialTheme.typography.titleMedium)
        }
    }
}

@Composable
private fun VideoCard(state: ControlUiState) {
    Card(modifier = Modifier.fillMaxWidth()) {
        Column(
            modifier = Modifier.padding(12.dp),
            verticalArrangement = Arrangement.spacedBy(6.dp),
        ) {
            Text(text = "相机画面", style = MaterialTheme.typography.titleMedium)
            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .height(220.dp)
                    .clip(RoundedCornerShape(8.dp))
                    .background(Color.Black),
                contentAlignment = Alignment.Center,
            ) {
                val frame = state.videoFrame
                if (frame != null) {
                    Image(
                        bitmap = frame.asImageBitmap(),
                        contentDescription = null,
                        modifier = Modifier.fillMaxSize(),
                        contentScale = ContentScale.Fit,
                    )
                } else {
                    Text(
                        text = if (state.hasHost) "等待 /ws/video 帧…" else "请先在首页连接主机",
                        color = Color.White,
                        style = MaterialTheme.typography.bodyMedium,
                    )
                }
            }
            Text(
                text = if (state.authed) "控制鉴权：已登录" else "控制鉴权：未登录",
                style = MaterialTheme.typography.bodySmall,
                color = if (state.authed) MaterialTheme.colorScheme.primary else MaterialTheme.colorScheme.error,
            )
        }
    }
}

@Composable
private fun SpeedCard(state: ControlUiState, vm: ControlViewModel) {
    Card(modifier = Modifier.fillMaxWidth()) {
        Column(
            modifier = Modifier.padding(12.dp),
            verticalArrangement = Arrangement.spacedBy(4.dp),
        ) {
            Text(
                text = "速度 ${"%.2f".format(state.speed)} m/s",
                style = MaterialTheme.typography.titleMedium,
            )
            Slider(
                value = state.speed,
                onValueChange = vm::setSpeed,
                valueRange = 0f..0.8f,
                steps = 7,
            )
        }
    }
}

@Composable
private fun DPad(vm: ControlViewModel, pressedDirection: String?) {
    Column(
        modifier = Modifier.fillMaxWidth(),
        horizontalAlignment = Alignment.CenterHorizontally,
        verticalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        HoldPad(
            label = "▲",
            active = pressedDirection == "forward",
            onPress = { vm.press("forward") },
            onRelease = { vm.release("forward") },
        )
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            HoldPad(
                label = "◀",
                active = pressedDirection == "left",
                onPress = { vm.press("left") },
                onRelease = { vm.release("left") },
            )
            HoldPad(
                label = "▶",
                active = pressedDirection == "right",
                onPress = { vm.press("right") },
                onRelease = { vm.release("right") },
            )
        }
        HoldPad(
            label = "▼",
            active = pressedDirection == "backward",
            onPress = { vm.press("backward") },
            onRelease = { vm.release("backward") },
        )
    }
}

@Composable
private fun HoldPad(
    label: String,
    active: Boolean,
    onPress: () -> Unit,
    onRelease: () -> Unit,
) {
    val color = if (active) {
        MaterialTheme.colorScheme.primary
    } else {
        MaterialTheme.colorScheme.secondaryContainer
    }
    val contentColor = if (active) {
        MaterialTheme.colorScheme.onPrimary
    } else {
        MaterialTheme.colorScheme.onSecondaryContainer
    }
    Box(
        modifier = Modifier
            .size(76.dp)
            .clip(RoundedCornerShape(12.dp))
            .background(color)
            .pointerInput(Unit) {
                detectTapGestures(
                    onPress = {
                        onPress()
                        tryAwaitRelease()
                        onRelease()
                    },
                )
            },
        contentAlignment = Alignment.Center,
    ) {
        Text(
            text = label,
            style = MaterialTheme.typography.headlineMedium,
            color = contentColor,
        )
    }
}