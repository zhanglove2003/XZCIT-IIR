package com.xzcit.iir

import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Surface
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import com.xzcit.iir.ui.nav.IirApp
import com.xzcit.iir.ui.theme.IirTheme

class MainActivity : ComponentActivity() {

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        val container = (application as IirApplication).container
        setContent {
            IirTheme {
                IirRoot(container)
            }
        }
    }
}

@Composable
private fun IirRoot(container: AppContainer) {
    Surface(
        modifier = Modifier.fillMaxSize(),
        color = MaterialTheme.colorScheme.background,
    ) {
        IirApp(container = container)
    }
}