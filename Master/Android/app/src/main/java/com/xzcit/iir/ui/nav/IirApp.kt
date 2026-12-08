package com.xzcit.iir.ui.nav

import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.padding
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Home
import androidx.compose.material.icons.filled.PlayArrow
import androidx.compose.material.icons.filled.Settings
import androidx.compose.material3.Icon
import androidx.compose.material3.NavigationBar
import androidx.compose.material3.NavigationBarItem
import androidx.compose.material3.Scaffold
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.res.stringResource
import androidx.lifecycle.viewmodel.compose.viewModel
import androidx.navigation.NavGraph.Companion.findStartDestination
import androidx.navigation.compose.NavHost
import androidx.navigation.compose.composable
import androidx.navigation.compose.currentBackStackEntryAsState
import androidx.navigation.compose.rememberNavController
import com.xzcit.iir.AppContainer
import com.xzcit.iir.R
import com.xzcit.iir.ui.control.ControlScreen
import com.xzcit.iir.ui.control.ControlViewModel
import com.xzcit.iir.ui.home.HomeScreen
import com.xzcit.iir.ui.home.HomeViewModel
import com.xzcit.iir.ui.settings.SettingsScreen
import com.xzcit.iir.ui.settings.SettingsViewModel

private enum class IirTab(
    val route: String,
    val labelRes: Int,
    val icon: ImageVector,
) {
    Home("home", R.string.tab_home, Icons.Filled.Home),
    Control("control", R.string.tab_control, Icons.Filled.PlayArrow),
    Settings("settings", R.string.tab_settings, Icons.Filled.Settings),
}

/**
 * Three-tab application shell. Each destination owns its ViewModel, created
 * through a manual factory that injects dependencies from [container].
 * 三 Tab 应用外壳。每个目的地持有自己的 ViewModel，通过手工工厂从 [container]
 * 注入依赖。
 */
@Composable
fun IirApp(container: AppContainer) {
    val navController = rememberNavController()
    val backStackEntry by navController.currentBackStackEntryAsState()
    val currentRoute = backStackEntry?.destination?.route ?: IirTab.Home.route

    Scaffold(
        modifier = Modifier.fillMaxSize(),
        bottomBar = {
            NavigationBar {
                IirTab.values().forEach { tab ->
                    NavigationBarItem(
                        selected = currentRoute == tab.route,
                        onClick = {
                            navController.navigate(tab.route) {
                                popUpTo(navController.graph.findStartDestination().id) {
                                    saveState = true
                                }
                                launchSingleTop = true
                                restoreState = true
                            }
                        },
                        icon = {
                            Icon(
                                imageVector = tab.icon,
                                contentDescription = stringResource(tab.labelRes),
                            )
                        },
                        label = { Text(text = stringResource(tab.labelRes)) },
                    )
                }
            }
        },
    ) { innerPadding ->
        NavHost(
            navController = navController,
            startDestination = IirTab.Home.route,
            modifier = Modifier.padding(innerPadding),
        ) {
            composable(IirTab.Home.route) {
                val vm = viewModel<HomeViewModel>(factory = HomeViewModel.factory(container))
                HomeScreen(vm)
            }
            composable(IirTab.Control.route) {
                val vm = viewModel<ControlViewModel>(factory = ControlViewModel.factory(container))
                ControlScreen(vm)
            }
            composable(IirTab.Settings.route) {
                val vm = viewModel<SettingsViewModel>(factory = SettingsViewModel.factory(container))
                SettingsScreen(vm)
            }
        }
    }
}