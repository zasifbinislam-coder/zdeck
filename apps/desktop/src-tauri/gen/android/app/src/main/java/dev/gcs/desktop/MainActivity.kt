package dev.gcs.desktop

import android.Manifest
import android.content.pm.PackageManager
import android.content.Intent
import android.content.res.Configuration
import android.os.Build
import android.os.Bundle
import androidx.core.app.ActivityCompat
import androidx.core.content.ContextCompat
import androidx.activity.OnBackPressedCallback
import androidx.activity.enableEdgeToEdge
import androidx.core.view.WindowCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.WindowInsetsControllerCompat

class MainActivity : TauriActivity() {
  // The UI is a single page: there is no web history to go back through.
  override val handleBackNavigation: Boolean = false

  private var startDensity = 0
  private var startFontScale = 1f

  override fun onCreate(savedInstanceState: Bundle?) {
    startDensity = resources.configuration.densityDpi
    startFontScale = resources.configuration.fontScale
    enableEdgeToEdge()
    super.onCreate(savedInstanceState)
    hideSystemBars()
    // Android 13+: the "vehicle connected" notification of the background link service needs this.
    if (Build.VERSION.SDK_INT >= 33 &&
      ContextCompat.checkSelfPermission(this, Manifest.permission.POST_NOTIFICATIONS) != PackageManager.PERMISSION_GRANTED
    ) ActivityCompat.requestPermissions(this, arrayOf(Manifest.permission.POST_NOTIFICATIONS), 7)
    // Note: density/fontScale are in the manifest's configChanges because recreating the
    // activity left a black webview, and the webview doesn't re-layout for a new density.
    // onConfigurationChanged therefore restarts the whole app on a "Display size" / font change.

    // Back must never close the ground station mid-flight (a stray press on an RC remote's
    // nav bar would drop the link UI). Behave like Home instead: keep the app and the Rust
    // link threads alive in the background.
    onBackPressedDispatcher.addCallback(this, object : OnBackPressedCallback(true) {
      override fun handleOnBackPressed() {
        moveTaskToBack(true)
      }
    })
  }

  override fun onConfigurationChanged(newConfig: Configuration) {
    super.onConfigurationChanged(newConfig)
    if (startDensity != 0 && (newConfig.densityDpi != startDensity || newConfig.fontScale != startFontScale)) restartApp()
  }

  /** Relaunches the app in a fresh process so the webview lays out for the new density. */
  private fun restartApp() {
    val intent = packageManager.getLaunchIntentForPackage(packageName) ?: return
    intent.addFlags(Intent.FLAG_ACTIVITY_NEW_TASK or Intent.FLAG_ACTIVITY_CLEAR_TASK)
    startActivity(intent)
    // The link service and Rust threads die with the process; the new process starts clean.
    Runtime.getRuntime().exit(0)
  }

  override fun onWindowFocusChanged(hasFocus: Boolean) {
    super.onWindowFocusChanged(hasFocus)
    if (hasFocus) hideSystemBars() // dialogs / the shade bring the bars back
  }

  /** Full-screen like a dedicated GCS: bars hidden, a swipe from the edge shows them briefly. */
  private fun hideSystemBars() {
    val c = WindowCompat.getInsetsController(window, window.decorView)
    c.systemBarsBehavior = WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
    c.hide(WindowInsetsCompat.Type.systemBars())
  }
}
