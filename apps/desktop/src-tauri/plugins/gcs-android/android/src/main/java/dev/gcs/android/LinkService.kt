package dev.gcs.android

import android.app.Notification
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.PendingIntent
import android.app.Service
import android.content.Context
import android.content.Intent
import android.content.pm.ServiceInfo
import android.net.wifi.WifiManager
import android.os.Build
import android.os.IBinder
import android.os.PowerManager

/**
 * Keeps the process alive and un-throttled while a vehicle is connected, so telemetry,
 * failsafe alerts and the link threads keep running when the remote's screen is off or
 * another app is in front. Started/stopped by the plugin's `keepScreenOn` command.
 */
class LinkService : Service() {
  private var cpu: PowerManager.WakeLock? = null
  private var wifi: WifiManager.WifiLock? = null

  override fun onBind(intent: Intent?): IBinder? = null

  override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
    val nm = getSystemService(NotificationManager::class.java)
    if (Build.VERSION.SDK_INT >= 26) {
      nm.createNotificationChannel(NotificationChannel(CHANNEL, "Vehicle link", NotificationManager.IMPORTANCE_LOW))
    }
    val open = packageManager.getLaunchIntentForPackage(packageName)?.let {
      PendingIntent.getActivity(this, 0, it, PendingIntent.FLAG_IMMUTABLE or PendingIntent.FLAG_UPDATE_CURRENT)
    }
    val b = if (Build.VERSION.SDK_INT >= 26) Notification.Builder(this, CHANNEL) else @Suppress("DEPRECATION") Notification.Builder(this)
    val n = b.setContentTitle("Vehicle connected")
      .setContentText("Ground station link is running")
      .setSmallIcon(applicationInfo.icon)
      .setOngoing(true)
      .setContentIntent(open)
      .build()
    try {
      if (Build.VERSION.SDK_INT >= 34) startForeground(ID, n, ServiceInfo.FOREGROUND_SERVICE_TYPE_SPECIAL_USE)
      else startForeground(ID, n)
    } catch (e: Exception) {
      stopSelf() // e.g. started while the app was in the background: nothing worse than before
      return START_NOT_STICKY
    }
    if (cpu == null) {
      cpu = getSystemService(PowerManager::class.java).newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "gcs:link").apply {
        setReferenceCounted(false)
        acquire()
      }
      @Suppress("DEPRECATION")
      wifi = applicationContext.getSystemService(Context.WIFI_SERVICE).let { it as? WifiManager }
        ?.createWifiLock(WifiManager.WIFI_MODE_FULL_HIGH_PERF, "gcs:link")?.apply { setReferenceCounted(false); acquire() }
    }
    return START_NOT_STICKY
  }

  override fun onDestroy() {
    try { cpu?.release() } catch (_: Exception) {}
    try { wifi?.release() } catch (_: Exception) {}
    cpu = null
    wifi = null
    super.onDestroy()
  }

  companion object {
    private const val CHANNEL = "gcs_link"
    private const val ID = 4201

    fun start(ctx: Context) {
      val i = Intent(ctx, LinkService::class.java)
      if (Build.VERSION.SDK_INT >= 26) ctx.startForegroundService(i) else ctx.startService(i)
    }

    fun stop(ctx: Context) {
      ctx.stopService(Intent(ctx, LinkService::class.java))
    }
  }
}
