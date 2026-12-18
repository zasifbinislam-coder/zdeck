package dev.gcs.android

import android.Manifest
import android.annotation.SuppressLint
import android.app.Activity
import android.app.PendingIntent
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothClass
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothGatt
import android.bluetooth.BluetoothGattCallback
import android.bluetooth.BluetoothGattCharacteristic
import android.bluetooth.BluetoothGattDescriptor
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothProfile
import android.bluetooth.BluetoothSocket
import android.bluetooth.le.ScanCallback
import android.bluetooth.le.ScanResult
import android.bluetooth.le.ScanSettings
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.content.pm.PackageManager
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbManager
import android.net.Uri
import android.os.Build
import android.os.Handler
import android.os.Looper
import android.provider.OpenableColumns
import android.speech.tts.TextToSpeech
import android.util.Base64
import android.view.WindowManager
import android.graphics.Color
import android.widget.FrameLayout
import android.view.ViewGroup
import androidx.core.content.ContextCompat
import androidx.media3.common.MediaItem
import androidx.media3.common.PlaybackException
import androidx.media3.common.Player
import androidx.media3.common.VideoSize
import androidx.media3.common.util.UnstableApi
import androidx.media3.exoplayer.DefaultLoadControl
import androidx.media3.exoplayer.ExoPlayer
import androidx.media3.exoplayer.rtsp.RtspMediaSource
import androidx.media3.ui.AspectRatioFrameLayout
import androidx.media3.ui.PlayerView
import app.tauri.PermissionState
import app.tauri.annotation.Command
import app.tauri.annotation.InvokeArg
import app.tauri.annotation.Permission
import app.tauri.annotation.PermissionCallback
import app.tauri.annotation.TauriPlugin
import app.tauri.plugin.Channel
import app.tauri.plugin.Invoke
import app.tauri.plugin.JSArray
import app.tauri.plugin.JSObject
import app.tauri.plugin.Plugin
import com.hoho.android.usbserial.driver.UsbSerialPort
import com.hoho.android.usbserial.driver.UsbSerialProber
import com.hoho.android.usbserial.util.SerialInputOutputManager
import java.io.IOException
import java.util.Locale
import java.util.UUID
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.Executors
import java.util.concurrent.Semaphore
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicInteger

@InvokeArg class ScreenArgs { var on: Boolean = false }
@InvokeArg class SpeakArgs { var text: String = "" }
@InvokeArg class UriArgs { var uri: String = "" }
@InvokeArg class WriteUriArgs { var uri: String = ""; var data: String = "" }
@InvokeArg class ScanArgs { var ms: Long = 4000 }
@InvokeArg class OpenArgs { var name: String = ""; var baud: Int = 57600; var onData: Channel? = null }
@InvokeArg class VideoArgs { var url: String = ""; var x: Int = 0; var y: Int = 0; var w: Int = 0; var h: Int = 0; var tcp: Boolean = false; var behind: Boolean = false }
@InvokeArg class PortIdArgs { var id: Int = 0 }
@InvokeArg class PortWriteArgs { var id: Int = 0; var data: String = "" }

/** An open byte-stream port. Received bytes go to [channel] from the port's own thread. */
private abstract class Port(val channel: Channel) {
  /** Writes happen on this thread, in order, so a slow link never blocks the caller. */
  val writer = Executors.newSingleThreadExecutor()
  @Volatile var closed = false

  abstract fun write(bytes: ByteArray)
  protected abstract fun closeInner()

  fun data(bytes: ByteArray, len: Int = bytes.size) {
    if (closed || len <= 0) return
    val o = JSObject()
    o.put("d", Base64.encodeToString(bytes, 0, len, Base64.NO_WRAP))
    channel.send(o)
  }

  fun close(error: String? = null) {
    if (closed) return
    closed = true
    writer.shutdownNow()
    try { closeInner() } catch (_: Exception) {}
    val o = JSObject()
    o.put("closed", true)
    if (error != null) o.put("error", error)
    channel.send(o)
  }
}

@TauriPlugin(
  permissions = [
    Permission(strings = [Manifest.permission.BLUETOOTH_CONNECT, Manifest.permission.BLUETOOTH_SCAN], alias = "bluetooth"),
    Permission(strings = [Manifest.permission.ACCESS_FINE_LOCATION], alias = "bluetoothLegacy"),
  ]
)
class GcsPlugin(private val activity: Activity) : Plugin(activity) {
  private val io = Executors.newCachedThreadPool()
  private val main = Handler(Looper.getMainLooper())
  private val ports = ConcurrentHashMap<Int, Port>()
  private val nextId = AtomicInteger(1)

  private var tts: TextToSpeech? = null
  @Volatile private var ttsReady = false

  /** BLE devices seen by the last scans, by MAC. */
  private val bleSeen = ConcurrentHashMap<String, JSObject>()

  override fun load(webView: android.webkit.WebView) {
    super.load(webView)
    webViewRef = webView
    tts = TextToSpeech(activity) { status ->
      ttsReady = status == TextToSpeech.SUCCESS
      if (ttsReady) tts?.language = Locale.getDefault()
    }
  }

  // ---------------------------------------------------------------- video

  private var webViewRef: android.webkit.WebView? = null
  private var player: ExoPlayer? = null
  private var playerView: PlayerView? = null
  private var videoUrl = ""
  private var videoTcp = false
  private var videoBehind = false
  private var webViewTransparent = false
  @Volatile private var videoState = "idle"
  @Volatile private var videoError: String? = null
  @Volatile private var videoW = 0
  @Volatile private var videoH = 0

  /** Shows (or moves) the native player over the webview at the given window pixels. */
  @UnstableApi
  @Command
  fun videoShow(invoke: Invoke) {
    val a = invoke.parseArgs(VideoArgs::class.java)
    activity.runOnUiThread {
      try {
        val root = activity.findViewById<ViewGroup>(android.R.id.content)
        // JS measures against the webview; the content root may be offset from it (insets).
        val wv = IntArray(2); val rt = IntArray(2)
        webViewRef?.getLocationInWindow(wv)
        root.getLocationInWindow(rt)
        val lp = FrameLayout.LayoutParams(a.w.coerceAtLeast(1), a.h.coerceAtLeast(1)).apply {
          leftMargin = a.x + (wv[0] - rt[0]); topMargin = a.y + (wv[1] - rt[1])
        }
        var view = playerView
        // "behind": the video sits under a transparent webview, so the page's own controls draw on top of it.
        if (view != null && videoBehind != a.behind) {
          view.player = null
          root.removeView(view)
          view = null
          playerView = null
        }
        if (view == null) {
          view = PlayerView(activity).apply {
            useController = false
            setShutterBackgroundColor(Color.BLACK)
            setBackgroundColor(Color.BLACK) // letterbox bars
            resizeMode = AspectRatioFrameLayout.RESIZE_MODE_FIT
            isClickable = false
            isFocusable = false
          }
          playerView = view
          videoBehind = a.behind
          if (a.behind) root.addView(view, 0, lp) else root.addView(view, lp)
          view.player = player
        } else {
          view.layoutParams = lp
        }
        if (a.behind) { webViewRef?.setBackgroundColor(Color.TRANSPARENT); webViewTransparent = true }
        if (player == null || a.url != videoUrl || a.tcp != videoTcp) startPlayer(a.url, a.tcp)
        invoke.resolve(JSObject())
      } catch (e: Exception) {
        invoke.reject("video: ${e.message}")
      }
    }
  }

  @UnstableApi
  private fun startPlayer(url: String, tcp: Boolean) {
    player?.release()
    videoUrl = url; videoTcp = tcp
    videoState = "connecting"; videoError = null; videoW = 0; videoH = 0
    // Small buffers: for flying, a fresh picture matters more than a smooth one.
    val load = DefaultLoadControl.Builder().setBufferDurationsMs(250, 500, 100, 200).build()
    val p = ExoPlayer.Builder(activity).setLoadControl(load).build()
    val item = MediaItem.Builder().setUri(url)
      .setLiveConfiguration(MediaItem.LiveConfiguration.Builder().setTargetOffsetMs(300).setMinOffsetMs(100).setMaxOffsetMs(1000).setMaxPlaybackSpeed(1.1f).build())
      .build()
    if (url.startsWith("rtsp", ignoreCase = true)) {
      p.setMediaSource(RtspMediaSource.Factory().setForceUseRtpTcp(tcp).setTimeoutMs(8000).createMediaSource(item))
    } else {
      p.setMediaItem(item)
      p.repeatMode = Player.REPEAT_MODE_ONE // a file or recorded stream loops instead of freezing on its last frame
    }
    p.addListener(object : Player.Listener {
      override fun onPlaybackStateChanged(state: Int) {
        videoState = when (state) {
          Player.STATE_BUFFERING -> "connecting"
          Player.STATE_READY -> "playing"
          Player.STATE_ENDED -> "ended"
          else -> videoState
        }
      }
      override fun onPlayerError(error: PlaybackException) {
        videoState = "error"
        videoError = "${error.errorCodeName}: ${error.cause?.message ?: error.message}"
      }
      override fun onVideoSizeChanged(size: VideoSize) { videoW = size.width; videoH = size.height }
    })
    p.playWhenReady = true
    p.prepare()
    playerView?.player = p
    player = p
  }

  @Command
  fun videoHide(invoke: Invoke) {
    activity.runOnUiThread {
      stopVideo()
      invoke.resolve(JSObject())
    }
  }

  private fun stopVideo() {
    playerView?.let { (it.parent as? ViewGroup)?.removeView(it); it.player = null }
    playerView = null
    player?.release()
    player = null
    videoUrl = ""; videoState = "idle"; videoError = null; videoBehind = false
    // Back to an opaque page: a transparent webview made canvas drawing (the attitude view) come out black.
    if (webViewTransparent) {
      webViewRef?.setBackgroundColor(Color.parseColor("#070A0E"))
      webViewTransparent = false
    }
  }

  @Command
  fun videoStatus(invoke: Invoke) {
    invoke.resolve(JSObject().apply {
      put("state", videoState)
      put("error", videoError)
      put("width", videoW)
      put("height", videoH)
    })
  }

  override fun onDestroy() {
    stopVideo()
    ports.values.forEach { it.close("app closed") }
    tts?.shutdown()
    super.onDestroy()
  }

  // ---------------------------------------------------------------- screen, voice

  @Command
  fun keepScreenOn(invoke: Invoke) {
    val a = invoke.parseArgs(ScreenArgs::class.java)
    activity.runOnUiThread {
      if (a.on) activity.window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
      else activity.window.clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
      // Same moment = vehicle connected / gone: also run the background link service.
      try { if (a.on) LinkService.start(activity) else LinkService.stop(activity) } catch (_: Exception) {}
      invoke.resolve(JSObject())
    }
  }

  @Command
  fun speak(invoke: Invoke) {
    val a = invoke.parseArgs(SpeakArgs::class.java)
    val t = tts
    if (t == null || !ttsReady) {
      invoke.reject("text-to-speech is not ready (install a voice in Android settings)")
      return
    }
    // QUEUE_ADD: alerts must not cut each other off; the UI already de-duplicates.
    t.speak(a.text, TextToSpeech.QUEUE_ADD, null, "gcs-" + System.nanoTime())
    invoke.resolve(JSObject())
  }

  // ---------------------------------------------------------------- content:// files

  private fun displayName(uri: Uri): String? = try {
    activity.contentResolver.query(uri, arrayOf(OpenableColumns.DISPLAY_NAME), null, null, null)?.use { c ->
      if (c.moveToFirst()) c.getString(0) else null
    }
  } catch (_: Exception) { null } ?: uri.lastPathSegment?.substringAfterLast('/')

  @Command
  fun readUri(invoke: Invoke) {
    val a = invoke.parseArgs(UriArgs::class.java)
    io.execute {
      try {
        val uri = Uri.parse(a.uri)
        val bytes = activity.contentResolver.openInputStream(uri)?.use { it.readBytes() }
          ?: throw IOException("cannot open ${a.uri}")
        val o = JSObject()
        o.put("data", Base64.encodeToString(bytes, Base64.NO_WRAP))
        o.put("name", displayName(uri))
        invoke.resolve(o)
      } catch (e: Exception) {
        invoke.reject("read failed: ${e.message}")
      }
    }
  }

  @Command
  fun writeUri(invoke: Invoke) {
    val a = invoke.parseArgs(WriteUriArgs::class.java)
    io.execute {
      try {
        val bytes = Base64.decode(a.data, Base64.DEFAULT)
        // "wt" = truncate: a shorter file must not keep the old tail.
        activity.contentResolver.openOutputStream(Uri.parse(a.uri), "wt")?.use { it.write(bytes) }
          ?: throw IOException("cannot open ${a.uri}")
        invoke.resolve(JSObject())
      } catch (e: Exception) {
        invoke.reject("write failed: ${e.message}")
      }
    }
  }

  @Command
  fun uriName(invoke: Invoke) {
    val a = invoke.parseArgs(UriArgs::class.java)
    val o = JSObject()
    o.put("name", displayName(Uri.parse(a.uri)))
    invoke.resolve(o)
  }

  // ---------------------------------------------------------------- permissions

  private val btAlias get() = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) "bluetooth" else "bluetoothLegacy"

  private fun btAllowed(): Boolean =
    if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S)
      has(Manifest.permission.BLUETOOTH_CONNECT) && has(Manifest.permission.BLUETOOTH_SCAN)
    else true // classic needs nothing at runtime; BLE scan checks location separately

  private fun bleScanAllowed(): Boolean =
    if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) has(Manifest.permission.BLUETOOTH_SCAN)
    else has(Manifest.permission.ACCESS_FINE_LOCATION)

  private fun has(p: String) = ContextCompat.checkSelfPermission(activity, p) == PackageManager.PERMISSION_GRANTED

  @Command
  fun requestBluetooth(invoke: Invoke) {
    if (btAllowed() && bleScanAllowed()) {
      invoke.resolve(JSObject().apply { put("granted", true) })
      return
    }
    requestPermissionForAlias(btAlias, invoke, "btPermissionResult")
  }

  @PermissionCallback
  private fun btPermissionResult(invoke: Invoke) {
    invoke.resolve(JSObject().apply { put("granted", getPermissionState(btAlias) == PermissionState.GRANTED) })
  }

  // ---------------------------------------------------------------- port listing

  private val usb get() = activity.getSystemService(Context.USB_SERVICE) as UsbManager
  private val bt: BluetoothAdapter? get() = (activity.getSystemService(Context.BLUETOOTH_SERVICE) as BluetoothManager?)?.adapter

  @SuppressLint("MissingPermission")
  @Command
  fun listPorts(invoke: Invoke) {
    val list = JSArray()
    for (d in UsbSerialProber.getDefaultProber().findAllDrivers(usb)) {
      val dev = d.device
      val o = JSObject()
      o.put("name", "usb:" + dev.deviceName)
      o.put("label", dev.productName ?: dev.deviceName)
      o.put("kind", "usb")
      o.put("vid", dev.vendorId)
      list.put(o)
    }
    val adapter = bt
    val allowed = btAllowed()
    val on = adapter?.isEnabled == true
    if (adapter != null && on && allowed) {
      try {
        // Every paired device is listed (a remote like the Skydroid T10 is itself an Android
        // device and may be classed as phone/computer); `likely` only decides auto-connect.
        for (dev in adapter.bondedDevices ?: emptySet()) {
          val le = dev.type == BluetoothDevice.DEVICE_TYPE_LE
          val o = JSObject()
          o.put("name", (if (le) "ble:" else "bt:") + dev.address)
          o.put("label", dev.name ?: dev.address)
          o.put("kind", if (le) "ble" else "bt")
          o.put("likely", if (le) looksLikeTelemetry(dev.name ?: "", emptyList()) else maybeSerial(dev) || looksLikeTelemetry(dev.name ?: "", emptyList()))
          list.put(o)
        }
      } catch (_: SecurityException) {}
      for ((mac, o) in bleSeen) if (!seen(list, "ble:$mac")) list.put(o)
    }
    val res = JSObject()
    res.put("ports", list)
    res.put("bluetoothAllowed", allowed)
    res.put("bluetoothOn", on)
    invoke.resolve(res)
  }

  private fun seen(list: JSArray, name: String): Boolean {
    for (i in 0 until list.length()) if (list.getJSONObject(i).optString("name") == name) return true
    return false
  }

  /** Paired devices that could be a serial bridge: skip headphones, phones, PCs, keyboards, watches. */
  @SuppressLint("MissingPermission")
  private fun maybeSerial(dev: BluetoothDevice): Boolean {
    if (dev.type == BluetoothDevice.DEVICE_TYPE_LE) return false // BLE-only: use the BLE path
    val major = dev.bluetoothClass?.majorDeviceClass ?: return true
    return major !in setOf(
      BluetoothClass.Device.Major.AUDIO_VIDEO, BluetoothClass.Device.Major.PHONE,
      BluetoothClass.Device.Major.COMPUTER, BluetoothClass.Device.Major.PERIPHERAL,
      BluetoothClass.Device.Major.WEARABLE, BluetoothClass.Device.Major.HEALTH,
      BluetoothClass.Device.Major.IMAGING,
    )
  }

  // ---------------------------------------------------------------- BLE scan

  @SuppressLint("MissingPermission")
  @Command
  fun bleScan(invoke: Invoke) {
    val a = invoke.parseArgs(ScanArgs::class.java)
    val scanner = bt?.takeIf { it.isEnabled }?.bluetoothLeScanner
    if (scanner == null) { invoke.reject("Bluetooth is off"); return }
    if (!bleScanAllowed()) { invoke.reject("Bluetooth permission not granted"); return }
    val found = ConcurrentHashMap<String, JSObject>()
    val cb = object : ScanCallback() {
      override fun onScanResult(callbackType: Int, r: ScanResult) {
        val name = r.scanRecord?.deviceName ?: try { r.device.name } catch (_: SecurityException) { null } ?: return
        val uuids = r.scanRecord?.serviceUuids?.map { it.uuid } ?: emptyList()
        val o = JSObject()
        o.put("name", "ble:" + r.device.address)
        o.put("label", name)
        o.put("kind", "ble")
        o.put("rssi", r.rssi)
        o.put("likely", looksLikeTelemetry(name, uuids))
        found[r.device.address] = o
      }
    }
    try {
      scanner.startScan(null, ScanSettings.Builder().setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY).build(), cb)
    } catch (e: SecurityException) { invoke.reject("Bluetooth permission not granted"); return }
    main.postDelayed({
      try { scanner.stopScan(cb) } catch (_: Exception) {}
      bleSeen.putAll(found)
      val arr = JSArray()
      found.values.sortedWith(compareBy({ !it.optBoolean("likely") }, { -it.optInt("rssi", -127) })).forEach { arr.put(it) }
      invoke.resolve(JSObject().apply { put("devices", arr) })
    }, a.ms.coerceIn(500, 20000))
  }

  // ---------------------------------------------------------------- open / write / close

  @Command
  fun portOpen(invoke: Invoke) {
    val a = invoke.parseArgs(OpenArgs::class.java)
    val ch = a.onData ?: run { invoke.reject("missing data channel"); return }
    val done = { p: Port ->
      val id = nextId.getAndIncrement()
      ports[id] = p
      invoke.resolve(JSObject().apply { put("id", id) })
    }
    when {
      a.name.startsWith("usb:") -> openUsb(a.name.removePrefix("usb:"), a.baud, ch, done) { invoke.reject(it) }
      a.name.startsWith("bt:") -> io.execute {
        try { done(openSpp(a.name.removePrefix("bt:"), ch)) } catch (e: Exception) { invoke.reject("Bluetooth: ${e.message}") }
      }
      a.name.startsWith("ble:") -> openBle(a.name.removePrefix("ble:"), ch, done) { invoke.reject(it) }
      else -> invoke.reject("unknown port ${a.name}")
    }
  }

  @Command
  fun portWrite(invoke: Invoke) {
    val a = invoke.parseArgs(PortWriteArgs::class.java)
    val p = ports[a.id]
    if (p == null || p.closed) { invoke.reject("port closed"); return }
    val bytes = Base64.decode(a.data, Base64.DEFAULT)
    try {
      p.writer.execute {
        try { p.write(bytes) } catch (e: Exception) { p.close("write failed: ${e.message}"); ports.remove(a.id) }
      }
      invoke.resolve(JSObject())
    } catch (e: Exception) {
      invoke.reject("port closed")
    }
  }

  @Command
  fun portClose(invoke: Invoke) {
    val a = invoke.parseArgs(PortIdArgs::class.java)
    ports.remove(a.id)?.let { p -> io.execute { p.close() } }
    invoke.resolve(JSObject())
  }

  // ---------------------------------------------------------------- USB serial

  private fun openUsb(devName: String, baud: Int, ch: Channel, done: (Port) -> Unit, fail: (String) -> Unit) {
    val driver = UsbSerialProber.getDefaultProber().findAllDrivers(usb).firstOrNull { it.device.deviceName == devName }
      ?: return fail("USB device not found (unplugged?)")
    val go = {
      io.execute {
        try {
          val conn = usb.openDevice(driver.device) ?: throw IOException("cannot open USB device")
          val sp = driver.ports[0]
          sp.open(conn)
          sp.setParameters(baud, 8, UsbSerialPort.STOPBITS_1, UsbSerialPort.PARITY_NONE)
          try { sp.dtr = true; sp.rts = true } catch (_: Exception) {} // CDC stacks wait for DTR
          val port = object : Port(ch) {
            lateinit var ioMgr: SerialInputOutputManager
            override fun write(bytes: ByteArray) = sp.write(bytes, 1000)
            override fun closeInner() { ioMgr.stop(); sp.close() }
          }
          port.ioMgr = SerialInputOutputManager(sp, object : SerialInputOutputManager.Listener {
            override fun onNewData(data: ByteArray) = port.data(data)
            override fun onRunError(e: Exception) = port.close("USB: ${e.message}")
          })
          port.ioMgr.start()
          done(port)
        } catch (e: Exception) {
          fail("USB: ${e.message}")
        }
      }
    }
    if (usb.hasPermission(driver.device)) go() else requestUsbPermission(driver.device, go, fail)
  }

  private fun requestUsbPermission(dev: UsbDevice, granted: () -> Unit, fail: (String) -> Unit) {
    val action = activity.packageName + ".USB_PERMISSION"
    val receiver = object : BroadcastReceiver() {
      override fun onReceive(c: Context, i: Intent) {
        activity.unregisterReceiver(this)
        if (i.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)) granted()
        else fail("USB permission denied")
      }
    }
    ContextCompat.registerReceiver(activity, receiver, IntentFilter(action), ContextCompat.RECEIVER_NOT_EXPORTED)
    // Explicit (package-scoped) intent: required for a mutable PendingIntent on Android 14+.
    val intent = Intent(action).setPackage(activity.packageName)
    val flags = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) PendingIntent.FLAG_MUTABLE else 0
    usb.requestPermission(dev, PendingIntent.getBroadcast(activity, 0, intent, flags))
  }

  // ---------------------------------------------------------------- Bluetooth Classic (SPP)

  @SuppressLint("MissingPermission")
  private fun openSpp(mac: String, ch: Channel): Port {
    val adapter = bt?.takeIf { it.isEnabled } ?: throw IOException("Bluetooth is off")
    if (!btAllowed()) throw IOException("Bluetooth permission not granted")
    val dev = adapter.getRemoteDevice(mac)
    adapter.cancelDiscovery() // discovery slows RFCOMM connects a lot
    val sock: BluetoothSocket = try {
      dev.createRfcommSocketToServiceRecord(SPP).also { it.connect() }
    } catch (e: IOException) {
      // Some cheap modules don't publish SDP records: connect to channel 1 directly.
      @Suppress("UNCHECKED_CAST")
      val m = dev.javaClass.getMethod("createRfcommSocket", Int::class.javaPrimitiveType)
      (m.invoke(dev, 1) as BluetoothSocket).also { it.connect() }
    }
    val input = sock.inputStream
    val output = sock.outputStream
    val port = object : Port(ch) {
      override fun write(bytes: ByteArray) = output.write(bytes)
      override fun closeInner() = sock.close()
    }
    Thread({
      val buf = ByteArray(4096)
      try {
        while (!port.closed) {
          val n = input.read(buf)
          if (n < 0) break
          port.data(buf, n)
        }
        port.close("Bluetooth link closed")
      } catch (e: IOException) {
        port.close("Bluetooth: ${e.message}")
      }
    }, "gcs-spp-$mac").start()
    return port
  }

  // ---------------------------------------------------------------- BLE UART

  @SuppressLint("MissingPermission")
  private fun openBle(mac: String, ch: Channel, done: (Port) -> Unit, fail: (String) -> Unit) {
    val adapter = bt?.takeIf { it.isEnabled } ?: return fail("Bluetooth is off")
    if (!btAllowed()) return fail("Bluetooth permission not granted")
    val dev = adapter.getRemoteDevice(mac)
    val writes = Semaphore(1)
    var rxChar: BluetoothGattCharacteristic? = null // we write here
    var mtuPayload = 20
    var opened = false
    lateinit var port: Port

    val cb = object : BluetoothGattCallback() {
      override fun onConnectionStateChange(g: BluetoothGatt, status: Int, state: Int) {
        if (state == BluetoothProfile.STATE_CONNECTED) {
          g.requestConnectionPriority(BluetoothGatt.CONNECTION_PRIORITY_HIGH)
          if (!g.requestMtu(247)) g.discoverServices()
        } else if (state == BluetoothProfile.STATE_DISCONNECTED) {
          g.close()
          if (opened) port.close("BLE disconnected") else fail("BLE connect failed (status $status)")
        }
      }

      override fun onMtuChanged(g: BluetoothGatt, mtu: Int, status: Int) {
        if (status == BluetoothGatt.GATT_SUCCESS) mtuPayload = mtu - 3
        g.discoverServices()
      }

      override fun onServicesDiscovered(g: BluetoothGatt, status: Int) {
        val pair = findUart(g)
        if (pair == null) {
          g.disconnect()
          if (!opened) fail("no UART service on this BLE device")
          return
        }
        val (tx, rx) = pair
        rxChar = rx
        g.setCharacteristicNotification(tx, true)
        val cccd = tx.getDescriptor(CCCD)
        if (cccd != null) {
          val v = if (tx.properties and BluetoothGattCharacteristic.PROPERTY_NOTIFY != 0)
            BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE else BluetoothGattDescriptor.ENABLE_INDICATION_VALUE
          if (Build.VERSION.SDK_INT >= 33) g.writeDescriptor(cccd, v)
          else @Suppress("DEPRECATION") run { cccd.value = v; g.writeDescriptor(cccd) }
        } else ready()
      }

      override fun onDescriptorWrite(g: BluetoothGatt, d: BluetoothGattDescriptor, status: Int) = ready()

      private fun ready() {
        if (opened) return
        opened = true
        done(port)
      }

      override fun onCharacteristicChanged(g: BluetoothGatt, c: BluetoothGattCharacteristic, value: ByteArray) {
        port.data(value)
      }

      @Deprecated("API < 33")
      override fun onCharacteristicChanged(g: BluetoothGatt, c: BluetoothGattCharacteristic) {
        @Suppress("DEPRECATION")
        if (Build.VERSION.SDK_INT < 33) c.value?.let { port.data(it) }
      }

      override fun onCharacteristicWrite(g: BluetoothGatt, c: BluetoothGattCharacteristic, status: Int) {
        writes.release()
      }
    }

    val gatt = dev.connectGatt(activity, false, cb, BluetoothDevice.TRANSPORT_LE)
      ?: return fail("BLE connect failed")
    port = object : Port(ch) {
      override fun write(bytes: ByteArray) {
        val c = rxChar ?: throw IOException("not connected")
        val type = if (c.properties and BluetoothGattCharacteristic.PROPERTY_WRITE_NO_RESPONSE != 0)
          BluetoothGattCharacteristic.WRITE_TYPE_NO_RESPONSE else BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT
        var off = 0
        while (off < bytes.size) {
          val chunk = bytes.copyOfRange(off, minOf(bytes.size, off + mtuPayload))
          // One GATT write in flight at a time (Android drops overlapping writes).
          if (!writes.tryAcquire(1, TimeUnit.SECONDS)) writes.drainPermits()
          val ok = if (Build.VERSION.SDK_INT >= 33) gatt.writeCharacteristic(c, chunk, type) == BluetoothGatt.GATT_SUCCESS
          else @Suppress("DEPRECATION") run { c.writeType = type; c.value = chunk; gatt.writeCharacteristic(c) }
          if (!ok) { writes.release(); throw IOException("BLE write rejected") }
          off += chunk.size
        }
      }
      override fun closeInner() { gatt.disconnect() }
    }
    // Give up if services never show up.
    main.postDelayed({ if (!opened) { gatt.disconnect(); gatt.close(); fail("BLE connect timed out") } }, 15000)
  }

  /** (notify characteristic, write characteristic) of a known BLE-UART profile, else a best guess. */
  private fun findUart(g: BluetoothGatt): Pair<BluetoothGattCharacteristic, BluetoothGattCharacteristic>? {
    for ((svc, tx, rx) in PROFILES) {
      val s = g.getService(svc) ?: continue
      val t = s.getCharacteristic(tx) ?: continue
      val r = s.getCharacteristic(rx) ?: continue
      return t to r
    }
    // Unknown vendor service: first one with both a notify and a write characteristic.
    for (s in g.services) {
      if (s.uuid in STANDARD) continue
      val t = s.characteristics.firstOrNull { it.properties and (BluetoothGattCharacteristic.PROPERTY_NOTIFY or BluetoothGattCharacteristic.PROPERTY_INDICATE) != 0 }
      val r = s.characteristics.firstOrNull { it.properties and (BluetoothGattCharacteristic.PROPERTY_WRITE or BluetoothGattCharacteristic.PROPERTY_WRITE_NO_RESPONSE) != 0 }
      if (t != null && r != null) return t to r
    }
    return null
  }

  companion object {
    val SPP: UUID = UUID.fromString("00001101-0000-1000-8000-00805F9B34FB")
    val CCCD: UUID = UUID.fromString("00002902-0000-1000-8000-00805f9b34fb")
    private fun u16(x: Int) = UUID.fromString(String.format("0000%04x-0000-1000-8000-00805f9b34fb", x))

    /** Same table as gcs-core `transport/ble.rs`: (service, notify/TX, write/RX). */
    val PROFILES = listOf(
      Triple(UUID.fromString("6E400001-B5A3-F393-E0A9-E50E24DCCA9E"), UUID.fromString("6E400003-B5A3-F393-E0A9-E50E24DCCA9E"), UUID.fromString("6E400002-B5A3-F393-E0A9-E50E24DCCA9E")),
      Triple(u16(0xFFE0), u16(0xFFE1), u16(0xFFE1)),
      Triple(UUID.fromString("49535343-FE7D-4AE5-8FA9-9FAFD205E455"), UUID.fromString("49535343-1E4D-4BD9-BA61-23C647249616"), UUID.fromString("49535343-8841-43F4-A8D4-ECBE34729BB3")),
    )
    val STANDARD = setOf(0x1800, 0x1801, 0x180A, 0x180F, 0xFE59, 0x1812).map { u16(it) }.toSet()

    fun looksLikeTelemetry(name: String, services: List<UUID>): Boolean {
      if (services.any { s -> PROFILES.any { it.first == s } }) return true
      val n = name.lowercase()
      return listOf("mlrs", "elrs", "expresslrs", "mavlink", "mav", "hm-10", "hm10", "hc-08", "jdy", "esp32", "drone", "telem", "uart", "ble-serial", "skydroid")
        .any { n.contains(it) }
    }
  }
}
