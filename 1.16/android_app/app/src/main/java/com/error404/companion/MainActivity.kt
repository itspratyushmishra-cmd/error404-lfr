package com.error404.companion

import android.Manifest
import android.annotation.SuppressLint
import android.app.DownloadManager
import android.content.Intent
import android.net.Uri
import android.os.Build
import android.os.Bundle
import android.os.Environment
import android.webkit.*
import android.widget.*
import androidx.activity.result.contract.ActivityResultContracts
import androidx.appcompat.app.AppCompatActivity
import androidx.core.app.ActivityCompat

class MainActivity : AppCompatActivity() {
    private lateinit var webView: WebView
    private lateinit var urlInput: EditText
    private lateinit var statusText: TextView
    private lateinit var logText: TextView
    private var fileCallback: ValueCallback<Array<Uri>>? = null

    private val filePicker = registerForActivityResult(ActivityResultContracts.GetContent()) { uri ->
        fileCallback?.onReceiveValue(if (uri != null) arrayOf(uri) else null)
        fileCallback = null
    }

    @SuppressLint("SetJavaScriptEnabled")
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        val perms = mutableListOf(Manifest.permission.CAMERA, Manifest.permission.ACCESS_FINE_LOCATION)
        if (Build.VERSION.SDK_INT >= 33) {
            perms.add(Manifest.permission.POST_NOTIFICATIONS)
            perms.add(Manifest.permission.NEARBY_WIFI_DEVICES)
        }
        ActivityCompat.requestPermissions(this, perms.toTypedArray(), 10)

        val prefs = getSharedPreferences("e404", MODE_PRIVATE)
        val savedUrl = prefs.getString("url", "http://192.168.43.100:5000")!!

        val root = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setBackgroundColor(0xFF0D1117.toInt()) }
        val topBar = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL; setPadding(12, 12, 12, 8) }
        urlInput = EditText(this).apply {
            setText(savedUrl); setTextColor(0xFFE6EDF3.toInt()); layoutParams = LinearLayout.LayoutParams(0, -2, 1f)
        }
        val btnGo = Button(this).apply { text = "Load" }
        val btnCtrl = Button(this).apply { text = "Hotspot / TCP / OTG" }
        topBar.addView(urlInput); topBar.addView(btnGo); topBar.addView(btnCtrl)

        val ctrlPanel = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(16, 8, 16, 8)
            visibility = android.view.View.GONE
        }
        statusText = TextView(this).apply { setTextColor(0xFF39C5CF.toInt()); textSize = 13f }
        val row1 = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        val btnSysHotspot = Button(this).apply { text = "System Hotspot" }
        val btnAppHotspot = Button(this).apply { text = "In-App Hotspot" }
        val btnTcpToggle = Button(this).apply { text = "Start TCP :65432" }
        val btnOtgFlash = Button(this).apply { text = "Flash Mega (OTG)" }
        row1.addView(btnSysHotspot); row1.addView(btnAppHotspot)
        val row2 = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        row2.addView(btnTcpToggle); row2.addView(btnOtgFlash)
        logText = TextView(this).apply { setTextColor(0xFF8B949E.toInt()); textSize = 11f; maxLines = 8 }
        ctrlPanel.addView(statusText); ctrlPanel.addView(row1); ctrlPanel.addView(row2); ctrlPanel.addView(logText)

        webView = WebView(this).apply {
            layoutParams = LinearLayout.LayoutParams(-1, 0, 1f)
            settings.javaScriptEnabled = true
            settings.domStorageEnabled = true
            settings.mediaPlaybackRequiresUserGesture = false
            webViewClient = WebViewClient()
            webChromeClient = object : WebChromeClient() {
                override fun onPermissionRequest(req: PermissionRequest) { req.grant(req.resources) }
                override fun onShowFileChooser(wv: WebView?, cb: ValueCallback<Array<Uri>>, p: FileChooserParams?): Boolean {
                    fileCallback = cb; filePicker.launch("*/*"); return true
                }
            }
            setDownloadListener { url, userAgent, contentDisposition, mimetype, _ ->
                try {
                    val fn = URLUtil.guessFileName(url, contentDisposition, mimetype)
                    val req = DownloadManager.Request(Uri.parse(url))
                        .setMimeType(mimetype)
                        .addRequestHeader("User-Agent", userAgent)
                        .setNotificationVisibility(DownloadManager.Request.VISIBILITY_VISIBLE_NOTIFY_COMPLETED)
                        .setDestinationInExternalPublicDir(Environment.DIRECTORY_DOWNLOADS, fn)
                    (getSystemService(DOWNLOAD_SERVICE) as DownloadManager).enqueue(req)
                    Toast.makeText(this@MainActivity, "Downloading $fn...", Toast.LENGTH_SHORT).show()
                } catch (_: Exception) {}
            }
        }
        root.addView(topBar); root.addView(ctrlPanel); root.addView(webView)
        setContentView(root)

        fun sendSvc(action: String) {
            val u = urlInput.text.toString().trim().trimEnd('/')
            prefs.edit().putString("url", u).apply()
            val i = Intent(this, TcpRelayService::class.java).apply {
                this.action = action
                putExtra(TcpRelayService.EXTRA_URL, u)
            }
            startForegroundService(i)
        }

        btnGo.setOnClickListener {
            val u = urlInput.text.toString().trim().trimEnd('/')
            prefs.edit().putString("url", u).apply()
            sendSvc(TcpRelayService.ACTION_START)
            webView.loadUrl(u)
        }
        btnCtrl.setOnClickListener {
            ctrlPanel.visibility = if (ctrlPanel.visibility == android.view.View.GONE) android.view.View.VISIBLE else android.view.View.GONE
        }
        btnSysHotspot.setOnClickListener { HotspotHelper.openSystemHotspotSettings(this) }
        btnAppHotspot.setOnClickListener { sendSvc(TcpRelayService.ACTION_START_HOTSPOT) }
        btnTcpToggle.setOnClickListener {
            sendSvc(if (TcpRelayService.tcpRunning) TcpRelayService.ACTION_STOP_TCP else TcpRelayService.ACTION_START_TCP)
        }
        btnOtgFlash.setOnClickListener {
            Thread {
                val u = urlInput.text.toString().trim().trimEnd('/')
                val (ok, msg) = UsbFlasherManager.flashHexFromBackend(this, u) { TcpRelayService.addLog("[OTG] $it") }
                TcpRelayService.addLog(if (ok) "SUCCESS: $msg" else "FAILED: $msg")
            }.start()
        }

        TcpRelayService.onStateChange = {
            runOnUiThread {
                val ip = HotspotHelper.getHotspotIpAddress()
                statusText.text = "Hotspot IP: $ip:65432 | TCP: ${if (TcpRelayService.tcpRunning) "ON" else "OFF"} | ESP: ${if (TcpRelayService.espConnected) TcpRelayService.espIp else "Waiting"} | Pkts: ${TcpRelayService.linesSent}"
                btnTcpToggle.text = if (TcpRelayService.tcpRunning) "Stop TCP" else "Start TCP :65432"
                synchronized(TcpRelayService.logs) { logText.text = TcpRelayService.logs.takeLast(8).joinToString("
") }
            }
        }

        sendSvc(TcpRelayService.ACTION_START)
        webView.loadUrl(savedUrl)
    }

    @Deprecated("Deprecated in Java")
    override fun onBackPressed() {
        if (webView.canGoBack()) webView.goBack() else super.onBackPressed()
    }
}
