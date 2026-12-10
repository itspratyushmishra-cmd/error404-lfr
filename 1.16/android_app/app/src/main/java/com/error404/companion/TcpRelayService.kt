package com.error404.companion

import android.app.*
import android.content.Intent
import android.net.wifi.WifiManager
import android.os.Build
import android.os.IBinder
import androidx.core.app.NotificationCompat
import okhttp3.*
import okhttp3.MediaType.Companion.toMediaType
import okhttp3.RequestBody.Companion.toRequestBody
import org.json.JSONArray
import org.json.JSONObject
import java.io.BufferedReader
import java.io.InputStreamReader
import java.net.ServerSocket
import java.net.Socket
import java.net.URLEncoder
import java.util.concurrent.LinkedBlockingQueue
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean

class TcpRelayService : Service() {
    companion object {
        const val CH_ID = "e404_tcp_relay"
        const val ACTION_START = "START"
        const val ACTION_STOP_TCP = "STOP_TCP"
        const val ACTION_START_TCP = "START_TCP"
        const val ACTION_START_HOTSPOT = "START_HOTSPOT"
        const val ACTION_STOP_HOTSPOT = "STOP_HOTSPOT"
        const val EXTRA_URL = "backend_url"

        @Volatile var backendUrl: String = "http://192.168.43.100:5000"
        @Volatile var tcpRunning: Boolean = false
        @Volatile var espConnected: Boolean = false
        @Volatile var espIp: String = ""
        @Volatile var hotspotSsid: String = ""
        @Volatile var hotspotPass: String = ""
        @Volatile var hotspotIp: String = ""
        @Volatile var linesSent: Int = 0
        val logs = mutableListOf<String>()
        var onStateChange: (() -> Unit)? = null

        fun addLog(m: String) {
            synchronized(logs) {
                logs.add(m)
                if (logs.size > 150) logs.removeAt(0)
            }
            onStateChange?.invoke()
        }
    }

    private val running = AtomicBoolean(true)
    private val http = OkHttpClient.Builder().readTimeout(0, TimeUnit.MILLISECONDS).build()
    private val shortHttp = OkHttpClient.Builder().callTimeout(8, TimeUnit.SECONDS).build()
    private val jsonType = "application/json; charset=utf-8".toMediaType()
    private val deviceId by lazy { "android_${Build.MODEL.replace(" ", "_")}_${Build.ID}" }
    private val deviceName by lazy { "${Build.MANUFACTURER} ${Build.MODEL}" }

    @Volatile private var serverSocket: ServerSocket? = null
    @Volatile private var espSocket: Socket? = null
    private var hotspotRes: WifiManager.LocalOnlyHotspotReservation? = null
    private val txQueue = LinkedBlockingQueue<String>(4000)

    override fun onBind(intent: Intent?): IBinder? = null

    override fun onCreate() {
        super.onCreate()
        createChannel()
        startForeground(101, buildNotif("Ready (TCP Relay Standby)"))
        Thread { telemetryFlusherLoop() }.start()
        Thread { heartbeatLoop() }.start()
        Thread { sseCommandLoop() }.start()
    }

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
        intent?.getStringExtra(EXTRA_URL)?.let { if (it.isNotBlank()) backendUrl = it.trimEnd('/') }
        when (intent?.action) {
            ACTION_START_TCP -> startTcpListener()
            ACTION_STOP_TCP -> stopTcpListener()
            ACTION_START_HOTSPOT -> startInAppHotspot()
            ACTION_STOP_HOTSPOT -> stopInAppHotspot()
        }
        return START_STICKY
    }

    private fun startInAppHotspot() {
        HotspotHelper.startLocalOnlyHotspot(
            this,
            onStarted = { res, ssid, pass, ip ->
                hotspotRes = res
                hotspotSsid = ssid; hotspotPass = pass; hotspotIp = ip
                addLog("Hotspot ON: SSID=$ssid PASS=$pass IP=$ip:65432")
            },
            onFailed = { err -> addLog(err) }
        )
    }

    private fun stopInAppHotspot() {
        hotspotRes?.close(); hotspotRes = null
        hotspotSsid = ""; hotspotPass = ""; hotspotIp = ""
        addLog("In-App Hotspot stopped")
    }

    private fun startTcpListener() {
        if (tcpRunning) return
        tcpRunning = true
        hotspotIp = HotspotHelper.getHotspotIpAddress()
        addLog("Starting TCP Server on $hotspotIp:65432...")
        updateNotif("TCP ON ($hotspotIp:65432)")
        Thread {
            try {
                val ss = ServerSocket(65432)
                ss.reuseAddress = true
                serverSocket = ss
                while (tcpRunning && running.get()) {
                    val client = ss.accept()
                    client.tcpNoDelay = true
                    Thread { handleEsp(client) }.start()
                }
            } catch (e: Exception) {
                if (tcpRunning) addLog("TCP listener stopped: ${e.message}")
            } finally {
                tcpRunning = false
                onStateChange?.invoke()
            }
        }.start()
    }

    private fun stopTcpListener() {
        tcpRunning = false
        try { serverSocket?.close() } catch (_: Exception) {}
        try { espSocket?.close() } catch (_: Exception) {}
        serverSocket = null; espSocket = null
        espConnected = false; espIp = ""
        updateNotif("TCP OFF")
        addLog("TCP Server stopped")
    }

    private fun handleEsp(sock: Socket) {
        try { espSocket?.close() } catch (_: Exception) {}
        espSocket = sock
        val ip = sock.inetAddress.hostAddress ?: "esp"
        espConnected = true; espIp = ip
        addLog("ESP connected from $ip")
        postJson("$backendUrl/api/companion/esp_event", JSONObject().apply {
            put("device_id", deviceId); put("device_name", deviceName); put("platform", "android")
            put("connected", true); put("esp_ip", ip)
        })
        try {
            val reader = BufferedReader(InputStreamReader(sock.getInputStream()))
            while (tcpRunning && running.get()) {
                val line = reader.readLine() ?: break
                if (line.isNotBlank()) txQueue.offer(line)
            }
        } catch (_: Exception) {
        } finally {
            try { sock.close() } catch (_: Exception) {}
            if (espSocket == sock) espSocket = null
            espConnected = false; espIp = ""
            addLog("ESP disconnected ($ip)")
            postJson("$backendUrl/api/companion/esp_event", JSONObject().apply {
                put("device_id", deviceId); put("device_name", deviceName); put("platform", "android")
                put("connected", false); put("esp_ip", "")
            })
        }
    }

    private fun sendToEsp(packet: String) {
        val s = espSocket ?: return
        try {
            val data = if (packet.endsWith("
")) packet else "$packet
"
            s.getOutputStream().write(data.toByteArray(Charsets.UTF_8))
            s.getOutputStream().flush()
            addLog("[TX->ESP] ${packet.trim()}")
        } catch (e: Exception) {
            addLog("TX->ESP failed: ${e.message}")
        }
    }

    private fun telemetryFlusherLoop() {
        while (running.get()) {
            val first = txQueue.poll(60, TimeUnit.MILLISECONDS) ?: continue
            val batch = JSONArray().put(first)
            val deadline = System.currentTimeMillis() + 35
            while (batch.length() < 40 && System.currentTimeMillis() < deadline) {
                val nxt = txQueue.poll() ?: break
                batch.put(nxt)
            }
            val ok = postJson("$backendUrl/api/companion/telemetry", JSONObject().apply {
                put("device_id", deviceId); put("lines", batch)
            })
            if (ok != null) linesSent += batch.length()
        }
    }

    private fun handleCommand(cmd: JSONObject) {
        when (cmd.optString("type")) {
            "tx_cfg" -> sendToEsp(cmd.optString("packet"))
            "tcp_control" -> if (cmd.optString("action") == "start") startTcpListener() else stopTcpListener()
            "sync_state" -> if (cmd.optBoolean("tcp_should_run")) startTcpListener()
            "upload_firmware" -> Thread {
                val jobId = cmd.optString("job_id")
                val hex = cmd.optString("hex")
                stopTcpListener()
                val (ok, msg) = UsbFlasherManager.flashHexFromBackend(this, backendUrl, hex) { logLine ->
                    addLog("[OTG] $logLine")
                    postJson("$backendUrl/api/companion/upload_progress", JSONObject().apply {
                        put("job_id", jobId); put("message", logLine)
                    })
                }
                postJson("$backendUrl/api/companion/upload_result", JSONObject().apply {
                    put("job_id", jobId); put("ok", ok); put("port", "USB-OTG"); put("output", msg)
                })
            }.start()
        }
    }

    private fun heartbeatLoop() {
        while (running.get()) {
            val res = postJson("$backendUrl/api/companion/heartbeat", JSONObject().apply {
                put("device_id", deviceId); put("device_name", deviceName); put("platform", "android")
                put("tcp_running", tcpRunning); put("esp_connected", espConnected); put("esp_ip", espIp)
                put("hotspot_active", hotspotRes != null); put("hotspot_ip", HotspotHelper.getHotspotIpAddress())
                put("can_upload", true)
                put("arduino_ports", JSONArray(UsbFlasherManager.listPortNames(this@TcpRelayService)))
            })
            val cmds = res?.optJSONArray("commands")
            if (cmds != null) for (i in 0 until cmds.length()) handleCommand(cmds.getJSONObject(i))
            Thread.sleep(3000)
        }
    }

    private fun sseCommandLoop() {
        while (running.get()) {
            try {
                val encId = URLEncoder.encode(deviceId, "UTF-8")
                val encName = URLEncoder.encode(deviceName, "UTF-8")
                val url = "$backendUrl/api/companion/commands/stream?device_id=$encId&device_name=$encName&platform=android"
                val req = Request.Builder().url(url).header("Accept", "text/event-stream").build()
                http.newCall(req).execute().use { resp ->
                    val reader = BufferedReader(InputStreamReader(resp.body!!.byteStream()))
                    while (running.get()) {
                        val line = reader.readLine() ?: break
                        if (line.startsWith("data:")) handleCommand(JSONObject(line.substring(5).trim()))
                    }
                }
            } catch (_: Exception) { Thread.sleep(2000) }
        }
    }

    private fun postJson(url: String, obj: JSONObject): JSONObject? = try {
        val req = Request.Builder().url(url).post(obj.toString().toRequestBody(jsonType)).build()
        shortHttp.newCall(req).execute().use { resp -> JSONObject(resp.body?.string() ?: "{}") }
    } catch (_: Exception) { null }

    private fun createChannel() {
        val ch = NotificationChannel(CH_ID, "Error 404 TCP Relay", NotificationManager.IMPORTANCE_LOW)
        getSystemService(NotificationManager::class.java).createNotificationChannel(ch)
    }

    private fun buildNotif(text: String): Notification =
        NotificationCompat.Builder(this, CH_ID)
            .setContentTitle("Error 404 Companion")
            .setContentText(text)
            .setSmallIcon(R.mipmap.ic_launcher)
            .build()

    private fun updateNotif(text: String) {
        getSystemService(NotificationManager::class.java).notify(101, buildNotif(text))
    }

    override fun onDestroy() {
        running.set(false)
        stopTcpListener()
        stopInAppHotspot()
        super.onDestroy()
    }
}
