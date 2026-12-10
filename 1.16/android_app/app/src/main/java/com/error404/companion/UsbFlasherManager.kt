package com.error404.companion

import android.app.PendingIntent
import android.content.Context
import android.content.Intent
import android.hardware.usb.UsbManager
import android.os.Build
import com.hoho.android.usbserial.driver.UsbSerialProber
import okhttp3.OkHttpClient
import okhttp3.Request
import org.json.JSONObject
import java.util.concurrent.TimeUnit

object UsbFlasherManager {
    const val ACTION_USB_PERMISSION = "com.error404.companion.USB_PERMISSION"
    private val http = OkHttpClient.Builder().readTimeout(150, TimeUnit.SECONDS).build()

    fun listPortNames(context: Context): List<String> {
        val mgr = context.getSystemService(Context.USB_SERVICE) as UsbManager
        return UsbSerialProber.getDefaultProber().findAllDrivers(mgr).map { d ->
            "${d.device.deviceName} (${d.device.productName ?: "USB-Serial"})"
        }
    }

    fun flashHexFromBackend(
        context: Context,
        backendUrl: String,
        hexOverride: String? = null,
        onLog: (String) -> Unit
    ): Pair<Boolean, String> {
        val mgr = context.getSystemService(Context.USB_SERVICE) as UsbManager
        val drivers = UsbSerialProber.getDefaultProber().findAllDrivers(mgr)
        if (drivers.isEmpty()) return false to "No USB-Serial Arduino Mega detected via OTG."

        val driver = drivers[0]
        if (!mgr.hasPermission(driver.device)) {
            val flags = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) PendingIntent.FLAG_MUTABLE else 0
            val pi = PendingIntent.getBroadcast(context, 0, Intent(ACTION_USB_PERMISSION), flags)
            mgr.requestPermission(driver.device, pi)
            return false to "Requested USB OTG permission — tap Allow and retry Flash."
        }

        val hexText = if (!hexOverride.isNullOrBlank()) {
            hexOverride
        } else {
            onLog("Requesting compiled .hex from backend (${backendUrl}/api/ino/hex)...")
            val req = Request.Builder().url("${backendUrl.trimEnd('/')}/api/ino/hex").get().build()
            val body = http.newCall(req).execute().use { resp ->
                val txt = resp.body?.string() ?: "{}"
                if (!resp.isSuccessful) return false to "Backend compile error: $txt"
                JSONObject(txt)
            }
            if (!body.optBoolean("ok", false)) return false to body.optString("error", "Hex compile failed")
            body.optString("hex", "")
        }

        val conn = mgr.openDevice(driver.device) ?: return false to "Could not open USB OTG device."
        val port = driver.ports[0]
        return try {
            port.open(conn)
            Stk500v2Flasher(port).flashHex(hexText, onLog)
        } finally {
            try { port.close() } catch (_: Exception) {}
        }
    }
}
