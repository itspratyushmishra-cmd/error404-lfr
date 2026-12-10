package com.error404.companion

import android.annotation.SuppressLint
import android.content.ComponentName
import android.content.Context
import android.content.Intent
import android.net.wifi.WifiManager
import android.os.Build
import android.os.Handler
import android.os.Looper
import android.provider.Settings
import java.net.Inet4Address
import java.net.NetworkInterface

object HotspotHelper {
    fun getHotspotIpAddress(): String {
        val preferred = listOf("ap0", "swlan0", "wlan1", "wlan2", "softap0", "wlan0")
        val found = mutableMapOf<String, String>()
        try {
            for (iface in NetworkInterface.getNetworkInterfaces()) {
                if (!iface.isUp || iface.isLoopback) continue
                for (addr in iface.inetAddresses) {
                    if (addr is Inet4Address && !addr.isLoopbackAddress) {
                        found[iface.name.lowercase()] = addr.hostAddress ?: continue
                    }
                }
            }
            for (p in preferred) {
                found[p]?.let { return it }
            }
            return found.values.firstOrNull() ?: "192.168.43.1"
        } catch (_: Exception) {
            return "192.168.43.1"
        }
    }

    fun openSystemHotspotSettings(context: Context) {
        try {
            val intent = Intent(Intent.ACTION_MAIN, null).apply {
                addCategory(Intent.CATEGORY_LAUNCHER)
                component = ComponentName("com.android.settings", "com.android.settings.TetherSettings")
                flags = Intent.FLAG_ACTIVITY_NEW_TASK
            }
            context.startActivity(intent)
        } catch (_: Exception) {
            val fallback = Intent(Settings.ACTION_WIRELESS_SETTINGS).apply {
                flags = Intent.FLAG_ACTIVITY_NEW_TASK
            }
            context.startActivity(fallback)
        }
    }

    @SuppressLint("MissingPermission")
    fun startLocalOnlyHotspot(
        context: Context,
        onStarted: (WifiManager.LocalOnlyHotspotReservation, String, String, String) -> Unit,
        onFailed: (String) -> Unit
    ) {
        val wm = context.applicationContext.getSystemService(Context.WIFI_SERVICE) as WifiManager
        try {
            wm.startLocalOnlyHotspot(object : WifiManager.LocalOnlyHotspotCallback() {
                override fun onStarted(reservation: WifiManager.LocalOnlyHotspotReservation) {
                    val ssid = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
                        reservation.softApConfiguration.ssid ?: "Error404_AP"
                    } else {
                        @Suppress("DEPRECATION")
                        reservation.wifiConfiguration?.SSID ?: "Error404_AP"
                    }
                    val pass = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
                        reservation.softApConfiguration.passphrase ?: ""
                    } else {
                        @Suppress("DEPRECATION")
                        reservation.wifiConfiguration?.preSharedKey ?: ""
                    }
                    onStarted(reservation, ssid, pass, getHotspotIpAddress())
                }

                override fun onFailed(reason: Int) {
                    onFailed("LocalOnlyHotspot failed (code=$reason). Use System Hotspot Settings for a fixed SSID.")
                }
            }, Handler(Looper.getMainLooper()))
        } catch (e: Exception) {
            onFailed("Hotspot permission/error: ${e.message}")
        }
    }
}
