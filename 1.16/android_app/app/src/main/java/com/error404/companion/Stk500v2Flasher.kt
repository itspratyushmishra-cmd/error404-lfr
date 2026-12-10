package com.error404.companion

import com.hoho.android.usbserial.driver.UsbSerialPort
import java.io.ByteArrayOutputStream

class Stk500v2Flasher(private val port: UsbSerialPort) {
    private var seq = 1

    companion object {
        private const val MSG_START = 0x1B
        private const val TOKEN = 0x0E
        private const val CMD_SIGN_ON = 0x01
        private const val CMD_LOAD_ADDRESS = 0x06
        private const val CMD_LEAVE_PROGMODE_ISP = 0x11
        private const val CMD_PROGRAM_FLASH_ISP = 0x13
        private const val STATUS_OK = 0x00
        private const val PAGE_SIZE = 256
    }

    private fun parseHex(hexText: String): Map<Int, Int> {
        val mem = HashMap<Int, Int>()
        var upper = 0
        for (raw in hexText.lineSequence()) {
            val line = raw.trim()
            if (!line.startsWith(":") || line.length < 11) continue
            val count = line.substring(1, 3).toInt(16)
            val addr16 = line.substring(3, 7).toInt(16)
            val type = line.substring(7, 9).toInt(16)
            val data = line.substring(9, 9 + count * 2)
            when (type) {
                0x00 -> {
                    val base = upper + addr16
                    for (i in 0 until count) {
                        mem[base + i] = data.substring(i * 2, i * 2 + 2).toInt(16)
                    }
                }
                0x01 -> break
                0x02 -> upper = data.substring(0, 4).toInt(16) shl 4
                0x04 -> upper = data.substring(0, 4).toInt(16) shl 16
            }
        }
        return mem
    }

    private fun buildFrame(body: ByteArray): Pair<Int, ByteArray> {
        val curSeq = seq and 0xFF
        seq = (seq + 1) and 0xFF
        if (seq == 0) seq = 1
        val out = ByteArray(body.size + 6)
        out[0] = MSG_START.toByte()
        out[1] = curSeq.toByte()
        out[2] = ((body.size shr 8) and 0xFF).toByte()
        out[3] = (body.size and 0xFF).toByte()
        out[4] = TOKEN.toByte()
        System.arraycopy(body, 0, out, 5, body.size)
        var chk = 0
        for (i in 0 until out.size - 1) chk = chk xor (out[i].toInt() and 0xFF)
        out[out.size - 1] = chk.toByte()
        return curSeq to out
    }

    private fun readExact(n: Int, timeoutMs: Long = 2500): ByteArray {
        val buf = ByteArrayOutputStream(n)
        val tmp = ByteArray(n)
        val deadline = System.currentTimeMillis() + timeoutMs
        while (buf.size() < n) {
            if (System.currentTimeMillis() > deadline) throw RuntimeException("STK500v2 read timeout")
            val got = port.read(tmp, 200)
            if (got > 0) buf.write(tmp, 0, minOf(got, n - buf.size()))
        }
        return buf.toByteArray()
    }

    private fun exchange(body: ByteArray, timeoutMs: Long = 3000): ByteArray {
        val (expectedSeq, frame) = buildFrame(body)
        port.write(frame, 2000)
        val single = ByteArray(1)
        val deadline = System.currentTimeMillis() + timeoutMs
        while (true) {
            if (System.currentTimeMillis() > deadline) throw RuntimeException("STK500v2 sync timeout")
            val got = port.read(single, 150)
            if (got <= 0 || (single[0].toInt() and 0xFF) != MSG_START) continue
            val hdr = readExact(4, timeoutMs)
            val rxSeq = hdr[0].toInt() and 0xFF
            val sz = ((hdr[1].toInt() and 0xFF) shl 8) or (hdr[2].toInt() and 0xFF)
            if ((hdr[3].toInt() and 0xFF) != TOKEN) continue
            val payloadAndChk = readExact(sz + 1, timeoutMs)
            if (rxSeq != expectedSeq) continue
            return payloadAndChk.copyOfRange(0, sz)
        }
    }

    private fun resetMega() {
        port.dtr = true; port.rts = true; Thread.sleep(50)
        port.dtr = false; port.rts = false; Thread.sleep(80)
        port.dtr = true; port.rts = true; Thread.sleep(280)
        val drain = ByteArray(256)
        while (port.read(drain, 30) > 0) { /* flush */ }
    }

    fun flashHex(hexText: String, onLog: (String) -> Unit): Pair<Boolean, String> {
        val mem = parseHex(hexText)
        if (mem.isEmpty()) return false to "Empty Intel HEX"
        val maxAddr = mem.keys.maxOrNull() ?: 0
        val pages = mutableListOf<Pair<Int, ByteArray>>()
        var addr = 0
        while (addr <= maxAddr) {
            val page = ByteArray(PAGE_SIZE) { i -> (mem[addr + i] ?: 0xFF).toByte() }
            if (page.any { (it.toInt() and 0xFF) != 0xFF }) pages.add(addr to page)
            addr += PAGE_SIZE
        }

        port.setParameters(115200, 8, UsbSerialPort.STOPBITS_1, UsbSerialPort.PARITY_NONE)
        resetMega()

        var signed = false
        for (i in 0 until 4) {
            try {
                val r = exchange(byteArrayOf(CMD_SIGN_ON.toByte()), 1200)
                if (r.size >= 2 && (r[0].toInt() and 0xFF) == CMD_SIGN_ON && (r[1].toInt() and 0xFF) == STATUS_OK) {
                    signed = true; break
                }
            } catch (_: Exception) { resetMega() }
        }
        if (!signed) return false to "Mega bootloader did not respond to SIGN_ON"
        onLog("Bootloader synced! Writing ${pages.size} pages...")

        for ((idx, pair) in pages.withIndex()) {
            val (byteAddr, pageData) = pair
            val wordAddr = (byteAddr ushr 1) or 0x80000000.toInt()
            val load = byteArrayOf(
                CMD_LOAD_ADDRESS.toByte(),
                ((wordAddr ushr 24) and 0xFF).toByte(),
                ((wordAddr ushr 16) and 0xFF).toByte(),
                ((wordAddr ushr 8) and 0xFF).toByte(),
                (wordAddr and 0xFF).toByte()
            )
            val rl = exchange(load)
            if (rl.size < 2 || (rl[1].toInt() and 0xFF) != STATUS_OK) return false to "LOAD_ADDRESS failed"

            val prog = ByteArray(10 + PAGE_SIZE)
            prog[0] = CMD_PROGRAM_FLASH_ISP.toByte()
            prog[1] = ((PAGE_SIZE shr 8) and 0xFF).toByte()
            prog[2] = (PAGE_SIZE and 0xFF).toByte()
            prog[3] = 0xC1.toByte(); prog[4] = 0x0A; prog[5] = 0x40
            prog[6] = 0x4C; prog[7] = 0x20; prog[8] = 0x00; prog[9] = 0x00
            System.arraycopy(pageData, 0, prog, 10, PAGE_SIZE)
            val rp = exchange(prog, 4000)
            if (rp.size < 2 || (rp[1].toInt() and 0xFF) != STATUS_OK) return false to "PROGRAM_FLASH failed"

            if (idx == 0 || (idx + 1) % 16 == 0 || idx + 1 == pages.size) {
                onLog("Flashing ${((idx + 1) * 100) / pages.size}% (${idx + 1}/${pages.size})")
            }
        }
        try { exchange(byteArrayOf(CMD_LEAVE_PROGMODE_ISP.toByte(), 0x01, 0x01), 1500) } catch (_: Exception) {}
        return true to "Flashed ${mem.size} bytes over USB OTG!"
    }
}
