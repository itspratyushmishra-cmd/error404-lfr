import time
import serial

MESSAGE_START = 0x1B
TOKEN = 0x0E
CMD_SIGN_ON = 0x01
CMD_LOAD_ADDRESS = 0x06
CMD_LEAVE_PROGMODE_ISP = 0x11
CMD_PROGRAM_FLASH_ISP = 0x13
STATUS_CMD_OK = 0x00
PAGE_SIZE = 256  # ATmega2560 flash page size in bytes


def parse_intel_hex(hex_text: str) -> dict[int, int]:
    """Parses Intel HEX into a {byte_address: byte_value} map."""
    mem: dict[int, int] = {}
    upper_addr = 0
    for raw in hex_text.splitlines():
        line = raw.strip()
        if not line or not line.startswith(":"):
            continue
        byte_count = int(line[1:3], 16)
        addr16 = int(line[3:7], 16)
        rec_type = int(line[7:9], 16)
        data_hex = line[9 : 9 + byte_count * 2]
        if rec_type == 0x00:
            base = upper_addr + addr16
            for i in range(byte_count):
                mem[base + i] = int(data_hex[i * 2 : i * 2 + 2], 16)
        elif rec_type == 0x01:
            break
        elif rec_type == 0x02:
            upper_addr = int(data_hex[:4], 16) << 4
        elif rec_type == 0x04:
            upper_addr = int(data_hex[:4], 16) << 16
    return mem


class Stk500v2Flasher:
    def __init__(self, port: str, baud: int = 115200):
        self.port = port
        self.baud = baud
        self.seq = 1
        self.ser: serial.Serial | None = None

    def _build_frame(self, body: bytes) -> bytes:
        seq = self.seq & 0xFF
        self.seq = (self.seq + 1) & 0xFF
        if self.seq == 0:
            self.seq = 1
        header = bytes([MESSAGE_START, seq, (len(body) >> 8) & 0xFF, len(body) & 0xFF, TOKEN])
        pkt = header + body
        chk = 0
        for b in pkt:
            chk ^= b
        return pkt + bytes([chk])

    def _read_exact(self, n: int, timeout_s: float = 2.5) -> bytes:
        assert self.ser is not None
        buf = bytearray()
        deadline = time.monotonic() + timeout_s
        while len(buf) < n:
            if time.monotonic() > deadline:
                raise TimeoutError(f"STK500v2 read timeout (got {len(buf)}/{n} bytes)")
            chunk = self.ser.read(n - len(buf))
            if chunk:
                buf.extend(chunk)
        return bytes(buf)

    def _exchange(self, body: bytes, timeout_s: float = 3.0) -> bytes:
        assert self.ser is not None
        frame = self._build_frame(body)
        expected_seq = frame[1]
        self.ser.write(frame)
        self.ser.flush()

        deadline = time.monotonic() + timeout_s
        while True:
            if time.monotonic() > deadline:
                raise TimeoutError("STK500v2 sync timeout waiting for 0x1B")
            b = self.ser.read(1)
            if not b or b[0] != MESSAGE_START:
                continue
            hdr = self._read_exact(4, timeout_s)
            seq, sz_hi, sz_lo, tok = hdr[0], hdr[1], hdr[2], hdr[3]
            if tok != TOKEN:
                continue
            size = (sz_hi << 8) | sz_lo
            payload_and_chk = self._read_exact(size + 1, timeout_s)
            resp_body = payload_and_chk[:-1]
            rx_chk = payload_and_chk[-1]
            calc = MESSAGE_START ^ seq ^ sz_hi ^ sz_lo ^ tok
            for x in resp_body:
                calc ^= x
            if calc != rx_chk:
                raise RuntimeError("STK500v2 checksum mismatch")
            if seq != expected_seq:
                continue
            return resp_body

    def _reset_mega(self):
        assert self.ser is not None
        self.ser.dtr = True
        self.ser.rts = True
        time.sleep(0.05)
        self.ser.dtr = False
        self.ser.rts = False
        time.sleep(0.08)
        self.ser.dtr = True
        self.ser.rts = True
        time.sleep(0.28)
        self.ser.reset_input_buffer()

    def flash_hex(self, hex_text: str, log_cb=None) -> tuple[bool, str]:
        mem = parse_intel_hex(hex_text)
        if not mem:
            return False, "Parsed Intel HEX is empty."
        max_addr = max(mem.keys())
        pages: list[tuple[int, bytes]] = []
        for page_addr in range(0, max_addr + 1, PAGE_SIZE):
            page = bytes(mem.get(page_addr + i, 0xFF) for i in range(PAGE_SIZE))
            if any(b != 0xFF for b in page):
                pages.append((page_addr, page))

        if log_cb:
            log_cb(f"STK500v2: Opening {self.port} @ {self.baud} baud ({len(pages)} pages / {len(mem)} bytes)...")

        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.2, write_timeout=2.0)
            self._reset_mega()

            signed_on = False
            for _ in range(4):
                try:
                    resp = self._exchange(bytes([CMD_SIGN_ON]), timeout_s=1.2)
                    if len(resp) >= 2 and resp[0] == CMD_SIGN_ON and resp[1] == STATUS_CMD_OK:
                        signed_on = True
                        break
                except Exception:
                    self._reset_mega()
            if not signed_on:
                return False, f"Arduino Mega bootloader did not respond to STK500v2 SIGN_ON on {self.port}."

            if log_cb:
                log_cb(f"STK500v2: Connected to bootloader on {self.port}. Writing flash...")

            for idx, (byte_addr, page_data) in enumerate(pages, start=1):
                word_addr = (byte_addr >> 1) | 0x80000000
                load_cmd = bytes([
                    CMD_LOAD_ADDRESS,
                    (word_addr >> 24) & 0xFF,
                    (word_addr >> 16) & 0xFF,
                    (word_addr >> 8) & 0xFF,
                    word_addr & 0xFF,
                ])
                r_load = self._exchange(load_cmd)
                if len(r_load) < 2 or r_load[1] != STATUS_CMD_OK:
                    return False, f"CMD_LOAD_ADDRESS failed at 0x{byte_addr:05X}"

                prog_cmd = bytes([
                    CMD_PROGRAM_FLASH_ISP,
                    (PAGE_SIZE >> 8) & 0xFF,
                    PAGE_SIZE & 0xFF,
                    0xC1, 0x0A, 0x40, 0x4C, 0x20, 0x00, 0x00,
                ]) + page_data
                r_prog = self._exchange(prog_cmd, timeout_s=4.0)
                if len(r_prog) < 2 or r_prog[1] != STATUS_CMD_OK:
                    return False, f"CMD_PROGRAM_FLASH_ISP failed at page 0x{byte_addr:05X}"

                if log_cb and (idx == 1 or idx % 16 == 0 or idx == len(pages)):
                    pct = int((idx / len(pages)) * 100)
                    log_cb(f"STK500v2: Flashing {pct}% ({idx}/{len(pages)} pages)")

            try:
                self._exchange(bytes([CMD_LEAVE_PROGMODE_ISP, 0x01, 0x01]), timeout_s=1.5)
            except Exception:
                pass
            return True, f"Flashed {len(mem)} bytes ({len(pages)} pages) to Arduino Mega on {self.port} via STK500v2."
        except Exception as exc:
            return False, f"STK500v2 flash error on {self.port}: {exc}"
        finally:
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
