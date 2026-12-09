#!/usr/bin/env python3
"""
Direct Termux USB-LAN (CDC-NCM 192.168.7.1) Model Uploader for AIcam ESP32-P4-EYE.

Uploads all .espdl, .mud, .tflite, and .txt files from models/yolo/ (or --src)
to /sdcard/models/ on the ESP32-P4-EYE over Termux libusb without requiring root
or Android USB Ethernet routing.

Usage:
  DEV=$(termux-usb -l | python3 -c "import sys,json; print(json.load(sys.stdin)[0])")
  termux-usb -r -E -e "python3 ~/AIcam/tools/termux_sync_models.py" "$DEV"
"""
import argparse
import ctypes
import os
import random
import struct
import sys
import time
import urllib.parse

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_MODELS_DIR = os.path.normpath(os.path.join(SCRIPT_DIR, "..", "models", "yolo"))

sys.path.insert(0, SCRIPT_DIR)
from termux_flash import LIBUSB_PATH, LIBUSB_OPTION_NO_DEVICE_DISCOVERY  # noqa: E402


def ip_checksum(data: bytes) -> int:
    if len(data) & 1:
        data += b"\x00"
    s = sum(struct.unpack(f"!{len(data)//2}H", data))
    while s >> 16:
        s = (s & 0xFFFF) + (s >> 16)
    return (~s) & 0xFFFF


def tcp_checksum(src_ip: bytes, dst_ip: bytes, tcp_pkt: bytes) -> int:
    pseudo = src_ip + dst_ip + struct.pack("!BBH", 0, 6, len(tcp_pkt))
    return ip_checksum(pseudo + tcp_pkt)


class UsbNcmClient:
    HOST_MAC = b"\x02\x50\x34\x48\x4f\x53"
    HOST_IP = struct.pack("!BBBB", 192, 168, 7, 2)
    DEV_IP = struct.pack("!BBBB", 192, 168, 7, 1)

    def __init__(self, fd: int):
        self.L = ctypes.CDLL(LIBUSB_PATH)
        self._bind()
        self.ctx = ctypes.c_void_p()
        self.L.libusb_set_option(None, LIBUSB_OPTION_NO_DEVICE_DISCOVERY)
        self.L.libusb_init(ctypes.byref(self.ctx))
        self.h = ctypes.c_void_p()
        rc = self.L.libusb_wrap_sys_device(self.ctx, ctypes.c_ssize_t(fd), ctypes.byref(self.h))
        if rc != 0:
            raise RuntimeError(f"libusb_wrap_sys_device failed: {rc}")

        self.L.libusb_detach_kernel_driver(self.h, 1)
        self.L.libusb_detach_kernel_driver(self.h, 2)
        rc1 = self.L.libusb_claim_interface(self.h, 1)
        rc2 = self.L.libusb_claim_interface(self.h, 2)
        if rc1 != 0 or rc2 != 0:
            raise RuntimeError(f"claim IF 1/2 failed: {rc1}/{rc2} (ensure USB 2.0 Data port is connected)")

        ntb_buf = (ctypes.c_uint8 * 28)()
        r = self.L.libusb_control_transfer(self.h, 0xA1, 0x80, 0, 1, ntb_buf, 28, 1000)
        self.ntb_in_max = 3200
        self.ntb_out_max = 3200
        if r >= 28:
            vals = struct.unpack_from("<HHIHHHHIHHHH", bytes(ntb_buf), 0)
            self.ntb_in_max = max(2048, min(vals[2], 32768))
            self.ntb_out_max = max(2048, min(vals[7], 32768))

        rc_alt = self.L.libusb_set_interface_alt_setting(self.h, 2, 1)
        if rc_alt != 0:
            raise RuntimeError(f"set_interface_alt_setting(2, 1) failed: {rc_alt}")

        self.ep_in = 0x83
        self.ep_out = 0x03
        self.tx_seq = 0
        self.ip_id = 1
        self.dev_mac = None
        self.rx_eth_queue = []
        self._rx_buf = (ctypes.c_uint8 * self.ntb_in_max)()

    def _bind(self):
        L = self.L
        L.libusb_set_option.argtypes = [ctypes.c_void_p, ctypes.c_int]
        L.libusb_init.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
        L.libusb_wrap_sys_device.argtypes = [ctypes.c_void_p, ctypes.c_ssize_t, ctypes.POINTER(ctypes.c_void_p)]
        L.libusb_detach_kernel_driver.argtypes = [ctypes.c_void_p, ctypes.c_int]
        L.libusb_claim_interface.argtypes = [ctypes.c_void_p, ctypes.c_int]
        L.libusb_release_interface.argtypes = [ctypes.c_void_p, ctypes.c_int]
        L.libusb_set_interface_alt_setting.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int]
        L.libusb_control_transfer.argtypes = [
            ctypes.c_void_p, ctypes.c_uint8, ctypes.c_uint8,
            ctypes.c_uint16, ctypes.c_uint16, ctypes.c_void_p, ctypes.c_uint16, ctypes.c_uint,
        ]
        L.libusb_bulk_transfer.argtypes = [
            ctypes.c_void_p, ctypes.c_uint8, ctypes.c_void_p,
            ctypes.c_int, ctypes.POINTER(ctypes.c_int), ctypes.c_uint,
        ]

    def close(self):
        try:
            self.L.libusb_set_interface_alt_setting(self.h, 2, 0)
        except Exception:
            pass
        self.L.libusb_release_interface(self.h, 2)
        self.L.libusb_release_interface(self.h, 1)

    def send_eth_frames(self, frames: list[bytes]):
        idx = 0
        while idx < len(frames):
            ndp_offset = 12
            batch = []
            while idx < len(frames):
                cand = batch + [frames[idx]]
                ndp_len_c = 8 + 4 * (len(cand) + 1)
                hdr_aligned = (ndp_offset + ndp_len_c + 3) & ~3
                body_aligned = sum((len(f) + 3) & ~3 for f in cand)
                if hdr_aligned + body_aligned <= self.ntb_out_max - 8 or not batch:
                    batch.append(frames[idx])
                    idx += 1
                else:
                    break

            ndp_len = 8 + 4 * (len(batch) + 1)
            cur = (ndp_offset + ndp_len + 3) & ~3
            datagram_entries = []
            payload = bytearray()
            pad_after_ndp = cur - (ndp_offset + ndp_len)

            for fr in batch:
                datagram_entries.append((cur, len(fr)))
                payload.extend(fr)
                cur += len(fr)
                align_pad = ((cur + 3) & ~3) - cur
                if align_pad:
                    payload.extend(b"\x00" * align_pad)
                    cur += align_pad

            total_len = (ndp_offset + ndp_len + pad_after_ndp) + len(payload)
            nth16 = struct.pack("<4sHHHH", b"NCMH", 12, self.tx_seq & 0xFFFF, total_len, ndp_offset)
            self.tx_seq += 1

            ndp16 = bytearray(struct.pack("<4sHH", b"NCM0", ndp_len, 0))
            for off, ln in datagram_entries:
                ndp16.extend(struct.pack("<HH", off, ln))
            ndp16.extend(struct.pack("<HH", 0, 0))

            ntb = nth16 + bytes(ndp16) + (b"\x00" * pad_after_ndp) + bytes(payload)
            if len(ntb) % 512 == 0 and len(ntb) + 4 <= self.ntb_out_max:
                ntb += b"\x00\x00"
                nth16 = struct.pack("<4sHHHH", b"NCMH", 12, (self.tx_seq - 1) & 0xFFFF, len(ntb), ndp_offset)
                ntb = nth16 + ntb[12:]

            buf = ctypes.create_string_buffer(ntb, len(ntb))
            xfer = ctypes.c_int(0)
            rc = self.L.libusb_bulk_transfer(self.h, self.ep_out, buf, len(ntb), ctypes.byref(xfer), 2000)
            if rc != 0:
                raise RuntimeError(f"NCM TX failed: rc={rc}")

    def poll_rx(self, timeout_ms: int = 50):
        xfer = ctypes.c_int(0)
        rc = self.L.libusb_bulk_transfer(self.h, self.ep_in, self._rx_buf, self.ntb_in_max, ctypes.byref(xfer), timeout_ms)
        if rc != 0 or xfer.value < 16:
            return
        raw = bytes(self._rx_buf[:xfer.value])
        if raw[:4] != b"NCMH":
            return
        _, _, _, _, ndp_idx = struct.unpack_from("<4sHHHH", raw, 0)
        while ndp_idx and ndp_idx + 8 <= len(raw):
            sig, ndp_len, nxt_ndp = struct.unpack_from("<4sHH", raw, ndp_idx)
            if sig[:3] != b"NCM":
                break
            pos = ndp_idx + 8
            end = min(len(raw), ndp_idx + ndp_len)
            while pos + 4 <= end:
                d_idx, d_len = struct.unpack_from("<HH", raw, pos)
                pos += 4
                if d_idx == 0 and d_len == 0:
                    break
                if d_idx + d_len <= len(raw):
                    self._handle_eth(raw[d_idx : d_idx + d_len])
            ndp_idx = nxt_ndp

    def _handle_eth(self, eth: bytes):
        if len(eth) < 14:
            return
        eth_type = struct.unpack_from("!H", eth, 12)[0]
        if eth_type == 0x0806 and len(eth) >= 42:
            _, _, _, _, oper = struct.unpack_from("!HHBBH", eth, 14)
            sha = eth[22:28]
            spa = eth[28:32]
            tpa = eth[38:42]
            if oper == 1 and tpa == self.HOST_IP:
                arp_rep = (
                    sha + self.HOST_MAC + struct.pack("!H", 0x0806)
                    + struct.pack("!HHBBH", 1, 0x0800, 6, 4, 2)
                    + self.HOST_MAC + self.HOST_IP + sha + spa
                )
                self.send_eth_frames([arp_rep])
                if spa == self.DEV_IP:
                    self.dev_mac = sha
            elif oper == 2 and spa == self.DEV_IP:
                self.dev_mac = sha
        elif eth_type == 0x0800:
            self.rx_eth_queue.append(eth)

    def resolve_arp(self, timeout: float = 3.0):
        arp_req = (
            b"\xff\xff\xff\xff\xff\xff" + self.HOST_MAC + struct.pack("!H", 0x0806)
            + struct.pack("!HHBBH", 1, 0x0800, 6, 4, 1)
            + self.HOST_MAC + self.HOST_IP + b"\x00\x00\x00\x00\x00\x00" + self.DEV_IP
        )
        t0 = time.time()
        last_tx = 0.0
        while time.time() - t0 < timeout:
            if self.dev_mac:
                return self.dev_mac
            if time.time() - last_tx > 0.25:
                self.send_eth_frames([arp_req])
                last_tx = time.time()
            self.poll_rx(50)
        raise RuntimeError("ARP resolution for 192.168.7.1 timed out")

    def build_tcp_eth(self, sport: int, dport: int, seq: int, ack: int, flags: int, payload: bytes = b"", win: int = 32768) -> bytes:
        tcp_hdr = struct.pack("!HHIIBBHHH", sport, dport, seq & 0xFFFFFFFF, ack & 0xFFFFFFFF, 5 << 4, flags, win, 0, 0)
        csum = tcp_checksum(self.HOST_IP, self.DEV_IP, tcp_hdr + payload)
        tcp_pkt = struct.pack("!HHIIBBHHH", sport, dport, seq & 0xFFFFFFFF, ack & 0xFFFFFFFF, 5 << 4, flags, win, csum, 0) + payload

        tot_len = 20 + len(tcp_pkt)
        self.ip_id = (self.ip_id + 1) & 0xFFFF
        ip_hdr = struct.pack("!BBHHHBBH4s4s", 0x45, 0, tot_len, self.ip_id, 0x4000, 64, 6, 0, self.HOST_IP, self.DEV_IP)
        ip_csum = ip_checksum(ip_hdr)
        ip_hdr = struct.pack("!BBHHHBBH4s4s", 0x45, 0, tot_len, self.ip_id, 0x4000, 64, 6, ip_csum, self.HOST_IP, self.DEV_IP)
        return self.dev_mac + self.HOST_MAC + struct.pack("!H", 0x0800) + ip_hdr + tcp_pkt

    def http_request(self, method: str, path: str, body: bytes = b"", content_type: str = "application/octet-stream") -> tuple[int, bytes]:
        if not self.dev_mac:
            self.resolve_arp()

        sport = random.randint(20000, 60000)
        dport = 80
        seq = random.randint(100000, 900000000)
        ack = 0

        def pop_tcp():
            out = []
            while self.rx_eth_queue:
                eth = self.rx_eth_queue.pop(0)
                if len(eth) < 34:
                    continue
                ihl = (eth[14] & 0x0F) * 4
                tot_len = struct.unpack_from("!H", eth, 16)[0]
                if eth[23] != 6 or eth[26:30] != self.DEV_IP:
                    continue
                tcp_seg = eth[14 : 14 + tot_len][ihl:]
                if len(tcp_seg) < 20:
                    continue
                sp, dp, r_seq, r_ack, doff_res, flg, r_win = struct.unpack_from("!HHIIBBH", tcp_seg, 0)
                if sp != dport or dp != sport:
                    continue
                out.append((r_seq, r_ack, flg, r_win, tcp_seg[(doff_res >> 4) * 4 :]))
            return out

        t0 = time.time()
        connected = False
        last_syn = 0.0
        while time.time() - t0 < 3.0 and not connected:
            if time.time() - last_syn > 0.3:
                self.send_eth_frames([self.build_tcp_eth(sport, dport, seq, 0, 0x02)])
                last_syn = time.time()
            self.poll_rx(40)
            for r_seq, r_ack, flg, _, _ in pop_tcp():
                if (flg & 0x12) == 0x12 and r_ack == ((seq + 1) & 0xFFFFFFFF):
                    seq = (seq + 1) & 0xFFFFFFFF
                    ack = (r_seq + 1) & 0xFFFFFFFF
                    self.send_eth_frames([self.build_tcp_eth(sport, dport, seq, ack, 0x10)])
                    connected = True
                    break
        if not connected:
            raise RuntimeError("TCP connect to 192.168.7.1:80 timed out")

        hdr = (
            f"{method} {path} HTTP/1.1\r\n"
            f"Host: 192.168.7.1\r\n"
            f"Connection: close\r\n"
            f"Content-Length: {len(body)}\r\n"
            f"Content-Type: {content_type}\r\n\r\n"
        ).encode()
        tx_data = hdr + body
        total_tx = len(tx_data)
        base_seq = seq
        acked_off = 0
        sent_off = 0
        mss = 1420
        peer_win = 16384
        rx_stream = bytearray()
        fin_received = False
        last_ack_time = time.time()

        while acked_off < total_tx:
            self.poll_rx(2 if sent_off < total_tx else 30)
            for r_seq, r_ack, flg, r_win, data in pop_tcp():
                if flg & 0x04:
                    raise RuntimeError("TCP connection reset by peer")
                peer_win = max(mss, r_win)
                d = (r_ack - base_seq) & 0xFFFFFFFF
                if 0 < d <= total_tx and d > acked_off:
                    acked_off = d
                    last_ack_time = time.time()
                if data and r_seq == ack:
                    rx_stream.extend(data)
                    ack = (ack + len(data)) & 0xFFFFFFFF
                if flg & 0x01:
                    ack = (ack + 1) & 0xFFFFFFFF
                    fin_received = True

            if acked_off < sent_off and (time.time() - last_ack_time) > 0.25:
                if (time.time() - last_ack_time) > 8.0:
                    raise RuntimeError(f"TCP TX stalled at {acked_off}/{total_tx}")
                sent_off = acked_off
                peer_win = min(peer_win, mss * 4)

            in_flight_limit = min(peer_win, mss * 6)
            frames = []
            while sent_off < total_tx and (sent_off - acked_off) < in_flight_limit and len(frames) < 6:
                chunk = tx_data[sent_off : min(total_tx, sent_off + mss)]
                psh = 0x18 if (sent_off + len(chunk) == total_tx or len(frames) == 5) else 0x10
                frames.append(self.build_tcp_eth(sport, dport, (base_seq + sent_off) & 0xFFFFFFFF, ack, psh, chunk))
                sent_off += len(chunk)
            if frames:
                self.send_eth_frames(frames)

        seq = (base_seq + total_tx) & 0xFFFFFFFF

        def resp_complete(buf: bytearray) -> bool:
            sep = buf.find(b"\r\n\r\n")
            if sep < 0:
                return False
            for line in bytes(buf[:sep]).decode("latin1", "replace").lower().splitlines():
                if line.startswith("content-length:"):
                    try:
                        return (len(buf) - (sep + 4)) >= int(line.split(":", 1)[1].strip())
                    except ValueError:
                        pass
            return False

        t_wait = time.time()
        while not fin_received and not resp_complete(rx_stream) and (time.time() - t_wait) < 15.0:
            self.poll_rx(20)
            need_ack = False
            for r_seq, _, flg, _, data in pop_tcp():
                if data and r_seq == ack:
                    rx_stream.extend(data)
                    ack = (ack + len(data)) & 0xFFFFFFFF
                    need_ack = True
                    t_wait = time.time()
                elif data and r_seq != ack:
                    need_ack = True
                if flg & 0x01:
                    ack = (ack + 1) & 0xFFFFFFFF
                    fin_received = True
                    need_ack = True
            if need_ack:
                self.send_eth_frames([self.build_tcp_eth(sport, dport, seq, ack, 0x11 if fin_received else 0x10)])
                if fin_received:
                    seq = (seq + 1) & 0xFFFFFFFF

        if not fin_received:
            self.send_eth_frames([self.build_tcp_eth(sport, dport, seq, ack, 0x11)])

        raw_resp = bytes(rx_stream)
        sep = raw_resp.find(b"\r\n\r\n")
        if sep < 0:
            return 0, raw_resp
        first_line = raw_resp[:sep].decode("latin1", "replace").splitlines()[0]
        parts = first_line.split()
        code = int(parts[1]) if len(parts) >= 2 and parts[1].isdigit() else 0
        return code, raw_resp[sep + 4 :]


def main():
    ap = argparse.ArgumentParser(description="Upload AIcam models to ESP32-P4-EYE over Termux USB-LAN")
    ap.add_argument("--list-only", action="store_true", help="Only query /api/tinyml/models")
    ap.add_argument("--src", default=DEFAULT_MODELS_DIR, help="Directory containing .espdl/.mud/.txt models")
    args = ap.parse_args()

    fd_str = os.environ.get("TERMUX_USB_FD")
    if not fd_str:
        raise RuntimeError("TERMUX_USB_FD not set — run via: termux-usb -r -E -e \"python3 tools/termux_sync_models.py\" /dev/bus/usb/...")

    cli = UsbNcmClient(int(fd_str))
    try:
        mac = cli.resolve_arp()
        print(f"[usb-ncm] Connected to 192.168.7.1 ({':'.join(f'{b:02x}' for b in mac)})", flush=True)
        if args.list_only:
            code, data = cli.http_request("GET", "/api/tinyml/models")
            print(f"HTTP {code}: {data.decode('utf-8', 'replace')}", flush=True)
            return

        files = sorted(
            f for f in os.listdir(args.src)
            if os.path.isfile(os.path.join(args.src, f))
            and f.endswith((".espdl", ".mud", ".txt", ".tflite"))
        )
        print(f"[usb-ncm] Uploading {len(files)} files from {args.src}...", flush=True)
        t_all = time.time()
        total_bytes = 0
        for idx, fname in enumerate(files, 1):
            content = open(os.path.join(args.src, fname), "rb").read()
            total_bytes += len(content)
            t0 = time.time()
            code, resp = cli.http_request("POST", f"/api/tinyml/upload?name={urllib.parse.quote(fname)}", body=content)
            dt = max(0.001, time.time() - t0)
            msg = resp.decode("utf-8", "replace").strip()
            print(f"  [{idx:02d}/{len(files):02d}] {fname} ({len(content)/1024:.1f} KB) -> HTTP {code} ({msg}) [{(len(content)/1024)/dt:.0f} KB/s]", flush=True)
            if code != 200:
                raise RuntimeError(f"Upload failed for {fname}: HTTP {code} {msg}")

        dt_all = max(0.001, time.time() - t_all)
        print(f"[usb-ncm] Transferred {total_bytes/(1024*1024):.2f} MB in {dt_all:.1f}s", flush=True)
    finally:
        cli.close()


if __name__ == "__main__":
    main()
