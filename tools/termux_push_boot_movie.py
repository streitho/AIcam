#!/usr/bin/env python3
"""
Push main/boot_movie.mjpeg (or --file) directly to /sdcard/boot.mjpeg on the
ESP32-P4-EYE over Termux USB-LAN (CDC-NCM 192.168.7.1) without reflashing firmware.

Usage:
  DEV=$(termux-usb -l | python3 -c "import sys,json; print(json.load(sys.stdin)[0])")
  termux-usb -r -E -e "python3 ~/AIcam/tools/termux_push_boot_movie.py" "$DEV"
"""
import argparse
import os
import sys
import time

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_MOVIE = os.path.normpath(os.path.join(SCRIPT_DIR, "..", "main", "boot_movie.mjpeg"))

sys.path.insert(0, SCRIPT_DIR)
from termux_sync_models import UsbNcmClient  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description="Push boot_movie.mjpeg to ESP32-P4-EYE /sdcard/boot.mjpeg")
    ap.add_argument("--file", "-f", default=DEFAULT_MOVIE, help="Path to MJPEG file")
    args = ap.parse_args()

    if not os.path.isfile(args.file):
        raise FileNotFoundError(f"MJPEG file not found: {args.file}")

    fd_str = os.environ.get("TERMUX_USB_FD")
    if not fd_str:
        raise RuntimeError(
            'TERMUX_USB_FD not set — run via: termux-usb -r -E -e "python3 tools/termux_push_boot_movie.py" /dev/bus/usb/...'
        )

    movie_bytes = open(args.file, "rb").read()
    expected_len = len(movie_bytes)

    cli = UsbNcmClient(int(fd_str))
    try:
        mac = cli.resolve_arp()
        print(f"[usb-ncm] Connected to ESP32-P4-EYE 192.168.7.1 ({':'.join(f'{b:02x}' for b in mac)})", flush=True)

        # 1. Stream raw binary via /api/tinyml/upload into /sdcard/models/_boot_stage.txt
        t0 = time.time()
        print(f"[1/2] Streaming {os.path.basename(args.file)} ({expected_len / 1024:.1f} KB)...", flush=True)
        code, resp = cli.http_request("POST", "/api/tinyml/upload?name=_boot_stage.txt", body=movie_bytes)
        msg = resp.decode("utf-8", "replace").strip()
        dt = max(0.001, time.time() - t0)
        print(f"      HTTP {code}: {msg} ({(expected_len / 1024) / dt:.0f} KB/s)", flush=True)
        if code != 200:
            raise RuntimeError(f"Staging upload failed: HTTP {code} {msg}")

        # Determine target root (/sdcard or /p4disk) from response string "Saved /sdcard/models/_boot_stage.txt ..."
        root_dir = "/sdcard"
        if "/p4disk/" in msg:
            root_dir = "/p4disk"
        elif "/spiffs/" in msg:
            root_dir = "/spiffs"

        stage_path = f"{root_dir}/models/_boot_stage.txt" if root_dir != "/spiffs" else "/spiffs/_boot_stage.txt"
        final_path = f"{root_dir}/boot.mjpeg"

        # 2. Atomically move/copy staged binary into /sdcard/boot.mjpeg via on-device PocketPy
        print(f"[2/2] Installing to {final_path} & verifying...", flush=True)
        py_code = (
            "import os\n"
            f"src = '{stage_path}'\n"
            f"dst = '{final_path}'\n"
            "f = open(src, 'rb')\n"
            "buf = f.read()\n"
            "f.close()\n"
            "out = open(dst, 'wb')\n"
            "out.write(buf)\n"
            "out.close()\n"
            "os.remove(src)\n"
            "chk = open(dst, 'rb')\n"
            "v = chk.read()\n"
            "chk.close()\n"
            "print('BOOT_MOVIE_OK', dst, len(v))\n"
        ).encode("utf-8")

        code_run, resp_run = cli.http_request("POST", "/api/run", body=py_code)
        if code_run != 200:
            raise RuntimeError(f"/api/run failed: HTTP {code_run} {resp_run.decode('utf-8', 'replace')}")

        # Poll /api/console until BOOT_MOVIE_OK appears
        for _ in range(25):
            time.sleep(0.25)
            c_code, c_body = cli.http_request("GET", "/api/console")
            con_txt = c_body.decode("utf-8", "replace") if c_code == 200 else ""
            if "BOOT_MOVIE_OK" in con_txt:
                for line in reversed(con_txt.splitlines()):
                    if "BOOT_MOVIE_OK" in line:
                        print(f"      Verified on device: {line.strip()}", flush=True)
                        break
                print(f"[SUCCESS] {final_path} is installed! Reboot/power-cycle P4-EYE to watch the new startup video.", flush=True)
                return
            if "Traceback" in con_txt or "Error" in con_txt:
                print(f"[console]\n{con_txt}", flush=True)
                break

        raise RuntimeError("Timed out waiting for BOOT_MOVIE_OK in /api/console")
    finally:
        cli.close()


if __name__ == "__main__":
    main()
