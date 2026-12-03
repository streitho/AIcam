# ESP32-P4-EYE MaixOS ROM (MaixPy v4 + On-Device ESP-DL + Web IDE)

Standalone MaixCAM 2-inspired firmware ROM for the **Espressif ESP32-P4-EYE** (`ESP32-P4 rev v3.2`, 16 MB Flash, 32 MB PSRAM, MIPI-CSI OV2710 camera, 240×240 ST7789 LCD, rotary encoder + nav buttons, fill LED, PDM mic, microSD, and onboard **ESP32-C6** Wi-Fi 6 co-processor).

## Features

- **Hardware-Decoded Boot Movie (`240×240 @ 24 fps`)**: Plays an embedded cybernetic P4-EYE iris boot movie via ESP32-P4 hardware JPEG decoding while Wi-Fi 6, BLE 5.3, and camera auto-exposure warm up in the background. Drop your own `/sdcard/boot.mjpeg` (or `/spiffs/boot.mjpeg`) to customize it, or convert any `.mp4`/`.gif` using `python3 tools/make_boot_movie.py --input video.mp4 --output boot.mjpeg` (press Button 1 or wheel to skip early).
- **MaixOS 240×240 LVGL 9 Launcher** (rotary encoder + nav buttons + Button 1 Back / long-press Fill LED):
  - **Camera & Rec**: Live viewfinder, top-wheel exponential digital zoom (`1.0x–20.0x`), 2-step AI zoom resolution enhancement (`OFF` / `FAST` / `HQ`), neighbor-pixel XOR contrast toggle, LEDC PWM Flash-LED (`OFF` / `100%` / `60%` / `30%`), HW JPEG snapshots, MJPEG video recording
  - **Face AI**: 100% on-device ESP-DL INT8 PIE-SIMD `HumanFaceDetect` (MSRMNP_S8_V1) with bounding boxes + 5 facial landmarks + `CommProtocol` telemetry
  - **Person AI**: 100% on-device ESP-DL INT8 PIE-SIMD `PedestrianDetect` (PICO_S8_V1) + `CommProtocol` telemetry
  - **Find Blobs**: Real-time CIE-LAB color blob tracker (Red / Green / Blue / Yellow presets via encoder)
  - **QR Scanner**: Real-time QR finder-pattern detector & bounding box overlay
  - **Line / Edge / Motion**: Robotics line follower + Sobel edge overlay + motion detector (cycle modes with encoder)
  - **3D Vector SfM**: Multi-channel 2nd-derivative (LoG zero-crossings) edge extraction → top-N Hessian crossing nodes → edge-verified straight vector graph → pyramidal KLT tracking + relative-speed motion parallax 3D reconstruction → on-device 3D wireframe viewer (external I2C MPU6050/QMI8658 IMU, visual gyro, or wheel orbit) + **Three.js (`.three.json`) & glTF 2.0 (`.gltf`)** export + interactive `/3d` browser viewer with Phone IMU tilt-to-orbit
  - **Py Apps**: Run `/sdcard/scripts/*.py` and `/spiffs/*.py` directly from the launcher
  - **Audio Mic**: Live onboard PDM microphone waveform, VU meter, and 2s WAV recording
  - **Bluetooth LE (C6)**: Onboard ESP32-C6 BLE 5.3 via `esp_hosted` VHCI + NimBLE — active scan, Just Works pairing/bonding, GATT/LE Audio (`PACS`/`ASCS`/`VCS`/`BAS`/`HID`) discovery, and LE Audio Volume Control (`VCS`) *(BLE-only; C6 has no Classic BR/EDR A2DP radio)*
  - **Web IDE / Sys**: Live Wi-Fi 6 IP, SoftAP credentials, battery voltage, PSRAM, brightness & fill LED control
  - **WLAN Hotspot (ON/OFF)**: Lowest launcher item — toggles the ESP32-C6 SoftAP (`MaixP4-EYE-XXXX`); when ON, `http://192.168.4.1/` opens a pure full-screen live camera window while keeping the full Web IDE at `/ide` (and at `/` on STA Wi-Fi)
- **MaixPy v4-Compatible Python Engine (PocketPy 2.2 in 32 MB PSRAM)**:
  - `from maix import camera, display, image, nn, comm, app, time, sys, gpio, audio, ble`
  - `.mud` manifest parser + on-device ESP-DL detector mapping (`nn.Retinaface`, `nn.YOLO11`, `nn.YOLOv8`, `nn.Detect`)
- **Built-In MaixVision-Style Web IDE & Robotics Streaming** (ESP32-C6 Wi-Fi 6 STA + automatic SoftAP `MaixP4-EYE-XXXX` / `maixcam2`):
  - Port **80**: Full-screen live camera viewer at `http://192.168.4.1/` (and `/live`), plus offline-capable Web IDE at `/ide` (or `http://<STA-IP>/`) with live preview, code editor, `Ctrl+Enter` Run/Stop, console, file manager, app switcher, BLE & Wi-Fi settings
  - Port **81**: Dedicated `/stream` HW-encoded MJPEG video feed
  - Port **5555**: MaixCAM 2 binary `CommProtocol` TCP server (`0xAA 0xCA 0xAC 0xBB` + CRC16-IBM)

## Controls on ESP32-P4-EYE

- **Top Rotary Wheel (GPIO 48/47)**: Navigate menus; in **Camera & Rec**, controls either **exponential digital zoom (`1.0x–20.0x`)** or **hardware exposure time / Belichtungszeit (`1/4000s–1/2s`)**
- **Top Wheel Press (GPIO 2)**: Launch selected app; in **Camera & Rec**:
  - **1× Press**: Capture JPEG snapshot
  - **2× Double Press**: Switch top wheel rotation between **Zoom** and **Exposure Time (Belichtungszeit)**
  - **3× Triple Press**: Automatically evaluate scene brightness & highlights and set optimal exposure time
- **Side Buttons next to Display (in Camera & Rec)**:
  - **Top button (GPIO 3)**: Cycle Flash-LED PWM (`OFF` → `100%` → `60%` → `30%` → `OFF`)
  - **Middle button (GPIO 4)**: Toggle neighbor-pixel **XOR contrast** enhancement
  - **Lower button (GPIO 5)**: Cycle 2-step **AI zoom resolution enhancement** (`OFF` → `FAST` → `HQ` → `OFF`)
- **Button 1 (GPIO 35) Short Press**: Return to MaixOS Launcher (stops active Python script cleanly)
- **Button 1 (GPIO 35) Long Press**: Toggle white Fill LED

## Building & Flashing (Termux + Debian Proot)

```bash
# Build & merge image inside Debian ESP-IDF v5.5.6:
proot-distro login debian -- bash -lc 'source /root/esp/esp-idf/export.sh && cd ~/esp32-p4-eye-maixos && idf.py build && esptool.py --chip esp32p4 merge_bin -o build/esp32_p4_eye_maixos_merged.bin @build/flash_args'

# Flash from Termux over USB-OTG:
DEV=$(termux-usb -l | python3 -c "import sys,json; print(json.load(sys.stdin)[0])")
termux-usb -r -E -e "python3 ~/esp32-p4-eye-maixos/tools/termux_flash.py --chip esp32p4 --bin ~/esp32-p4-eye-maixos/build/esp32_p4_eye_maixos_merged.bin" "$DEV"
```
