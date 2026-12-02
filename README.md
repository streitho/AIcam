# ESP32-P4-EYE MaixOS ROM (MaixPy v4 + On-Device ESP-DL + Web IDE)

Standalone MaixCAM 2-inspired firmware ROM for the **Espressif ESP32-P4-EYE** (`ESP32-P4 rev v3.2`, 16 MB Flash, 32 MB PSRAM, MIPI-CSI OV2710 camera, 240×240 ST7789 LCD, rotary encoder + nav buttons, fill LED, PDM mic, microSD, and onboard **ESP32-C6** Wi-Fi 6 co-processor).

## Features

- **MaixOS 240×240 LVGL 9 Launcher** (rotary encoder + nav buttons + Button 1 Back / long-press Fill LED):
  - **Camera & Rec**: Live viewfinder, top-wheel digital zoom (`1.0x–6.0x`), 2-step AI zoom resolution enhancement (`OFF` / `FAST` / `HQ`), neighbor-pixel XOR contrast toggle, LEDC PWM Flash-LED (`OFF` / `100%` / `60%` / `30%`), HW JPEG snapshots, MJPEG video recording
  - **Face AI**: 100% on-device ESP-DL INT8 PIE-SIMD `HumanFaceDetect` (MSRMNP_S8_V1) with bounding boxes + 5 facial landmarks + `CommProtocol` telemetry
  - **Person AI**: 100% on-device ESP-DL INT8 PIE-SIMD `PedestrianDetect` (PICO_S8_V1) + `CommProtocol` telemetry
  - **Find Blobs**: Real-time CIE-LAB color blob tracker (Red / Green / Blue / Yellow presets via encoder)
  - **QR Scanner**: Real-time QR finder-pattern detector & bounding box overlay
  - **Line / Edge / Motion**: Robotics line follower + Sobel edge overlay + motion detector (cycle modes with encoder)
  - **Py Apps**: Run `/sdcard/scripts/*.py` and `/spiffs/*.py` directly from the launcher
  - **Audio Mic**: Live onboard PDM microphone waveform, VU meter, and 2s WAV recording
  - **Bluetooth LE (C6)**: Onboard ESP32-C6 BLE 5.3 via `esp_hosted` VHCI + NimBLE — active scan, Just Works pairing/bonding, GATT/LE Audio (`PACS`/`ASCS`/`VCS`/`BAS`/`HID`) discovery, and LE Audio Volume Control (`VCS`) *(BLE-only; C6 has no Classic BR/EDR A2DP radio)*
  - **Web IDE / Sys**: Live Wi-Fi 6 IP, SoftAP credentials, battery voltage, PSRAM, brightness & fill LED control
- **MaixPy v4-Compatible Python Engine (PocketPy 2.2 in 32 MB PSRAM)**:
  - `from maix import camera, display, image, nn, comm, app, time, sys, gpio, audio, ble`
  - `.mud` manifest parser + on-device ESP-DL detector mapping (`nn.Retinaface`, `nn.YOLO11`, `nn.YOLOv8`, `nn.Detect`)
- **Built-In MaixVision-Style Web IDE & Robotics Streaming** (ESP32-C6 Wi-Fi 6 STA + automatic SoftAP `MaixP4-EYE-XXXX` / `maixcam2`):
  - Port **80**: Offline-capable Web IDE (`http://192.168.4.1` or STA IP) with live preview, code editor, `Ctrl+Enter` Run/Stop, console, file manager, app switcher, and Wi-Fi settings
  - Port **81**: Dedicated `/stream` HW-encoded MJPEG video feed
  - Port **5555**: MaixCAM 2 binary `CommProtocol` TCP server (`0xAA 0xCA 0xAC 0xBB` + CRC16-IBM)

## Controls on ESP32-P4-EYE

- **Top Rotary Wheel (GPIO 48/47)**: Navigate menus; in **Camera & Rec**, smoothly adjust digital zoom (`1.0x–6.0x`)
- **Top Wheel Press (GPIO 2)**: Launch selected app; in **Camera & Rec**, capture JPEG snapshot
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
