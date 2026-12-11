#!/usr/bin/env python3
"""
Direct Termux USB-OTG Flasher for ESP32-P4 (JC4880P443C / JC-ESP32P4-M3)

Invoked via:
  termux-usb -r -E -e "python3 tools/termux_flash.py --bin merged.bin --chip esp32p4" /dev/bus/usb/001/002

Uses Termux's libusb-1.0.so (libusb_wrap_sys_device on the Android USB FD) and hooks
directly into esptool 4.x as a Serial transport — supporting:
  - ESP32-P4 Native USB-Serial/JTAG & CDC-ACM (VID 0x303A, CH343 0x1A86:0x55D3, etc.)
  - CH340 / CH341 (0x1A86:0x7523)
  - CP2102 / CP2104 (0x10C4:0xEA60)
  - FTDI FT232R (0x0403)
"""

import argparse
import ctypes
import os
import struct
import sys
import threading
import time

# Python 3.14 on Android reports sys.platform == 'android'; esptool/pyserial expect 'linux'
sys.platform = "linux"

import serial  # noqa: E402
import esptool  # noqa: E402

LIBUSB_PATH = "/data/data/com.termux/files/usr/lib/libusb-1.0.so"
LIBUSB_OPTION_NO_DEVICE_DISCOVERY = 2
LIBUSB_ENDPOINT_IN = 0x80
LIBUSB_TRANSFER_TYPE_MASK = 0x03
LIBUSB_TRANSFER_TYPE_BULK = 2
LIBUSB_ERROR_TIMEOUT = -7


class LibusbDeviceDescriptor(ctypes.Structure):
    _fields_ = [
        ("bLength", ctypes.c_uint8),
        ("bDescriptorType", ctypes.c_uint8),
        ("bcdUSB", ctypes.c_uint16),
        ("bDeviceClass", ctypes.c_uint8),
        ("bDeviceSubClass", ctypes.c_uint8),
        ("bDeviceProtocol", ctypes.c_uint8),
        ("bMaxPacketSize0", ctypes.c_uint8),
        ("idVendor", ctypes.c_uint16),
        ("idProduct", ctypes.c_uint16),
        ("bcdDevice", ctypes.c_uint16),
        ("iManufacturer", ctypes.c_uint8),
        ("iProduct", ctypes.c_uint8),
        ("iSerialNumber", ctypes.c_uint8),
        ("bNumConfigurations", ctypes.c_uint8),
    ]


class LibusbEndpointDescriptor(ctypes.Structure):
    _fields_ = [
        ("bLength", ctypes.c_uint8),
        ("bDescriptorType", ctypes.c_uint8),
        ("bEndpointAddress", ctypes.c_uint8),
        ("bmAttributes", ctypes.c_uint8),
        ("wMaxPacketSize", ctypes.c_uint16),
        ("bInterval", ctypes.c_uint8),
        ("bRefresh", ctypes.c_uint8),
        ("bSynchAddress", ctypes.c_uint8),
        ("extra", ctypes.c_void_p),
        ("extra_length", ctypes.c_int),
    ]


class LibusbInterfaceDescriptor(ctypes.Structure):
    _fields_ = [
        ("bLength", ctypes.c_uint8),
        ("bDescriptorType", ctypes.c_uint8),
        ("bInterfaceNumber", ctypes.c_uint8),
        ("bAlternateSetting", ctypes.c_uint8),
        ("bNumEndpoints", ctypes.c_uint8),
        ("bInterfaceClass", ctypes.c_uint8),
        ("bInterfaceSubClass", ctypes.c_uint8),
        ("bInterfaceProtocol", ctypes.c_uint8),
        ("iInterface", ctypes.c_uint8),
        ("endpoint", ctypes.POINTER(LibusbEndpointDescriptor)),
        ("extra", ctypes.c_void_p),
        ("extra_length", ctypes.c_int),
    ]


class LibusbInterface(ctypes.Structure):
    _fields_ = [
        ("altsetting", ctypes.POINTER(LibusbInterfaceDescriptor)),
        ("num_altsetting", ctypes.c_int),
    ]


class LibusbConfigDescriptor(ctypes.Structure):
    _fields_ = [
        ("bLength", ctypes.c_uint8),
        ("bDescriptorType", ctypes.c_uint8),
        ("wTotalLength", ctypes.c_uint16),
        ("bNumInterfaces", ctypes.c_uint8),
        ("bConfigurationValue", ctypes.c_uint8),
        ("iConfiguration", ctypes.c_uint8),
        ("bmAttributes", ctypes.c_uint8),
        ("MaxPower", ctypes.c_uint8),
        ("interface", ctypes.POINTER(LibusbInterface)),
        ("extra", ctypes.c_void_p),
        ("extra_length", ctypes.c_int),
    ]


class TermuxUsbSerial:
    """pySerial-compatible wrapper over an Android termux-usb file descriptor via libusb."""

    def __init__(self, fd: int, baudrate: int = 115200, timeout: float = 1.0):
        self.lib = ctypes.CDLL(LIBUSB_PATH)
        self._bind_libusb()

        self.ctx = ctypes.c_void_p()
        self.lib.libusb_set_option(None, LIBUSB_OPTION_NO_DEVICE_DISCOVERY)
        rc = self.lib.libusb_init(ctypes.byref(self.ctx))
        if rc != 0:
            raise RuntimeError(f"libusb_init failed: {rc}")

        self.handle = ctypes.c_void_p()
        rc = self.lib.libusb_wrap_sys_device(self.ctx, ctypes.c_ssize_t(fd), ctypes.byref(self.handle))
        if rc != 0:
            raise RuntimeError(f"libusb_wrap_sys_device(fd={fd}) failed: {rc}")

        self.dev = self.lib.libusb_get_device(self.handle)
        desc = LibusbDeviceDescriptor()
        self.lib.libusb_get_device_descriptor(self.dev, ctypes.byref(desc))
        self.vid = desc.idVendor
        self.pid = desc.idProduct
        print(f"[termux-usb] Opened USB device VID=0x{self.vid:04X} PID=0x{self.pid:04X} (fd={fd})", file=sys.stderr, flush=True)

        self.ctrl_intf = 0
        self.data_intf = 0
        self.ep_in = 0
        self.ep_out = 0
        self.max_pkt = 64
        self.is_cdc = False
        self.driver = "cdc"
        self._discover_interfaces()

        self.port = f"termux-usb://fd:{fd}"
        self.portstr = self.port
        self.name = self.port
        self.is_open = True
        self.bytesize = serial.EIGHTBITS
        self.parity = serial.PARITY_NONE
        self.stopbits = serial.STOPBITS_ONE
        self.xonxoff = False
        self.rtscts = False
        self.dsrdtr = False
        self.exclusive = None
        self._baudrate = baudrate
        self._timeout = timeout
        self._write_timeout = 5.0
        self._dtr = False
        self._rts = False
        self._rx_buf = bytearray()
        self._rx_lock = threading.Lock()
        self._rx_cond = threading.Condition(self._rx_lock)
        self._stop_rx = False

        self._init_chip()
        self.baudrate = baudrate

        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()

    def _bind_libusb(self):
        L = self.lib
        L.libusb_set_option.argtypes = [ctypes.c_void_p, ctypes.c_int]
        L.libusb_init.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
        L.libusb_exit.argtypes = [ctypes.c_void_p]
        L.libusb_wrap_sys_device.argtypes = [ctypes.c_void_p, ctypes.c_ssize_t, ctypes.POINTER(ctypes.c_void_p)]
        L.libusb_get_device.argtypes = [ctypes.c_void_p]
        L.libusb_get_device.restype = ctypes.c_void_p
        L.libusb_get_device_descriptor.argtypes = [ctypes.c_void_p, ctypes.POINTER(LibusbDeviceDescriptor)]
        L.libusb_get_active_config_descriptor.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.POINTER(LibusbConfigDescriptor))]
        L.libusb_free_config_descriptor.argtypes = [ctypes.POINTER(LibusbConfigDescriptor)]
        L.libusb_detach_kernel_driver.argtypes = [ctypes.c_void_p, ctypes.c_int]
        L.libusb_claim_interface.argtypes = [ctypes.c_void_p, ctypes.c_int]
        L.libusb_release_interface.argtypes = [ctypes.c_void_p, ctypes.c_int]
        L.libusb_control_transfer.argtypes = [
            ctypes.c_void_p, ctypes.c_uint8, ctypes.c_uint8,
            ctypes.c_uint16, ctypes.c_uint16, ctypes.c_void_p, ctypes.c_uint16, ctypes.c_uint,
        ]
        L.libusb_bulk_transfer.argtypes = [
            ctypes.c_void_p, ctypes.c_uint8, ctypes.c_void_p,
            ctypes.c_int, ctypes.POINTER(ctypes.c_int), ctypes.c_uint,
        ]

    def _discover_interfaces(self):
        cfg_ptr = ctypes.POINTER(LibusbConfigDescriptor)()
        rc = self.lib.libusb_get_active_config_descriptor(self.dev, ctypes.byref(cfg_ptr))
        if rc != 0:
            raise RuntimeError(f"libusb_get_active_config_descriptor failed: {rc}")

        cfg = cfg_ptr.contents
        cdc_comm = None
        cdc_data = None
        bulk_pair = None

        for i in range(cfg.bNumInterfaces):
            intf = cfg.interface[i]
            if intf.num_altsetting == 0:
                continue
            alt = intf.altsetting[0]
            cls = alt.bInterfaceClass
            num = alt.bInterfaceNumber
            if cls == 0x02 and cdc_comm is None:
                cdc_comm = num
            ep_in, ep_out, mpkt = 0, 0, 64
            for e in range(alt.bNumEndpoints):
                ep = alt.endpoint[e]
                if (ep.bmAttributes & LIBUSB_TRANSFER_TYPE_MASK) == LIBUSB_TRANSFER_TYPE_BULK:
                    if ep.bEndpointAddress & LIBUSB_ENDPOINT_IN:
                        ep_in = ep.bEndpointAddress
                        mpkt = ep.wMaxPacketSize or 64
                    else:
                        ep_out = ep.bEndpointAddress
            if ep_in and ep_out:
                if cls == 0x0A and cdc_data is None:
                    cdc_data = (num, ep_in, ep_out, mpkt)
                elif bulk_pair is None:
                    bulk_pair = (num, ep_in, ep_out, mpkt)

        self.lib.libusb_free_config_descriptor(cfg_ptr)

        if self.vid == 0x1A86 and self.pid in (0x7523, 0x5523):
            self.driver = "ch340"
        elif self.vid == 0x10C4:
            self.driver = "cp210x"
        elif self.vid == 0x0403:
            self.driver = "ftdi"
        else:
            self.driver = "cdc"

        if cdc_data is not None:
            self.is_cdc = True
            self.driver = "cdc"
            self.ctrl_intf = cdc_comm if cdc_comm is not None else cdc_data[0]
            self.data_intf, self.ep_in, self.ep_out, self.max_pkt = cdc_data
        elif bulk_pair is not None:
            self.ctrl_intf = bulk_pair[0]
            self.data_intf, self.ep_in, self.ep_out, self.max_pkt = bulk_pair
        else:
            raise RuntimeError("No USB bulk IN/OUT endpoints found on connected device")

        claimed = set()
        for iface in (self.ctrl_intf, self.data_intf):
            if iface not in claimed:
                self.lib.libusb_detach_kernel_driver(self.handle, iface)
                rc = self.lib.libusb_claim_interface(self.handle, iface)
                if rc != 0:
                    raise RuntimeError(f"libusb_claim_interface({iface}) failed: {rc}")
                claimed.add(iface)

        print(f"[termux-usb] Driver={self.driver} ctrl={self.ctrl_intf} data={self.data_intf} "
              f"IN=0x{self.ep_in:02X} OUT=0x{self.ep_out:02X} maxpkt={self.max_pkt}", file=sys.stderr, flush=True)

    def _ctrl(self, bmReqType, bReq, wVal, wIdx, data=b""):
        buf = ctypes.create_string_buffer(data, len(data)) if data else None
        return self.lib.libusb_control_transfer(
            self.handle, bmReqType, bReq, wVal, wIdx, buf, len(data), 1000
        )

    def _init_chip(self):
        if self.driver == "cp210x":
            self._ctrl(0x41, 0x00, 0x0001, self.ctrl_intf)
        elif self.driver == "ch340":
            self._ctrl(0x40, 0xA1, 0, 0)
            self._ctrl(0x40, 0x9A, 0x2518, 0x00C3)  # 8N1
        elif self.driver == "ftdi":
            self._ctrl(0x40, 0x00, 0, self.ctrl_intf + 1)

    @property
    def baudrate(self):
        return self._baudrate

    @baudrate.setter
    def baudrate(self, baud: int):
        self._baudrate = int(baud)
        if self.driver == "cdc":
            # SET_LINE_CODING: baud(u32), stop(1=0), parity(0), databits(8)
            coding = struct.pack("<IBBB", self._baudrate, 0, 0, 8)
            self._ctrl(0x21, 0x20, 0, self.ctrl_intf, coding)
        elif self.driver == "cp210x":
            self._ctrl(0x41, 0x1E, 0, self.ctrl_intf, struct.pack("<I", self._baudrate))
        elif self.driver == "ch340":
            # CH340 baud divisor calculation
            factor = 1532620800 // self._baudrate
            divisor = 3
            while factor > 0xFFF0 and divisor > 0:
                factor >>= 3
                divisor -= 1
            factor = 0x10000 - factor
            a = (factor & 0xFF00) | divisor | 0x80
            b = factor & 0xFF
            self._ctrl(0x40, 0x9A, 0x1312, a)
            self._ctrl(0x40, 0x9A, 0x0F2C, b)
        elif self.driver == "ftdi":
            div = max(1, int(3000000 / self._baudrate))
            self._ctrl(0x40, 0x03, div & 0xFFFF, self.ctrl_intf + 1)

    def _update_modem_lines(self):
        d = 1 if self._dtr else 0
        r = 1 if self._rts else 0
        if self.driver == "cdc":
            self._ctrl(0x21, 0x22, (r << 1) | d, self.ctrl_intf)
        elif self.driver == "cp210x":
            self._ctrl(0x41, 0x07, 0x0300 | (r << 1) | d, self.ctrl_intf)
        elif self.driver == "ch340":
            val = (~((d << 5) | (r << 6))) & 0xFF
            self._ctrl(0x40, 0xA4, val, 0)
        elif self.driver == "ftdi":
            self._ctrl(0x40, 0x01, 0x0300 | (r << 1) | d, self.ctrl_intf + 1)

    @property
    def dtr(self):
        return self._dtr

    @dtr.setter
    def dtr(self, val: bool):
        self._dtr = bool(val)
        self._update_modem_lines()

    @property
    def rts(self):
        return self._rts

    @rts.setter
    def rts(self, val: bool):
        self._rts = bool(val)
        self._update_modem_lines()

    def setDTR(self, val: bool):
        self.dtr = val

    def setRTS(self, val: bool):
        self.rts = val

    def setDTRandRTS(self, dtr: bool = False, rts: bool = False):
        self._dtr = bool(dtr)
        self._rts = bool(rts)
        self._update_modem_lines()

    @property
    def timeout(self):
        return self._timeout

    @timeout.setter
    def timeout(self, val):
        self._timeout = val

    @property
    def write_timeout(self):
        return self._write_timeout

    @write_timeout.setter
    def write_timeout(self, val):
        self._write_timeout = val

    def _rx_loop(self):
        buf = (ctypes.c_ubyte * 512)()
        transferred = ctypes.c_int(0)
        while not self._stop_rx:
            transferred.value = 0
            rc = self.lib.libusb_bulk_transfer(
                self.handle, self.ep_in, buf, len(buf), ctypes.byref(transferred), 15
            )
            n = transferred.value
            if rc in (0, LIBUSB_ERROR_TIMEOUT) and n > 0:
                chunk = bytes(buf[:n])
                if self.driver == "ftdi" and len(chunk) >= 2:
                    stripped = bytearray()
                    for off in range(0, len(chunk), self.max_pkt):
                        stripped.extend(chunk[off + 2 : off + self.max_pkt])
                    chunk = bytes(stripped)
                if chunk:
                    with self._rx_cond:
                        self._rx_buf.extend(chunk)
                        self._rx_cond.notify_all()
            elif rc not in (0, LIBUSB_ERROR_TIMEOUT):
                time.sleep(0.005)

    @property
    def in_waiting(self):
        with self._rx_lock:
            return len(self._rx_buf)

    def inWaiting(self):
        return self.in_waiting

    def read(self, size: int = 1) -> bytes:
        if size <= 0:
            return b""
        deadline = None if self._timeout is None else (time.monotonic() + float(self._timeout))
        with self._rx_cond:
            while len(self._rx_buf) < size:
                if deadline is not None:
                    rem = deadline - time.monotonic()
                    if rem <= 0:
                        break
                    self._rx_cond.wait(timeout=rem)
                else:
                    self._rx_cond.wait(timeout=0.1)
            out = bytes(self._rx_buf[:size])
            del self._rx_buf[: len(out)]
            return out

    def write(self, data: bytes) -> int:
        if isinstance(data, memoryview):
            data = data.tobytes()
        total = 0
        view = bytes(data)
        while total < len(view):
            chunk = view[total : total + 4096]
            buf = ctypes.create_string_buffer(chunk, len(chunk))
            transferred = ctypes.c_int(0)
            rc = self.lib.libusb_bulk_transfer(
                self.handle, self.ep_out, buf, len(chunk), ctypes.byref(transferred), 5000
            )
            if rc != 0 and transferred.value == 0:
                raise serial.SerialException(f"USB bulk write failed: rc={rc}")
            total += transferred.value
        # Send ZLP if total is exact multiple of max_pkt on CDC-ACM
        if self.driver == "cdc" and total > 0 and (total % self.max_pkt) == 0:
            transferred = ctypes.c_int(0)
            self.lib.libusb_bulk_transfer(
                self.handle, self.ep_out, None, 0, ctypes.byref(transferred), 500
            )
        return total

    def flush(self):
        pass

    def flushInput(self):
        self.reset_input_buffer()

    def flushOutput(self):
        self.reset_output_buffer()

    def reset_input_buffer(self):
        with self._rx_lock:
            self._rx_buf.clear()

    def reset_output_buffer(self):
        pass

    def open(self):
        self.is_open = True

    def isOpen(self):
        return self.is_open

    def set_buffer_size(self, rx_size=4096, tx_size=4096):
        pass

    @property
    def out_waiting(self):
        return 0

    def read_all(self):
        with self._rx_lock:
            out = bytes(self._rx_buf)
            self._rx_buf.clear()
            return out

    def close(self):
        self._stop_rx = True
        self.is_open = False


def main():
    ap = argparse.ArgumentParser(description="Flash ESP32-P4 directly from Termux via termux-usb")
    ap.add_argument("--chip", default="esp32p4")
    ap.add_argument("--baud", default="460800")
    ap.add_argument("--bin", default=None, help="Binary to flash")
    ap.add_argument("--offset", default="0x0", help="Flash offset (e.g. 0x0 for merged, 0x10000 for app-only)")
    ap.add_argument("--probe", action="store_true", help="Only probe chip_id & flash_id")
    ap.add_argument("--monitor", type=float, default=0.0, help="Reset and read serial boot log for N seconds")
    ap.add_argument("--trace", action="store_true", help="Enable esptool packet trace")
    ap.add_argument("fd", nargs="?", type=int, default=None, help="USB file descriptor passed by termux-usb -e")
    args = ap.parse_args()

    # termux-usb swallows or buffers stdout in some invocations; mirror to stderr
    sys.stdout = sys.stderr

    fd = args.fd if args.fd is not None else int(os.environ.get("TERMUX_USB_FD", "-1"))
    if fd < 0:
        raise RuntimeError("No USB FD provided (run via termux-usb -r -e ...)")

    usb_ser = TermuxUsbSerial(fd, baudrate=115200, timeout=1.0)

    # Hook pySerial & esptool ResetStrategy so esptool uses our live libusb handle
    serial.serial_for_url = lambda *a, **kw: usb_ser
    serial.Serial = lambda *a, **kw: usb_ser
    import esptool.reset as esp_reset
    esp_reset.ResetStrategy._setDTRandRTS = lambda self, dtr=False, rts=False: self.port.setDTRandRTS(dtr, rts)

    try:
        if args.monitor > 0:
            usb_ser.setDTRandRTS(False, True)
            time.sleep(0.08)
            usb_ser.setDTRandRTS(True, False)
            end_t = time.monotonic() + args.monitor
            usb_ser.timeout = 0.2
            while time.monotonic() < end_t:
                data = usb_ser.read(512)
                if data:
                    sys.stderr.write(data.decode("utf-8", errors="replace"))
                    sys.stderr.flush()
            return
        before_mode = "usb_reset" if (usb_ser.vid == 0x303A and usb_ser.pid == 0x1001) else "default_reset"
        common = ["--chip", args.chip, "--port", usb_ser.port, "--before", before_mode]
        if args.trace:
            common = ["--trace"] + common
        if args.probe or not args.bin:
            esptool.main(common + ["flash_id"])
        else:
            esptool.main(common + [
                "--baud", str(args.baud),
                "--after", "hard_reset",
                "write_flash",
                "-z",
                "--flash_mode", "keep",
                "--flash_freq", "keep",
                "--flash_size", "keep",
                args.offset, args.bin,
            ])
    finally:
        usb_ser.close()


if __name__ == "__main__":
    main()
