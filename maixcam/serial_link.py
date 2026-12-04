"""Reusable dual-channel serial transport for MaixCAM (USB-C CDC + hardware UART1)."""
from __future__ import annotations

import errno
import glob
import os
import select

try:
    import termios
except ImportError:  # Windows host tests
    termios = None  # type: ignore[assignment]

from .config import RescueVisionConfig


def find_usb_serial_devices(explicit_device: str = "") -> list[str]:
    """Return available Linux USB CDC ACM device nodes (e.g. /dev/ttyACM0)."""
    if explicit_device:
        return [explicit_device] if os.path.exists(explicit_device) else []
    return sorted(glob.glob("/dev/ttyACM*"))


class _PosixRawSerial:
    """Minimal non-blocking POSIX raw 8N1 serial wrapper for Linux /dev/ttyACM*."""

    def __init__(self, device_path: str, baud: int = 115200) -> None:
        if termios is None:
            raise RuntimeError("POSIX termios unavailable on this platform")
        self.device_path = device_path
        flags = os.O_RDWR | getattr(os, "O_NOCTTY", 0) | getattr(os, "O_NONBLOCK", 0)
        fd = os.open(device_path, flags)
        try:
            attrs = termios.tcgetattr(fd)
            attrs[0] &= ~(
                termios.IGNBRK
                | termios.BRKINT
                | termios.PARMRK
                | termios.ISTRIP
                | termios.INLCR
                | termios.IGNCR
                | termios.ICRNL
                | termios.IXON
                | termios.IXOFF
                | termios.IXANY
            )
            attrs[1] &= ~termios.OPOST
            attrs[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | getattr(termios, "CRTSCTS", 0))
            attrs[2] |= termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            speed = getattr(termios, f"B{baud}", termios.B115200)
            attrs[4] = speed
            attrs[5] = speed
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
        except Exception:
            os.close(fd)
            raise
        self._fd: int | None = fd
        self._poll = select.poll() if hasattr(select, "poll") else None
        if self._poll is not None:
            self._poll.register(fd, select.POLLIN | select.POLLERR | select.POLLHUP)

    def read(self) -> bytes:
        if self._fd is None:
            raise OSError(errno.EBADF, "serial port closed")
        if self._poll is not None:
            events = self._poll.poll(0)
            if not events:
                return b""
            mask = events[0][1]
            if mask & (select.POLLHUP | select.POLLERR | select.POLLNVAL):
                raise OSError(errno.EIO, f"USB serial hangup on {self.device_path}")
            if not (mask & select.POLLIN):
                return b""
        chunks: list[bytes] = []
        for _ in range(8):
            try:
                chunk = os.read(self._fd, 4096)
            except BlockingIOError:
                break
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    break
                raise
            if not chunk:
                if not chunks and self._poll is not None:
                    raise OSError(errno.EIO, f"USB serial EOF on {self.device_path}")
                break
            chunks.append(chunk)
            if len(chunk) < 4096:
                break
        return b"".join(chunks)

    def write(self, data: bytes) -> int:
        if self._fd is None:
            raise OSError(errno.EBADF, "serial port closed")
        if not data:
            return 0
        view = memoryview(data)
        sent = 0
        while sent < len(view):
            try:
                written = os.write(self._fd, view[sent:])
            except BlockingIOError:
                break
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    break
                raise
            if written <= 0:
                break
            sent += written
        return sent

    def close(self) -> None:
        if self._fd is not None:
            fd = self._fd
            self._fd = None
            try:
                if self._poll is not None:
                    self._poll.unregister(fd)
            except Exception:
                pass
            try:
                os.close(fd)
            except OSError:
                pass


class DualSerialTransport:
    """Auto-selecting USB CDC (/dev/ttyACM*) + UART1 (/dev/ttyS1) transport with reconnect."""

    def __init__(
        self,
        cfg: RescueVisionConfig,
        uart_mod,
        pinmap_mod,
        *,
        usb_scanner=None,
        usb_opener=None,
        rescan_interval_s: float = 0.5,
        uart_idle_switch_s: float = 0.6,
    ) -> None:
        self._cfg = cfg
        self._uart_mod = uart_mod
        self._pinmap_mod = pinmap_mod
        self._usb_scanner = usb_scanner or (lambda: find_usb_serial_devices(cfg.usb_serial_device))
        self._usb_opener = usb_opener or self._default_open_usb
        self._rescan_interval_s = max(0.05, float(rescan_interval_s))
        self._uart_idle_switch_s = max(0.1, float(uart_idle_switch_s))
        self._uart_pins_ready = False
        self._port = None
        self.active_kind: str = "NONE"
        self.active_device: str = ""
        self.generation: int = 0
        self._last_scan_s: float = -1e9
        self._rx_seen: bool = False
        self._last_rx_s: float = 0.0
        self._connect_best(now_s=0.0)

    def _default_open_usb(self, device_path: str, baud: int):
        if termios is not None and device_path.startswith("/dev/"):
            try:
                return _PosixRawSerial(device_path, baud)
            except (AttributeError, NotImplementedError):
                pass
        return self._uart_mod.UART(device_path, baud)

    def _close_port(self, port) -> None:
        if port is None:
            return
        close_fn = getattr(port, "close", None)
        if callable(close_fn):
            try:
                close_fn()
            except Exception:
                pass

    def _set_active(self, port, kind: str, device: str, now_s: float) -> None:
        old_port = self._port
        self._port = port
        self.active_kind = kind
        self.active_device = device
        self._rx_seen = False
        self._last_rx_s = now_s
        self.generation += 1
        if old_port is not None and old_port is not port:
            self._close_port(old_port)

    def _try_open_usb(self, now_s: float, candidates: list[str] | None = None) -> bool:
        devs = candidates if candidates is not None else list(self._usb_scanner())
        for dev in devs:
            try:
                port = self._usb_opener(dev, self._cfg.uart_baud)
            except OSError:
                continue
            self._set_active(port, "USB", dev, now_s)
            return True
        return False

    def _try_open_uart(self, now_s: float) -> bool:
        try:
            if not self._uart_pins_ready and self._pinmap_mod is not None:
                self._pinmap_mod.set_pin_function(self._cfg.uart_tx_pin, "UART1_TX")
                self._pinmap_mod.set_pin_function(self._cfg.uart_rx_pin, "UART1_RX")
                self._uart_pins_ready = True
            port = self._uart_mod.UART(self._cfg.uart_device, self._cfg.uart_baud)
        except Exception:
            return False
        self._set_active(port, "UART", self._cfg.uart_device, now_s)
        return True

    def _connect_best(self, now_s: float) -> None:
        mode = self._cfg.serial_mode
        if mode in ("auto", "usb") and self._try_open_usb(now_s):
            return
        if mode in ("auto", "uart") and self._try_open_uart(now_s):
            return
        if self._port is not None or self.active_kind != "NONE":
            self._set_active(None, "NONE", "", now_s)

    def _handle_usb_drop(self, now_s: float) -> None:
        self._set_active(None, "NONE", "", now_s)
        self._last_scan_s = now_s
        self._connect_best(now_s)

    @property
    def link_tag(self) -> str:
        if self.active_kind == "USB":
            return "USB"
        if self.active_kind == "UART":
            return "UART"
        return "USB?" if self._cfg.serial_mode == "usb" else "NO_LINK"

    def mark_rx_valid(self, now_s: float) -> None:
        self._rx_seen = True
        self._last_rx_s = now_s

    def service(self, now_s: float) -> None:
        mode = self._cfg.serial_mode
        if mode == "uart":
            if self._port is None and (now_s - self._last_scan_s) >= self._rescan_interval_s:
                self._last_scan_s = now_s
                self._try_open_uart(now_s)
            return

        if (now_s - self._last_scan_s) < self._rescan_interval_s:
            return
        self._last_scan_s = now_s
        usb_devs = list(self._usb_scanner())

        if self.active_kind == "USB":
            if self.active_device not in usb_devs:
                self._handle_usb_drop(now_s)
        elif self.active_kind == "UART":
            uart_silent = (not self._rx_seen) or ((now_s - self._last_rx_s) >= self._uart_idle_switch_s)
            if mode == "auto" and usb_devs and uart_silent:
                self._try_open_usb(now_s, candidates=usb_devs)
        else:
            if usb_devs and self._try_open_usb(now_s, candidates=usb_devs):
                return
            if mode == "auto":
                self._try_open_uart(now_s)

    def read(self, now_s: float = 0.0) -> bytes:
        if self._port is None:
            return b""
        try:
            data = self._port.read()
        except OSError:
            if self.active_kind == "USB":
                self._handle_usb_drop(now_s)
            return b""
        return data if data else b""

    def write(self, data: bytes, now_s: float = 0.0) -> None:
        if self._port is None or not data:
            return
        try:
            self._port.write(data)
        except OSError:
            if self.active_kind == "USB":
                self._handle_usb_drop(now_s)

    def close(self) -> None:
        port = self._port
        self._port = None
        self.active_kind = "NONE"
        self.active_device = ""
        self._close_port(port)


def open_serial_link(cfg: RescueVisionConfig, uart_mod, pinmap_mod) -> DualSerialTransport:
    """Open the configured MaixCAM <-> DM-MC02 serial transport (USB CDC + UART1)."""
    return DualSerialTransport(cfg, uart_mod, pinmap_mod)
