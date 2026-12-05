"""Transport abstractions for the K230 link.

The bridge core never touches a socket or a serial port directly; it only calls
``read()`` / ``write()`` on one of these objects.  That keeps the business
state machine testable on a laptop and lets the same code run over:

* ``SerialTransport``  - USB-CH340 (``/dev/k230``, default) or Raspberry Pi
  GPIO UART (``/dev/ttyAMA0``), 115200 8N1;
* ``TcpClientTransport`` - connect to a TCP server (K230 WiFi module / mock);
* ``TcpServerTransport`` - listen and accept one K230 client (local loopback).

All reads are bounded by the caller's timeout so a ROS timer callback never
blocks for long.
"""

from __future__ import annotations

import select
import socket
from abc import ABC, abstractmethod
from typing import Optional


class TransportError(RuntimeError):
    """Transport could not open, read or write."""


class Transport(ABC):
    """Minimal bidirectional byte-stream interface."""

    @abstractmethod
    def open(self) -> None:
        """Open the underlying device/socket.  Idempotent is not required."""

    @abstractmethod
    def close(self) -> None:
        """Close and release the underlying device/socket."""

    @abstractmethod
    def read(self, timeout_s: float = 0.0) -> bytes:
        """Return available bytes, or ``b""`` on timeout.  Never blocks longer
        than ``timeout_s`` (plus a small OS scheduling allowance)."""

    @abstractmethod
    def write(self, data: bytes) -> None:
        """Write all bytes or raise :class:`TransportError`."""

    @property
    @abstractmethod
    def is_open(self) -> bool:
        """Whether the transport is ready for read/write."""

    @property
    def description(self) -> str:
        return self.__class__.__name__


class SerialTransport(Transport):
    """pyserial-backed 115200 8N1 link.

    ``pyserial`` is imported lazily so the pure-logic tests do not need it.
    """

    def __init__(
        self,
        port: str = "/dev/k230",
        baudrate: int = 115200,
        read_timeout_s: float = 0.02,
        write_timeout_s: float = 0.5,
    ) -> None:
        self._port_name = str(port)
        self._baudrate = int(baudrate)
        self._read_timeout_s = max(0.0, float(read_timeout_s))
        self._write_timeout_s = max(0.0, float(write_timeout_s))
        self._serial = None

    @property
    def is_open(self) -> bool:
        return self._serial is not None and bool(getattr(self._serial, "is_open", False))

    @property
    def description(self) -> str:
        return f"serial {self._port_name} @ {self._baudrate} 8N1"

    def open(self) -> None:
        try:
            import serial  # type: ignore[import-not-found]
        except ImportError as exc:  # pragma: no cover - depends on host
            raise TransportError(
                "pyserial 未安装：请在树莓派上 sudo apt install python3-serial"
            ) from exc

        try:
            self._serial = serial.Serial(
                port=self._port_name,
                baudrate=self._baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=self._read_timeout_s,
                write_timeout=self._write_timeout_s,
                exclusive=True,
            )
        except Exception as exc:
            self._serial = None
            raise TransportError(
                f"打开串口 {self._port_name} 失败：{exc}"
            ) from exc

    def close(self) -> None:
        serial_obj = self._serial
        self._serial = None
        if serial_obj is not None:
            try:
                serial_obj.close()
            except Exception:
                pass

    def read(self, timeout_s: float = 0.0) -> bytes:
        if not self.is_open:
            raise TransportError(f"串口未打开：{self._port_name}")
        serial_obj = self._serial
        old_timeout = getattr(serial_obj, "timeout", self._read_timeout_s)
        try:
            serial_obj.timeout = max(0.0, float(timeout_s))
            data = serial_obj.read(4096)
        except Exception as exc:
            raise TransportError(f"串口读取失败：{exc}") from exc
        finally:
            try:
                serial_obj.timeout = old_timeout
            except Exception:
                pass
        return data or b""

    def write(self, data: bytes) -> None:
        if not self.is_open:
            raise TransportError(f"串口未打开：{self._port_name}")
        try:
            self._serial.write(data)
            self._serial.flush()
        except Exception as exc:
            raise TransportError(f"串口写入失败：{exc}") from exc


class TcpClientTransport(Transport):
    """Blocking TCP client with short, select-bounded reads."""

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 5001,
        connect_timeout_s: float = 3.0,
    ) -> None:
        self._host = str(host)
        self._port = int(port)
        self._connect_timeout_s = max(0.1, float(connect_timeout_s))
        self._sock: Optional[socket.socket] = None

    @property
    def is_open(self) -> bool:
        return self._sock is not None

    @property
    def description(self) -> str:
        return f"tcp client {self._host}:{self._port}"

    def open(self) -> None:
        try:
            sock = socket.create_connection(
                (self._host, self._port), timeout=self._connect_timeout_s
            )
        except OSError as exc:
            raise TransportError(
                f"连接 TCP {self._host}:{self._port} 失败：{exc}"
            ) from exc
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        except OSError:
            pass
        sock.settimeout(None)
        self._sock = sock

    def close(self) -> None:
        sock = self._sock
        self._sock = None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass

    def read(self, timeout_s: float = 0.0) -> bytes:
        sock = self._sock
        if sock is None:
            raise TransportError("TCP 客户端未连接")
        try:
            readable, _, _ = select.select([sock], [], [], max(0.0, timeout_s))
        except (OSError, ValueError) as exc:
            raise TransportError(f"TCP select 失败：{exc}") from exc
        if not readable:
            return b""
        try:
            data = sock.recv(4096)
        except OSError as exc:
            raise TransportError(f"TCP 读取失败：{exc}") from exc
        if not data:
            self.close()
            raise TransportError("TCP 对端关闭连接")
        return data

    def write(self, data: bytes) -> None:
        sock = self._sock
        if sock is None:
            raise TransportError("TCP 客户端未连接")
        try:
            sock.sendall(data)
        except OSError as exc:
            raise TransportError(f"TCP 写入失败：{exc}") from exc


class TcpServerTransport(Transport):
    """Listen for one K230 TCP client and exchange bytes with it."""

    def __init__(
        self,
        host: str = "0.0.0.0",
        port: int = 5001,
        backlog: int = 1,
        accept_timeout_s: float = 0.05,
    ) -> None:
        self._host = str(host)
        self._port = int(port)
        self._backlog = max(1, int(backlog))
        self._accept_timeout_s = max(0.0, float(accept_timeout_s))
        self._server: Optional[socket.socket] = None
        self._conn: Optional[socket.socket] = None
        self._peer = None

    @property
    def is_open(self) -> bool:
        return self._server is not None

    @property
    def connected(self) -> bool:
        return self._conn is not None

    @property
    def bound_port(self) -> int:
        if self._server is None:
            return self._port
        return int(self._server.getsockname()[1])

    @property
    def peer(self):
        return self._peer

    @property
    def description(self) -> str:
        return f"tcp server {self._host}:{self.bound_port}"

    def open(self) -> None:
        server: Optional[socket.socket] = None
        try:
            server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server.bind((self._host, self._port))
            server.listen(self._backlog)
        except OSError as exc:
            if server is not None:
                try:
                    server.close()
                except OSError:
                    pass
            raise TransportError(
                f"TCP 监听 {self._host}:{self._port} 失败：{exc}"
            ) from exc
        server.settimeout(None)
        self._server = server

    def close(self) -> None:
        conn, server = self._conn, self._server
        self._conn = None
        self._server = None
        self._peer = None
        for sock in (conn, server):
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass

    def _accept_if_needed(self, timeout_s: float) -> None:
        if self._conn is not None or self._server is None:
            return
        try:
            readable, _, _ = select.select(
                [self._server], [], [], max(0.0, timeout_s)
            )
        except (OSError, ValueError) as exc:
            raise TransportError(f"TCP accept select 失败：{exc}") from exc
        if not readable:
            return
        try:
            conn, addr = self._server.accept()
        except OSError as exc:
            raise TransportError(f"TCP accept 失败：{exc}") from exc
        try:
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            conn.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        except OSError:
            pass
        conn.settimeout(None)
        self._conn = conn
        self._peer = (addr[0], int(addr[1]))

    def read(self, timeout_s: float = 0.0) -> bytes:
        if self._server is None:
            raise TransportError("TCP 服务端未打开")
        if self._conn is None:
            self._accept_if_needed(
                min(max(0.0, timeout_s), self._accept_timeout_s)
            )
        conn = self._conn
        if conn is None:
            return b""
        try:
            readable, _, _ = select.select([conn], [], [], max(0.0, timeout_s))
        except (OSError, ValueError) as exc:
            raise TransportError(f"TCP select 失败：{exc}") from exc
        if not readable:
            return b""
        try:
            data = conn.recv(4096)
        except OSError as exc:
            self._drop_conn()
            raise TransportError(f"TCP 读取失败：{exc}") from exc
        if not data:
            self._drop_conn()
            return b""
        return data

    def _drop_conn(self) -> None:
        conn = self._conn
        self._conn = None
        self._peer = None
        if conn is not None:
            try:
                conn.close()
            except OSError:
                pass

    def write(self, data: bytes) -> None:
        conn = self._conn
        if conn is None:
            raise TransportError("没有 K230 TCP 客户端连接")
        try:
            conn.sendall(data)
        except OSError as exc:
            self._drop_conn()
            raise TransportError(f"TCP 写入失败：{exc}") from exc
