"""
robot_serial.py
Utilidad portable para auto-deteccion del Arduino Uno CH340 (VID 1A86, PID 7523)
y comunicacion serial / Bluetooth RFCOMM con el firmware unificado robot_kit_a.
"""

import argparse
import os
import platform
import re
import select
import socket
import subprocess
import sys
import threading
import time
from typing import Dict, List, Optional, Tuple

import serial
import serial.tools.list_ports

CH340_VID = 0x1A86
CH340_PID = 0x7523
DEFAULT_BAUD = 115200
BT_SPP_BAUD = 9600

_MAC_RE = re.compile(r"^([0-9A-Fa-f]{2}[:-]){5}[0-9A-Fa-f]{2}$")
_RFCOMM_URL_RE = re.compile(
    r"^rfcomm://([0-9A-Fa-f]{2}(?:[:-][0-9A-Fa-f]{2}){5})(?::(\d+))?$",
    re.IGNORECASE,
)


def _normalize_mac(mac: str) -> str:
    hex_only = re.sub(r"[^0-9A-Fa-f]", "", mac).upper()
    if len(hex_only) != 12:
        raise ValueError(f"Direccion MAC Bluetooth invalida: {mac}")
    return ":".join(hex_only[i : i + 2] for i in range(0, 12, 2))


def parse_rfcomm_target(target: str) -> Optional[Tuple[str, int]]:
    """Si target es 'rfcomm://MAC[:ch]' o 'AA:BB:CC:DD:EE:FF', devuelve (MAC, canal)."""
    t = target.strip()
    m = _RFCOMM_URL_RE.match(t)
    if m:
        mac = _normalize_mac(m.group(1))
        ch = int(m.group(2)) if m.group(2) else 1
        return mac, ch
    if _MAC_RE.match(t):
        return _normalize_mac(t), 1
    return None


def _is_bluetooth_serial_port(port_info) -> bool:
    dev = (getattr(port_info, "device", "") or "").lower()
    desc = (getattr(port_info, "description", "") or "").upper()
    hwid = (getattr(port_info, "hwid", "") or "").upper()
    return (
        dev.startswith("/dev/rfcomm")
        or "BLUETOOTH" in desc
        or "RFCOMM" in desc
        or "BTHENUM" in hwid
    )


def list_candidate_ports() -> List[Tuple[str, str]]:
    """Devuelve puertos serie USB/hardware (excluye puertos Bluetooth/RFCOMM)."""
    ports = list(serial.tools.list_ports.comports())
    preferred: List[Tuple[str, str]] = []
    others: List[Tuple[str, str]] = []
    for p in ports:
        if _is_bluetooth_serial_port(p):
            continue
        desc = f"{p.description or ''} ({p.manufacturer or ''})".strip()
        if p.vid == CH340_VID and p.pid == CH340_PID:
            preferred.append((p.device, desc))
        elif "CH340" in (p.description or "").upper() or "ARDUINO" in (p.description or "").upper():
            preferred.append((p.device, desc))
        else:
            others.append((p.device, desc))
    return preferred + others


def list_bluetooth_serial_ports() -> List[Tuple[str, str]]:
    """Devuelve puertos COM Bluetooth SPP o nodos /dev/rfcomm*."""
    out: List[Tuple[str, str]] = []
    for p in serial.tools.list_ports.comports():
        if _is_bluetooth_serial_port(p):
            desc = f"{p.description or 'Bluetooth SPP'} [BT 9600]"
            out.append((p.device, desc))
    if platform.system() == "Linux" and os.path.isdir("/dev"):
        known = {d for d, _ in out}
        for name in sorted(os.listdir("/dev")):
            if name.startswith("rfcomm"):
                dev = f"/dev/{name}"
                if dev not in known:
                    out.append((dev, "Linux RFCOMM serial [BT 9600]"))
    return out


def list_bluetooth_rfcomm_devices() -> List[Tuple[str, str]]:
    """Lista dispositivos Bluetooth emparejados como targets 'rfcomm://MAC'."""
    devices: List[Tuple[str, str]] = []
    seen: set[str] = set()
    sys_name = platform.system()

    if sys_name == "Windows":
        ps_cmd = (
            "Get-PnpDevice -Class Bluetooth | "
            "Where-Object { $_.InstanceId -like 'BTHENUM\\DEV_*' } | "
            "ForEach-Object { \"$($_.FriendlyName)|$($_.InstanceId)\" }"
        )
        try:
            proc = subprocess.run(
                ["powershell", "-NoProfile", "-Command", ps_cmd],
                capture_output=True,
                text=True,
                timeout=6,
                check=False,
            )
            for raw in proc.stdout.splitlines():
                line = raw.strip()
                if "|" not in line:
                    continue
                name, inst = line.split("|", 1)
                m = re.search(r"DEV_([0-9A-Fa-f]{12})", inst)
                if not m:
                    continue
                mac = _normalize_mac(m.group(1))
                if mac in seen:
                    continue
                seen.add(mac)
                label = name.strip() or "Bluetooth Device"
                devices.append((f"rfcomm://{mac}", f"{label} [BT RFCOMM {mac}]"))
        except Exception:
            pass
    elif sys_name == "Linux":
        try:
            proc = subprocess.run(
                ["bluetoothctl", "devices"],
                capture_output=True,
                text=True,
                timeout=4,
                check=False,
            )
            for raw in proc.stdout.splitlines():
                m = re.match(r"^Device\s+([0-9A-Fa-f:]{17})\s+(.*)$", raw.strip())
                if m:
                    mac = _normalize_mac(m.group(1))
                    if mac in seen:
                        continue
                    seen.add(mac)
                    label = m.group(2).strip() or "Bluetooth Device"
                    devices.append((f"rfcomm://{mac}", f"{label} [BT RFCOMM {mac}]"))
        except Exception:
            pass

    def _priority(item: Tuple[str, str]) -> Tuple[int, str]:
        up = item[1].upper()
        if any(k in up for k in ("HC-05", "HC05", "HC-06", "HC06", "ROBOT", "LINVOR")):
            return (0, up)
        return (1, up)

    devices.sort(key=_priority)
    return devices


def list_all_transports() -> List[Tuple[str, str]]:
    """Lista USB serial + puertos BT SPP + targets RFCOMM emparejados."""
    return (
        list_candidate_ports()
        + list_bluetooth_serial_ports()
        + list_bluetooth_rfcomm_devices()
    )


def detect_robot_port() -> Optional[str]:
    """Detecta automaticamente el puerto USB del Arduino Uno CH340."""
    candidates = list_candidate_ports()
    return candidates[0][0] if candidates else None


class RobotSerial:
    def __init__(
        self,
        port: Optional[str] = None,
        baud: Optional[int] = None,
        timeout: float = 1.0,
    ):
        self.port_name = port or detect_robot_port()
        if not self.port_name:
            raise RuntimeError("No se detecto ningun puerto serie (verifica el cable USB o usa rfcomm://MAC).")
        self.timeout = timeout
        self.ser: Optional[serial.Serial] = None
        self.sock: Optional[socket.socket] = None
        self._rx_buf = bytearray()
        self._tx_lock = threading.Lock()
        self.sketch_id: str = ""
        self.rfcomm_target = parse_rfcomm_target(self.port_name)
        self.is_bluetooth = self.rfcomm_target is not None or self._port_is_bluetooth(self.port_name)

        if baud is not None:
            self.baud = baud
        elif self.is_bluetooth:
            self.baud = BT_SPP_BAUD
        else:
            self.baud = DEFAULT_BAUD

    @staticmethod
    def _port_is_bluetooth(port_name: str) -> bool:
        if port_name.lower().startswith("/dev/rfcomm"):
            return True
        for p in serial.tools.list_ports.comports():
            if p.device.lower() == port_name.lower() and _is_bluetooth_serial_port(p):
                return True
        return False

    def _drain_rfcomm_input(self) -> None:
        self._rx_buf.clear()
        if not self.sock:
            return
        while True:
            try:
                ready, _, _ = select.select([self.sock], [], [], 0.05)
            except OSError:
                break
            if not ready:
                break
            try:
                data = self.sock.recv(256)
                if not data:
                    break
            except OSError:
                break

    def connect(self, wait_reset: Optional[float] = None) -> str:
        if self.rfcomm_target is not None:
            if not hasattr(socket, "AF_BLUETOOTH") or not hasattr(socket, "BTPROTO_RFCOMM"):
                raise RuntimeError("Este Python no soporta sockets AF_BLUETOOTH/BTPROTO_RFCOMM.")
            mac, channel = self.rfcomm_target
            sock = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
            sock.settimeout(8.0)
            try:
                sock.connect((mac, channel))
            except Exception as e:
                sock.close()
                raise RuntimeError(f"No se pudo conectar por RFCOMM a {mac} (canal {channel}): {e}") from e
            sock.settimeout(None)
            self.sock = sock
            self._rx_buf.clear()
            time.sleep(0.25 if wait_reset is None else wait_reset)
            self._drain_rfcomm_input()
        else:
            self.ser = serial.Serial(self.port_name, self.baud, timeout=self.timeout)
            delay_s = (0.35 if self.is_bluetooth else 2.2) if wait_reset is None else wait_reset
            time.sleep(delay_s)
            self.ser.reset_input_buffer()

        resp = self.send_and_wait_prefix("PING", "PONG,", timeout=2.5)
        if not resp:
            if self.ser:
                self.ser.reset_input_buffer()
            else:
                self._drain_rfcomm_input()
            resp = self.send_and_wait_prefix("PING", "PONG,", timeout=2.5)
        if not resp:
            self.close()
            raise RuntimeError(f"El robot en {self.port_name} no respondio al comando PING.")
        self.sketch_id = resp.split(",", 1)[1].strip() if "," in resp else resp
        return self.sketch_id

    def reconnect(self) -> str:
        self.close()
        return self.connect()

    def close(self) -> None:
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        if self.sock is not None:
            try:
                self.sock.close()
            except Exception:
                pass
        self.sock = None
        self._rx_buf.clear()

    def send_line(self, cmd: str) -> None:
        payload = (cmd.strip() + "\n").encode("ascii", errors="ignore")
        with self._tx_lock:
            if self.sock is not None:
                try:
                    self.sock.sendall(payload)
                except OSError as e:
                    raise ConnectionError(f"Enlace RFCOMM perdido al enviar '{cmd.strip()}' ({e})") from e
                return
            if not self.ser or not self.ser.is_open:
                raise ConnectionError("Puerto serial no conectado.")
            self.ser.write(payload)
            self.ser.flush()

    def read_line(self, timeout: Optional[float] = None) -> Optional[str]:
        if self.sock is not None:
            nl_idx = self._rx_buf.find(b"\n")
            if nl_idx != -1:
                raw = bytes(self._rx_buf[: nl_idx + 1])
                del self._rx_buf[: nl_idx + 1]
                return raw.decode("utf-8", errors="replace").strip()

            eff_to = self.timeout if timeout is None else timeout
            deadline = time.monotonic() + eff_to
            while True:
                rem = deadline - time.monotonic()
                if rem <= 0:
                    return None
                try:
                    ready, _, _ = select.select([self.sock], [], [], max(0.05, rem))
                except OSError as e:
                    raise ConnectionError(f"Enlace RFCOMM perdido ({e})") from e
                if not ready:
                    continue
                try:
                    chunk = self.sock.recv(256)
                except OSError as e:
                    raise ConnectionError(f"Enlace RFCOMM perdido ({e})") from e
                if not chunk:
                    raise ConnectionError("Enlace RFCOMM perdido (conexion cerrada por el modulo).")
                self._rx_buf.extend(chunk)
                nl_idx = self._rx_buf.find(b"\n")
                if nl_idx != -1:
                    raw = bytes(self._rx_buf[: nl_idx + 1])
                    del self._rx_buf[: nl_idx + 1]
                    return raw.decode("utf-8", errors="replace").strip()

        if not self.ser or not self.ser.is_open:
            return None
        old_to = self.ser.timeout
        if timeout is not None:
            self.ser.timeout = timeout
        try:
            raw = self.ser.readline()
            if not raw:
                return None
            return raw.decode("utf-8", errors="replace").strip()
        finally:
            if timeout is not None:
                self.ser.timeout = old_to

    def send_and_wait_prefix(self, cmd: str, prefix: str, timeout: float = 3.0) -> Optional[str]:
        self.send_line(cmd)
        t0 = time.time()
        while time.time() - t0 < timeout:
            line = self.read_line(timeout=0.25)
            if line and line.startswith(prefix):
                return line
        return None

    def collect_until_prefix(self, cmd: str, end_prefixes: Tuple[str, ...], timeout: float = 6.0) -> List[str]:
        self.send_line(cmd)
        lines: List[str] = []
        t0 = time.time()
        while time.time() - t0 < timeout:
            line = self.read_line(timeout=0.2)
            if not line:
                continue
            lines.append(line)
            if any(line.startswith(p) for p in end_prefixes):
                break
        return lines

    def get_config(self) -> Dict[str, float]:
        lines = self.collect_until_prefix("GET_CFG", ("CFG_END",), timeout=4.0)
        cfg: Dict[str, float] = {}
        for ln in lines:
            if ln.startswith("CFG,"):
                parts = ln.split(",")
                if len(parts) == 3:
                    try:
                        cfg[parts[1]] = float(parts[2])
                    except ValueError:
                        pass
        return cfg

    def set_config(self, key: str, value: float) -> bool:
        resp = self.send_and_wait_prefix(f"SET_CFG,{key},{value}", "SET_OK,", timeout=1.5)
        return resp is not None

    def save_config(self) -> bool:
        resp = self.send_and_wait_prefix("SAVE_CFG", "SAVE_CFG_OK", timeout=2.0)
        return resp is not None

    def dump_map(self) -> dict:
        lines = self.collect_until_prefix("DUMP_MAP", ("MAP_END",), timeout=6.0)
        return parse_map_lines(lines)

    def get_status(self) -> Optional[str]:
        return self.send_and_wait_prefix("STATUS", "STATUS,", timeout=2.5)

    def get_pose(self) -> Optional[Tuple[int, int, int]]:
        resp = self.send_and_wait_prefix("GET_POSE", "POSE,", timeout=2.5)
        if not resp:
            return None
        parts = resp.split(",")
        if len(parts) >= 4:
            return int(parts[1]), int(parts[2]), int(parts[3])
        return None

    def stop(self) -> Optional[str]:
        return self.send_and_wait_prefix("STOP", "STOP_OK", timeout=2.0)

    def set_goal(self, gx: int, gy: int) -> List[str]:
        return self.collect_until_prefix(
            f"SET_GOAL,{gx},{gy}", ("PATH_OK,", "PATH_UNREACHABLE,", "ERR,"), timeout=4.0
        )

    def goto(self, gx: int, gy: int, timeout: float = 120.0) -> List[str]:
        return self.collect_until_prefix(
            f"GOTO,{gx},{gy}",
            ("NAV_ARRIVED,", "NAV_ABORT,", "NAV_PAUSED_D8", "PATH_UNREACHABLE,", "ERR,"),
            timeout=timeout,
        )


def parse_map_lines(lines: List[str]) -> dict:
    """Convierte las lineas MAP_META/MAP_GOAL/MAP_ROW en diccionario Python."""
    data = {
        "width": 21,
        "height": 21,
        "cell_mm": 300,
        "start_x": 10,
        "start_y": 10,
        "start_dir": 0,
        "min_x": 10,
        "max_x": 10,
        "min_y": 10,
        "max_y": 10,
        "valid": 0,
        "goal_valid": 0,
        "goal_x": 10,
        "goal_y": 10,
        "received_meta": False,
        "grid": [],
    }
    rows: Dict[int, str] = {}
    for ln in lines:
        if ln.startswith("MAP_META,"):
            p = ln.split(",")
            if len(p) >= 12:
                data["received_meta"] = True
                data["width"] = int(p[1])
                data["height"] = int(p[2])
                data["cell_mm"] = int(p[3])
                data["start_x"] = int(p[4])
                data["start_y"] = int(p[5])
                data["start_dir"] = int(p[6])
                data["min_x"] = int(p[7])
                data["max_x"] = int(p[8])
                data["min_y"] = int(p[9])
                data["max_y"] = int(p[10])
                data["valid"] = int(p[11])
        elif ln.startswith("MAP_GOAL,"):
            p = ln.split(",")
            if len(p) >= 4:
                data["goal_valid"] = int(p[1])
                data["goal_x"] = int(p[2])
                data["goal_y"] = int(p[3])
        elif ln.startswith("MAP_ROW,"):
            p = ln.split(",", 2)
            if len(p) == 3:
                rows[int(p[1])] = p[2].strip()

    grid = []
    for y in range(data["height"]):
        row_str = rows.get(y, "?" * data["width"])
        if len(row_str) < data["width"]:
            row_str = row_str.ljust(data["width"], "?")
        grid.append(list(row_str[: data["width"]]))
    data["grid"] = grid
    return data


def main() -> int:
    parser = argparse.ArgumentParser(description="Utilidad serial/RFCOMM para Robot Kit A LaVIRIA")
    parser.add_argument("--detect-port", action="store_true", help="Imprime el puerto USB detectado y sale")
    parser.add_argument("--list", action="store_true", help="Lista puertos USB y transportes Bluetooth")
    args = parser.parse_args()

    if args.list:
        print("=== Puertos USB / Serial ===")
        for dev, desc in list_candidate_ports():
            print(f"  {dev}: {desc}")
        print("=== Puertos Bluetooth SPP / /dev/rfcomm* ===")
        for dev, desc in list_bluetooth_serial_ports():
            print(f"  {dev}: {desc}")
        print("=== Dispositivos Bluetooth Emparejados (RFCOMM) ===")
        for dev, desc in list_bluetooth_rfcomm_devices():
            print(f"  {dev}: {desc}")
        return 0

    if args.detect_port:
        port = detect_robot_port()
        if port:
            print(port)
            return 0
        return 1

    port = detect_robot_port()
    print(f"Puerto USB detectado: {port or 'NINGUNO'}")
    return 0 if port else 1


if __name__ == "__main__":
    sys.exit(main())
