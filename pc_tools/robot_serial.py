"""
robot_serial.py
Utilidad portable para auto-deteccion del Arduino Uno CH340 (VID 1A86, PID 7523)
y comunicacion serial / Bluetooth RFCOMM con el firmware unificado robot_kit_a.
"""

import argparse
import json
import math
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

# Tamano de arena y celda elegido en 01_compilar_y_subir_todo.bat o en las GUIs
ARENA_CONFIG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "arena_config.json")
ARENA_PRESETS: List[Tuple[int, str]] = [(100, "1 x 1 m"), (200, "2 x 2 m"), (300, "3 x 3 m")]
CELL_PRESETS: List[float] = [20.0, 25.0, 30.0, 40.0]


def load_arena_config(default_cm: int = 200) -> int:
    """Lee arena_cm desde pc_tools/arena_config.json."""
    try:
        with open(ARENA_CONFIG_PATH, "r", encoding="utf-8") as f:
            cm = int(json.load(f).get("arena_cm", default_cm))
        return max(90, min(300, cm))
    except (OSError, ValueError, TypeError, json.JSONDecodeError):
        return default_cm


def load_cell_config(default_cm: float = 30.0) -> float:
    """Lee cell_cm desde pc_tools/arena_config.json limitado a [15, 50] cm."""
    try:
        with open(ARENA_CONFIG_PATH, "r", encoding="utf-8") as f:
            cell = float(json.load(f).get("cell_cm", default_cm))
        return max(15.0, min(50.0, round(cell, 1)))
    except (OSError, ValueError, TypeError, json.JSONDecodeError):
        return default_cm


def save_arena_config(cm: int, cell_cm: Optional[float] = None) -> None:
    """Guarda pc_tools/arena_config.json conservando cell_cm si no se especifica."""
    clamped = max(90, min(300, int(cm)))
    label = f"{clamped / 100:g}x{clamped / 100:g} m"
    cell_val = load_cell_config() if cell_cm is None else max(15.0, min(50.0, round(float(cell_cm), 1)))
    try:
        with open(ARENA_CONFIG_PATH, "w", encoding="utf-8") as f:
            json.dump({"arena_cm": clamped, "label": label, "cell_cm": cell_val}, f)
    except OSError:
        pass


def compute_scaled_cell_ticks(
    old_cell_cm: float,
    new_cell_cm: float,
    old_fwd: float,
    old_rev: float,
    wheel_diam_cm: float = 6.5,
    use_change_edges: int = 1,
) -> Tuple[int, int]:
    """Escala ticksPerCellFwd/Rev proporcionalmente al cambiar cm por celda."""
    new_cell = max(15.0, min(50.0, float(new_cell_cm)))
    if old_cell_cm >= 5.0 and old_fwd >= 5 and old_rev >= 5:
        ratio = new_cell / float(old_cell_cm)
        new_fwd = int(round(float(old_fwd) * ratio))
        new_rev = int(round(float(old_rev) * ratio))
    else:
        edges = 40 if int(use_change_edges) else 20
        diam = wheel_diam_cm if wheel_diam_cm > 1.0 else 6.5
        cm_per_tick = (math.pi * diam) / float(edges)
        est = int(round(new_cell / cm_per_tick))
        new_fwd = est
        new_rev = est
    return max(10, min(300, new_fwd)), max(10, min(300, new_rev))


def parse_arena_arg(raw: str) -> Optional[int]:
    """Convierte '1'/'1x1'/'1x1m'/'100', '2'/'2x2'/'200', '3'/'3x3'/'300' o cm (90..300) a cm."""
    t = (raw or "").strip().lower().replace(" ", "")
    presets = {
        "1": 100, "1x1": 100, "1x1m": 100, "100": 100,
        "2": 200, "2x2": 200, "2x2m": 200, "200": 200,
        "3": 300, "3x3": 300, "3x3m": 300, "300": 300,
    }
    if t in presets:
        return presets[t]
    try:
        val = int(t)
        return val if 90 <= val <= 300 else None
    except ValueError:
        return None


def parse_status_line(line: str) -> Dict[str, str]:
    """'STATUS,pose=10:10:0,map=1,goal=1:10:10,d8=1,arena=200' -> dict."""
    out: Dict[str, str] = {}
    if not line or not line.startswith("STATUS,"):
        return out
    for item in line.split(",")[1:]:
        if "=" in item:
            k, v = item.split("=", 1)
            out[k.strip()] = v.strip()
    return out

_MAC_RE = re.compile(r"^([0-9A-Fa-f]{2}[:-]){5}[0-9A-Fa-f]{2}$")
_RFCOMM_URL_RE = re.compile(
    r"^rfcomm://([0-9A-Fa-f]{2}(?:[:-][0-9A-Fa-f]{2}){5})(?::(\d+))?$",
    re.IGNORECASE,
)


def _normalize_mac(mac: str) -> str:
    """Normaliza cualquier MAC de 12 digitos hexadecimales al formato AA:BB:CC:DD:EE:FF."""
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
    """Detecta si un puerto COM/tty corresponde a un perfil serie Bluetooth (SPP/RFCOMM)."""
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
    """Cliente de comunicacion unificado para puerto serie USB (115200) y socket BT RFCOMM (9600)."""

    def __init__(
        self,
        port: Optional[str] = None,
        baud: Optional[int] = None,
        timeout: float = 1.0,
    ):
        """Prepara el transporte detectado (CH340 o RFCOMM) sin abrir aun la conexion."""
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
        """Descarta bytes residuales acumulados en el socket RFCOMM tras abrir enlace."""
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
        """Abre USB o RFCOMM, espera reinicio del bootloader si aplica y valida con PING/PONG."""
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
        """Cierra el transporte actual y reabre la conexion con el robot."""
        self.close()
        return self.connect()

    def close(self) -> None:
        """Libera el puerto serie o socket RFCOMM y limpia el buffer de recepcion."""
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
        """Envia un comando ASCII terminado en '\\n' protegido con lock de escritura."""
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
        """Lee una linea completa ('\\n') desde socket RFCOMM con select o desde pyserial."""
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
        """Envia un comando y espera la primera linea que comience con 'prefix'."""
        self.send_line(cmd)
        t0 = time.time()
        while time.time() - t0 < timeout:
            line = self.read_line(timeout=0.25)
            if line and line.startswith(prefix):
                return line
        return None

    def collect_until_prefix(self, cmd: str, end_prefixes: Tuple[str, ...], timeout: float = 6.0) -> List[str]:
        """Envia un comando y acumula lineas hasta recibir cualquiera de 'end_prefixes'."""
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
        """Solicita GET_CFG y devuelve un diccionario con todos los parametros de calibracion."""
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
        """Actualiza un parametro en RAM del firmware mediante SET_CFG."""
        resp = self.send_and_wait_prefix(f"SET_CFG,{key},{value}", "SET_OK,", timeout=1.5)
        return resp is not None

    def save_config(self) -> bool:
        """Persiste en EEPROM (0x000) la configuracion actual con CRC-8."""
        resp = self.send_and_wait_prefix("SAVE_CFG", "SAVE_CFG_OK", timeout=2.0)
        return resp is not None

    def dump_map(self) -> dict:
        """Descarga la rejilla 21x21 desde EEPROM (DUMP_MAP) y la parsea a diccionario."""
        lines = self.collect_until_prefix("DUMP_MAP", ("MAP_END",), timeout=6.0)
        return parse_map_lines(lines)

    def get_status(self) -> Optional[str]:
        """Solicita la linea STATUS actual (pose, validez de mapa/meta, D8 y arena)."""
        return self.send_and_wait_prefix("STATUS", "STATUS,", timeout=2.5)

    def get_arena(self) -> Optional[int]:
        """Arena actual en cm (None si el firmware es anterior y no la reporta)."""
        st = parse_status_line(self.get_status() or "")
        try:
            return int(st["arena"]) if "arena" in st else None
        except ValueError:
            return None

    def set_arena(self, cm: int) -> Optional[int]:
        """Fija el tamano maximo de arena activo en cm (90..300) mediante SET_ARENA."""
        resp = self.send_and_wait_prefix(f"SET_ARENA,{int(cm)}", "ARENA_OK,", timeout=3.0)
        if not resp:
            return None
        try:
            return int(resp.split(",")[1])
        except (IndexError, ValueError):
            return None

    def test_eeprom(self) -> Optional[Dict[str, bool]]:
        """Consulta TEST_EEPROM y devuelve {'calib': bool, 'map': bool, 'goal': bool}."""
        resp = self.send_and_wait_prefix("TEST_EEPROM", "EEPROM_STATUS,", timeout=2.5)
        if not resp:
            return None
        res: Dict[str, bool] = {}
        for item in resp.split(",")[1:]:
            if "=" in item:
                k, v = item.split("=", 1)
                res[k.strip()] = (v.strip() == "1")
        return res if res else None

    def set_cell_size_cm(
        self,
        cell_cm: float,
        auto_scale_ticks: bool = True,
        save_eeprom: bool = True,
    ) -> Optional[Dict[str, float]]:
        """Fija cellSizeCm (15..50), auto-escala ticksPerCellFwd/Rev y opcionalmente guarda EEPROM."""
        target_cm = max(15.0, min(50.0, round(float(cell_cm), 1)))
        cfg = self.get_config() if auto_scale_ticks else {}
        old_cell = float(cfg.get("cellSizeCm", 30.0))
        old_fwd = float(cfg.get("ticksPerCellFwd", 58))
        old_rev = float(cfg.get("ticksPerCellRev", 58))

        if cfg and abs(old_cell - target_cm) < 0.05:
            return {
                "cellSizeCm": old_cell,
                "ticksPerCellFwd": int(round(old_fwd)),
                "ticksPerCellRev": int(round(old_rev)),
                "saved": False,
                "unchanged": True,
            }

        new_fwd, new_rev = compute_scaled_cell_ticks(
            old_cell,
            target_cm,
            old_fwd,
            old_rev,
            float(cfg.get("wheelDiameterCm", 6.5)),
            int(round(cfg.get("useChangeEdges", 1))),
        )
        if not self.set_config("cellSizeCm", target_cm):
            return None
        if auto_scale_ticks:
            self.set_config("ticksPerCellFwd", new_fwd)
            self.set_config("ticksPerCellRev", new_rev)
        saved = self.save_config() if save_eeprom else False
        return {
            "cellSizeCm": target_cm,
            "ticksPerCellFwd": new_fwd if auto_scale_ticks else int(round(old_fwd)),
            "ticksPerCellRev": new_rev if auto_scale_ticks else int(round(old_rev)),
            "saved": saved,
            "unchanged": False,
        }

    def get_pose(self) -> Optional[Tuple[int, int, int]]:
        """Consulta la pose discreta actual (x, y, dir) del robot."""
        resp = self.send_and_wait_prefix("GET_POSE", "POSE,", timeout=2.5)
        if not resp:
            return None
        parts = resp.split(",")
        if len(parts) >= 4:
            return int(parts[1]), int(parts[2]), int(parts[3])
        return None

    def stop(self) -> Optional[str]:
        """Envia paro de emergencia STOP y espera confirmacion STOP_OK."""
        return self.send_and_wait_prefix("STOP", "STOP_OK", timeout=2.0)

    def set_goal(self, gx: int, gy: int) -> List[str]:
        """Guarda meta (gx, gy) en EEPROM y solicita planificacion A* sin ejecutar movimiento."""
        return self.collect_until_prefix(
            f"SET_GOAL,{gx},{gy}", ("PATH_OK,", "PATH_UNREACHABLE,", "ERR,"), timeout=4.0
        )

    def goto(self, gx: int, gy: int, timeout: float = 120.0) -> List[str]:
        """Ordena navegar autonomamente con A* hacia (gx, gy) hasta concluir o abortar."""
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
    """Interfaz CLI rapida de diagnostico para scripts .bat (--detect-port, --status, --list)."""
    parser = argparse.ArgumentParser(description="Utilidad serial/RFCOMM para Robot Kit A LaVIRIA")
    parser.add_argument("--detect-port", action="store_true", help="Imprime el puerto USB detectado y sale")
    parser.add_argument("--list", action="store_true", help="Lista puertos USB y transportes Bluetooth")
    parser.add_argument("--status", action="store_true", help="Conecta, imprime PING/STATUS (incluye arena) y sale")
    parser.add_argument("--set-cell-cm", type=float, default=None, help="Fija cm por celda (15..50) y auto-escala ticks en EEPROM")
    parser.add_argument("--port", type=str, default=None, help="Puerto o rfcomm://MAC (por defecto auto-deteccion USB)")
    args = parser.parse_args()

    if args.status or args.set_cell_cm is not None:
        try:
            rs = RobotSerial(port=args.port)
            sketch = rs.connect()
            cell_res = None
            if args.set_cell_cm is not None:
                cell_res = rs.set_cell_size_cm(args.set_cell_cm, auto_scale_ticks=True, save_eeprom=True)
            status = rs.get_status() or ""
            rs.close()
        except Exception as e:
            print(f"[ERROR] {e}")
            return 1
        st = parse_status_line(status)
        print(f"[OK] Firmware: {sketch}")
        print(f"     {status or 'STATUS sin respuesta'}")
        if "arena" in st:
            cm = int(st["arena"])
            print(f"     Arena activa en el robot: {cm} cm = {cm / 100:g} x {cm / 100:g} m")
        if cell_res is not None:
            print(
                f"     Celda activa: {cell_res['cellSizeCm']:g} cm | "
                f"Ticks F/B: {int(cell_res['ticksPerCellFwd'])}/{int(cell_res['ticksPerCellRev'])} "
                f"({'sin cambios' if cell_res.get('unchanged') else ('EEPROM OK' if cell_res.get('saved') else 'RAM')})"
            )
        return 0 if status else 1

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
