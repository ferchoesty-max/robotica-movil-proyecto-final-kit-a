"""
robot_serial.py
Utilidad portable para auto-deteccion del Arduino Uno CH340 (VID 1A86, PID 7523)
y comunicacion serial estructurada a 115200 baudios con los 3 sketches de Kit A.
"""

import argparse
import sys
import time
from typing import Dict, List, Optional, Tuple

import serial
import serial.tools.list_ports

CH340_VID = 0x1A86
CH340_PID = 0x7523
DEFAULT_BAUD = 115200


def list_candidate_ports() -> List[Tuple[str, str]]:
    """Devuelve lista de (device, description) priorizando CH340."""
    ports = list(serial.tools.list_ports.comports())
    preferred = []
    others = []
    for p in ports:
        desc = f"{p.description or ''} ({p.manufacturer or ''})".strip()
        if p.vid == CH340_VID and p.pid == CH340_PID:
            preferred.append((p.device, desc))
        elif "CH340" in (p.description or "").upper() or "ARDUINO" in (p.description or "").upper():
            preferred.append((p.device, desc))
        else:
            others.append((p.device, desc))
    return preferred + others


def detect_robot_port() -> Optional[str]:
    """Detecta automaticamente el puerto del Arduino Uno CH340."""
    candidates = list_candidate_ports()
    return candidates[0][0] if candidates else None


class RobotSerial:
    def __init__(self, port: Optional[str] = None, baud: int = DEFAULT_BAUD, timeout: float = 1.0):
        self.port_name = port or detect_robot_port()
        if not self.port_name:
            raise RuntimeError("No se detecto ningun puerto serie (verifica el cable USB del robot).")
        self.baud = baud
        self.timeout = timeout
        self.ser: Optional[serial.Serial] = None
        self.sketch_id: str = ""

    def connect(self, wait_reset: float = 2.2) -> str:
        self.ser = serial.Serial(self.port_name, self.baud, timeout=self.timeout)
        time.sleep(wait_reset)
        self.ser.reset_input_buffer()
        resp = self.send_and_wait_prefix("PING", "PONG,", timeout=2.5)
        if not resp:
            # Segundo intento por si el sketch estaba imprimiendo READY
            self.ser.reset_input_buffer()
            resp = self.send_and_wait_prefix("PING", "PONG,", timeout=2.5)
        if not resp:
            raise RuntimeError(f"El robot en {self.port_name} no respondio al comando PING.")
        self.sketch_id = resp.split(",", 1)[1].strip() if "," in resp else resp
        return self.sketch_id

    def close(self) -> None:
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def send_line(self, cmd: str) -> None:
        if not self.ser or not self.ser.is_open:
            raise RuntimeError("Puerto serial no conectado.")
        self.ser.write((cmd.strip() + "\n").encode("ascii", errors="ignore"))
        self.ser.flush()

    def read_line(self, timeout: Optional[float] = None) -> Optional[str]:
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
        lines = self.collect_until_prefix("GET_CFG", ("CFG_END",), timeout=3.0)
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
        lines = self.collect_until_prefix("DUMP_MAP", ("MAP_END",), timeout=4.0)
        return parse_map_lines(lines)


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
        "grid": [],
    }
    rows: Dict[int, str] = {}
    for ln in lines:
        if ln.startswith("MAP_META,"):
            p = ln.split(",")
            if len(p) >= 12:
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
    parser = argparse.ArgumentParser(description="Utilidad serial para Robot Kit A LaVIRIA")
    parser.add_argument("--detect-port", action="store_true", help="Imprime el puerto COM detectado y sale")
    parser.add_argument("--list", action="store_true", help="Lista puertos candidatos")
    args = parser.parse_args()

    if args.list:
        for dev, desc in list_candidate_ports():
            print(f"{dev}: {desc}")
        return 0

    if args.detect_port:
        port = detect_robot_port()
        if port:
            print(port)
            return 0
        return 1

    port = detect_robot_port()
    print(f"Puerto detectado: {port or 'NINGUNO'}")
    return 0 if port else 1


if __name__ == "__main__":
    sys.exit(main())
