"""
bt_rfcomm_nav.py
Cliente RFCOMM (Bluetooth HC-05) para enviar coordenadas de destino, explorar
y supervisar la navegacion del robot Kit A LaVIRIA desde la computadora.

Soporta:
  - Windows: conexion directa por socket RFCOMM ('rfcomm://AA:BB:CC:DD:EE:FF' o '--mac')
             o puerto COM Bluetooth saliente ('--port COMx').
  - Linux:   socket RFCOMM ('--mac') o dispositivo serie '/dev/rfcomm0' ('--port /dev/rfcomm0').
"""

import argparse
import ctypes
import platform
import sys
import time
from typing import List, Optional, Tuple

from robot_serial import (
    RobotSerial,
    list_bluetooth_rfcomm_devices,
    list_bluetooth_serial_ports,
    list_candidate_ports,
    parse_arena_arg,
    parse_rfcomm_target,
    save_arena_config,
)

_ANSI_ENABLED = False
_CODES = {
    "reset": "\033[0m",
    "bold": "\033[1m",
    "dim": "\033[2m",
    "cyan": "\033[96m",
    "blue": "\033[94m",
    "green": "\033[92m",
    "yellow": "\033[93m",
    "red": "\033[91m",
    "white": "\033[97m",
    "gray": "\033[90m",
}


def init_console_colors(no_color: bool = False) -> bool:
    """Habilita secuencias ANSI en Windows/Linux si stdout es una terminal."""
    global _ANSI_ENABLED
    if no_color or not sys.stdout.isatty():
        _ANSI_ENABLED = False
        return False
    if platform.system() == "Windows":
        try:
            k32 = ctypes.windll.kernel32
            handle = k32.GetStdHandle(-11)  # STD_OUTPUT_HANDLE
            mode = ctypes.c_ulong()
            if k32.GetConsoleMode(handle, ctypes.byref(mode)):
                k32.SetConsoleMode(handle, mode.value | 0x0004)  # ENABLE_VIRTUAL_TERMINAL_PROCESSING
                _ANSI_ENABLED = True
                return True
        except Exception:
            _ANSI_ENABLED = False
            return False
    _ANSI_ENABLED = True
    return True


def c(text: str, *styles: str) -> str:
    """Envuelve texto con codigos ANSI cuando la consola soporta color."""
    if not _ANSI_ENABLED or not styles:
        return text
    prefix = "".join(_CODES.get(s, "") for s in styles)
    return f"{prefix}{text}{_CODES['reset']}" if prefix else text


def format_rx_line(line: str) -> str:
    """Colorea una linea recibida del robot segun severidad o tipo de evento."""
    up = line.upper()
    if any(k in up for k in ("ERR,", "ABORT", "STALL", "UNREACHABLE")):
        return c(f"<< {line}", "red", "bold")
    if any(k in up for k in ("BLOCKED", "AVISO", "PAUSED")):
        return c(f"<< {line}", "yellow")
    if any(k in up for k in ("ARRIVED", "DONE", "PATH_OK", "ARENA_OK", "CLEAR_MAP_OK", "STOP_OK", "[OK]")):
        return c(f"<< {line}", "green", "bold")
    if up.startswith(("STEP,", "NAV_STEP,", "SENSE,", "POSE,")):
        return c(f"<< {line}", "cyan")
    return f"<< {line}"


def print_banner(target: Optional[str] = None, sketch: Optional[str] = None, status: Optional[str] = None) -> None:
    """Imprime cabecera de sesion Bluetooth RFCOMM con enlace, firmware y estado."""
    line = "=" * 62
    print(c(line, "blue", "bold"))
    print(c("  Kit A LaVIRIA · UGTO — Consola Bluetooth HC-05 RFCOMM", "white", "bold"))
    if target:
        print(f"  Enlace   : {c(target, 'cyan')}")
    if sketch:
        print(f"  Firmware : {c(sketch, 'green', 'bold')}")
    if status:
        print(f"  Estado   : {c(status, 'dim')}")
    print(c(line, "blue", "bold"))


def print_command_help() -> None:
    """Muestra la tabla resumida de comandos interactivos para el usuario."""
    print(c("\nComandos disponibles:", "white", "bold"))
    rows = [
        ("Navegacion A*", "x,y  |  goto X Y  |  goto_cm X Y  |  goto_rel dX dY  |  home"),
        ("Mapeo y Arena", "explore  |  map  |  arena [1|2|3|1x1|2x2|3x3|cm]  |  cell [15..50]"),
        ("Calibracion", "align (pared)  |  autocal (giros 90)  |  eeprom (CRC)"),
        ("Control/Pose", "pose  |  reset_pose  |  status  |  stop  |  help  |  quit"),
    ]
    for grp, cmds in rows:
        print(f"  {c(f'{grp:<14}', 'cyan', 'bold')} {cmds}")
    print()


def print_scan() -> None:
    """Escanea y lista dispositivos BT RFCOMM emparejados, SPP y puertos USB."""
    print(c("=== Dispositivos Bluetooth Emparejados (RFCOMM) ===", "cyan", "bold"))
    bt_devs = list_bluetooth_rfcomm_devices()
    if bt_devs:
        for dev, desc in bt_devs:
            print(f"  {c(dev, 'green')}  ->  {desc}")
    else:
        print(c("  (ninguno detectado)", "gray"))

    print(c("\n=== Puertos Bluetooth SPP / /dev/rfcomm* ===", "cyan", "bold"))
    bt_ports = list_bluetooth_serial_ports()
    if bt_ports:
        for dev, desc in bt_ports:
            print(f"  {c(dev, 'green')}  ->  {desc}")
    else:
        print(c("  (ninguno detectado)", "gray"))

    print(c("\n=== Puertos USB Serial ===", "cyan", "bold"))
    usb_ports = list_candidate_ports()
    if usb_ports:
        for dev, desc in usb_ports:
            print(f"  {c(dev, 'yellow')}  ->  {desc}")
    else:
        print(c("  (ninguno detectado)", "gray"))


def resolve_target(args: argparse.Namespace) -> Optional[str]:
    """Resuelve el destino Bluetooth (--mac, --port o seleccion interactiva)."""
    if args.mac:
        parsed = parse_rfcomm_target(args.mac)
        if not parsed:
            raise ValueError(f"MAC Bluetooth invalida: {args.mac}")
        mac, _ = parsed
        return f"rfcomm://{mac}:{args.channel}"

    if args.port:
        return args.port

    bt_devs = list_bluetooth_rfcomm_devices()
    bt_ports = list_bluetooth_serial_ports()
    options: List[Tuple[str, str]] = bt_devs + bt_ports

    if not options:
        print(c("No se detectaron dispositivos Bluetooth emparejados ni puertos RFCOMM.", "yellow"))
        manual = input("Ingresa MAC Bluetooth (AA:BB:CC:DD:EE:FF) o puerto (/dev/rfcomm0 / COMx): ").strip()
        if not manual:
            return None
        parsed = parse_rfcomm_target(manual)
        if parsed:
            return f"rfcomm://{parsed[0]}:{args.channel}"
        return manual

    # Prioriza modulos HC-05/HC-06 cuando se ejecutan comandos directos por CLI
    hc_matches = [t for t in options if any(k in t[1].upper() for k in ("HC-05", "HC05", "HC-06", "HC06", "ROBOT"))]
    if len(hc_matches) == 1 and (
        args.goto is not None or args.goto_cm is not None or args.explore or args.dump_map or args.autocal or args.arena is not None or args.cell_cm is not None
    ):
        return hc_matches[0][0]

    print(c("Selecciona el destino Bluetooth RFCOMM:", "white", "bold"))
    for idx, (target, desc) in enumerate(options, start=1):
        print(f"  [{c(str(idx), 'cyan')}] {target}  ({desc})")
    choice = input("Numero (o escribe MAC / puerto directo) [1]: ").strip()
    if not choice:
        return options[0][0]
    if choice.isdigit():
        idx = int(choice) - 1
        if 0 <= idx < len(options):
            return options[idx][0]
    parsed = parse_rfcomm_target(choice)
    if parsed:
        return f"rfcomm://{parsed[0]}:{args.channel}"
    return choice


def stream_command(robot: RobotSerial, cmd: str, end_prefixes: Tuple[str, ...], timeout: float = 600.0) -> None:
    """Envia un comando largo y muestra eventos en vivo hasta recibir prefijo terminal o Ctrl+C."""
    print(c(f">> {cmd}", "cyan", "bold"))
    robot.send_line(cmd)
    t0 = time.time()
    last_rx = t0
    try:
        while time.time() - t0 < timeout:
            # Corta si pasan 45 s sin ningun paquete para evitar bloqueos silenciosos
            if time.time() - last_rx >= 45.0:
                print(c("[AVISO] Sin respuesta del robot durante 45 s.", "yellow"))
                break
            line = robot.read_line(timeout=0.3)
            if not line:
                continue
            last_rx = time.time()
            print(format_rx_line(line))
            if any(line.startswith(p) for p in end_prefixes):
                break
    except KeyboardInterrupt:
        print(c("\n[!] Interrupcion detectada: enviando STOP al robot...", "yellow", "bold"))
        try:
            resp = robot.stop()
            if resp:
                print(format_rx_line(resp))
        except Exception:
            pass


def _style_grid_char(ch: str) -> str:
    """Asigna color ANSI a cada simbolo de celda del mapa ASCII."""
    if ch == "V":
        return c(" V", "green", "bold")
    if ch == "#":
        return c(" #", "red", "bold")
    if ch == ".":
        return c(" .", "white")
    if ch == "G":
        return c(" G", "yellow", "bold")
    if ch == "S":
        return c(" S", "cyan", "bold")
    return c(" ?", "gray")


def format_ascii_map_lines(data: dict) -> List[str]:
    """Renderiza el mapa 21x21 recortado al bounding box activo con eje Y hacia arriba."""
    lines = [
        c(
            f"Mapa valido={'SI' if data['valid'] else 'NO'} | "
            f"celda={data['cell_mm']/10.0:.1f} cm | "
            f"inicio=({data['start_x']},{data['start_y']},dir={data['start_dir']}) | "
            f"goal=({data['goal_x']},{data['goal_y']},valid={data['goal_valid']})",
            "white",
            "bold",
        )
    ]
    grid = data.get("grid") or []
    if not grid:
        lines.append(c("(mapa vacio)", "gray"))
        return lines

    x0 = max(0, min(data["min_x"], data["start_x"]) - 1)
    x1 = min(data["width"] - 1, max(data["max_x"], data["start_x"]) + 1)
    y0 = max(0, min(data["min_y"], data["start_y"]) - 1)
    y1 = min(data["height"] - 1, max(data["max_y"], data["start_y"]) + 1)
    lines.append("    " + " ".join(c(f"{x:2d}", "gray") for x in range(x0, x1 + 1)))

    gx, gy, gval = data.get("goal_x"), data.get("goal_y"), data.get("goal_valid")
    sx, sy = data.get("start_x"), data.get("start_y")
    for y in range(y1, y0 - 1, -1):
        cells = []
        for x in range(x0, x1 + 1):
            ch = grid[y][x]
            if gval and x == gx and y == gy:
                ch = "G"
            elif x == sx and y == sy and ch == "V":
                ch = "S"
            cells.append(_style_grid_char(ch))
        lines.append(c(f"{y:2d}: ", "gray") + " ".join(cells))

    lines.append(
        f"  Leyenda: {c('S', 'cyan', 'bold')}=Inicio  {c('V', 'green', 'bold')}=Visitada  "
        f"{c('.', 'white')}=Libre  {c('#', 'red', 'bold')}=Ocupada  "
        f"{c('?', 'gray')}=Desconocida  {c('G', 'yellow', 'bold')}=Meta"
    )
    return lines


def print_ascii_map(robot: RobotSerial) -> None:
    """Descarga el mapa almacenado en EEPROM (DUMP_MAP) y lo imprime en consola."""
    data = robot.dump_map()
    for ln in format_ascii_map_lines(data):
        print(ln)


def interactive_loop(robot: RobotSerial) -> None:
    """Bucle REPL interactivo para explorar, configurar arena/celda y enviar metas A*."""
    print_command_help()

    nav_ends = ("NAV_ARRIVED,", "NAV_ABORT,", "NAV_PAUSED_D8", "PATH_UNREACHABLE,", "ERR,")
    exp_ends = ("EXPLORE_DONE,", "EXPLORE_ABORT", "EXPLORE_PAUSED_D8", "EXPLORE_STOPPED_SERIAL", "ERR,")

    while True:
        try:
            prompt = c("bt-rfcomm> ", "cyan", "bold")
            raw = input(prompt).strip()
        except (EOFError, KeyboardInterrupt):
            print("\nSaliendo...")
            break
        if not raw:
            continue
        low = raw.lower()
        if low in ("quit", "exit", "q"):
            break
        if low in ("help", "?"):
            print_command_help()
            continue
        if low == "map":
            print_ascii_map(robot)
            continue
        if low == "explore":
            stream_command(robot, "START_EXPLORE", exp_ends, timeout=600.0)
            continue
        if low == "home":
            stream_command(robot, "HOME", nav_ends, timeout=180.0)
            continue
        if low == "pose":
            resp = robot.send_and_wait_prefix("GET_POSE", "POSE,", timeout=2.5)
            print(format_rx_line(resp) if resp else c("<< SIN RESPUESTA", "yellow"))
            continue
        if low == "reset_pose":
            resp = robot.send_and_wait_prefix("RESET_POSE", "POSE,", timeout=2.5)
            print(format_rx_line(resp) if resp else c("<< SIN RESPUESTA", "yellow"))
            continue
        if low == "eeprom":
            st = robot.test_eeprom()
            if st is None:
                print(c("<< EEPROM: SIN RESPUESTA", "yellow"))
            else:
                print(c(f"<< EEPROM CRC -> calib={st.get('calib')} map={st.get('map')} goal={st.get('goal')}", "green"))
            continue
        if low == "arena":
            resp = robot.send_and_wait_prefix("SET_ARENA", "ARENA_OK,", timeout=2.5)
            print(format_rx_line(resp) if resp else c("<< SIN RESPUESTA", "yellow"))
            continue
        if low == "cell":
            cfg = robot.get_config()
            if cfg:
                print(c(
                    f"<< cellSizeCm={cfg.get('cellSizeCm', 30):g} cm | "
                    f"ticksFwd={int(round(cfg.get('ticksPerCellFwd', 58)))} | "
                    f"ticksRev={int(round(cfg.get('ticksPerCellRev', 58)))}",
                    "cyan",
                ))
            else:
                print(c("<< SIN RESPUESTA", "yellow"))
            continue
        if low == "status":
            resp = robot.get_status()
            print(format_rx_line(resp) if resp else c("<< SIN RESPUESTA", "yellow"))
            continue
        if low == "stop":
            resp = robot.stop()
            print(format_rx_line(resp) if resp else c("<< SIN RESPUESTA", "yellow"))
            continue
        if low == "align":
            stream_command(robot, "ALIGN_WALL", ("ALIGN_DONE,", "ERR,"), timeout=10.0)
            continue
        if low == "autocal":
            stream_command(robot, "AUTOCAL_TURN", ("AUTOCAL_DONE,", "AUTOCAL_ERR,", "ERR,"), timeout=90.0)
            continue

        # Atajo numerico directo "X,Y" o "X Y" -> GOTO,X,Y
        parts = raw.replace(",", " ").split()
        if len(parts) == 2 and parts[0].isdigit() and parts[1].isdigit():
            stream_command(robot, f"GOTO,{parts[0]},{parts[1]}", nav_ends, timeout=180.0)
            continue
        if parts[0].lower() == "arena" and len(parts) == 2:
            cm = parse_arena_arg(parts[1])
            if cm is None:
                print(c("[ERROR] Arena invalida. Usa 1/1x1, 2/2x2, 3/3x3 o 90..300 cm.", "red"))
                continue
            applied = robot.set_arena(cm)
            if applied is not None:
                save_arena_config(applied)
                print(format_rx_line(f"ARENA_OK,{applied} ({applied / 100:g} x {applied / 100:g} m)"))
            else:
                print(c("<< SIN RESPUESTA", "yellow"))
            continue
        if parts[0].lower() == "cell" and len(parts) == 2:
            try:
                val = float(parts[1])
            except ValueError:
                print(c("[ERROR] Valor invalido. Usa cell <15..50>.", "red"))
                continue
            res = robot.set_cell_size_cm(val, auto_scale_ticks=True, save_eeprom=True)
            if res is not None:
                from robot_serial import load_arena_config
                save_arena_config(load_arena_config(), cell_cm=res["cellSizeCm"])
                print(c(
                    f"<< [OK] Celda={res['cellSizeCm']:g} cm | "
                    f"Ticks F/B={int(res['ticksPerCellFwd'])}/{int(res['ticksPerCellRev'])}",
                    "green",
                ))
            else:
                print(c("<< SIN RESPUESTA", "yellow"))
            continue
        if parts[0].lower() == "goto" and len(parts) == 3:
            stream_command(robot, f"GOTO,{parts[1]},{parts[2]}", nav_ends, timeout=180.0)
            continue
        if parts[0].lower() == "goto_cm" and len(parts) == 3:
            stream_command(robot, f"GOTO_CM,{parts[1]},{parts[2]}", nav_ends, timeout=180.0)
            continue
        if parts[0].lower() == "goto_rel" and len(parts) == 3:
            stream_command(robot, f"GOTO_REL,{parts[1]},{parts[2]}", nav_ends, timeout=180.0)
            continue

        # Comando no reconocido como alias local: se reenvia crudo al firmware
        robot.send_line(raw)
        while True:
            ln = robot.read_line(timeout=0.6)
            if not ln:
                break
            print(format_rx_line(ln))


def main() -> int:
    """Punto de entrada CLI: parsea argumentos, conecta RFCOMM y despacha la accion."""
    parser = argparse.ArgumentParser(description="Control y navegacion RFCOMM (HC-05) para Robot Kit A LaVIRIA")
    parser.add_argument("--scan", action="store_true", help="Escanea dispositivos BT RFCOMM y puertos disponibles")
    parser.add_argument("--mac", type=str, help="Direccion MAC del HC-05 (ej. 98:D3:31:F5:12:34)")
    parser.add_argument("--port", type=str, help="Puerto serial RFCOMM (/dev/rfcomm0, COM7, o rfcomm://MAC)")
    parser.add_argument("--channel", type=int, default=1, help="Canal RFCOMM (por defecto 1)")
    parser.add_argument("--goto", nargs=2, type=int, metavar=("X", "Y"), help="Enviar coordenada de celda (X Y)")
    parser.add_argument("--goto-cm", nargs=2, type=float, metavar=("X_CM", "Y_CM"), help="Enviar destino relativo en cm")
    parser.add_argument("--explore", action="store_true", help="Iniciar exploracion autonoma")
    parser.add_argument("--arena", type=str, help="Fijar arena (1/1x1, 2/2x2, 3/3x3 o cm) antes de ejecutar")
    parser.add_argument("--cell-cm", type=float, default=None, help="Fijar cm por celda (15..50) y auto-escalar ticks")
    parser.add_argument("--autocal", action="store_true", help="Auto-calibrar giros 90 frente a una pared y guardar EEPROM")
    parser.add_argument("--dump-map", action="store_true", help="Descargar e imprimir mapa desde EEPROM")
    parser.add_argument("--no-color", action="store_true", help="Desactivar colores ANSI en terminal")
    args = parser.parse_args()

    init_console_colors(no_color=args.no_color)

    arena_cm: Optional[int] = None
    if args.arena:
        arena_cm = parse_arena_arg(args.arena)
        if arena_cm is None:
            print(c(f"[ERROR] Arena invalida: {args.arena}. Usa 1/1x1, 2/2x2, 3/3x3 o 90..300 cm.", "red"))
            return 1

    if args.scan:
        print_banner()
        print_scan()
        return 0

    try:
        target = resolve_target(args)
    except ValueError as e:
        print(c(f"[ERROR] {e}", "red"))
        return 1

    if not target:
        print(c("No se selecciono ningun destino Bluetooth.", "yellow"))
        return 1

    print(c(f"Conectando a {target} ...", "cyan"))
    robot = RobotSerial(port=target)
    try:
        sketch = robot.connect()
        status = robot.get_status()
        print_banner(target=target, sketch=sketch, status=status)

        if arena_cm is not None:
            applied = robot.set_arena(arena_cm)
            if applied is not None:
                save_arena_config(applied)
                print(format_rx_line(f"ARENA_OK,{applied} ({applied / 100:g} x {applied / 100:g} m)"))

        if args.cell_cm is not None:
            res = robot.set_cell_size_cm(args.cell_cm, auto_scale_ticks=True, save_eeprom=True)
            if res is not None:
                from robot_serial import load_arena_config
                save_arena_config(arena_cm or load_arena_config(), cell_cm=res["cellSizeCm"])
                print(c(
                    f"<< [OK] Celda={res['cellSizeCm']:g} cm | "
                    f"Ticks F/B={int(res['ticksPerCellFwd'])}/{int(res['ticksPerCellRev'])}",
                    "green",
                ))

        nav_ends = ("NAV_ARRIVED,", "NAV_ABORT,", "NAV_PAUSED_D8", "PATH_UNREACHABLE,", "ERR,")
        exp_ends = ("EXPLORE_DONE,", "EXPLORE_ABORT", "EXPLORE_PAUSED_D8", "EXPLORE_STOPPED_SERIAL", "ERR,")

        if args.dump_map:
            print_ascii_map(robot)
        elif args.explore:
            stream_command(robot, "START_EXPLORE", exp_ends, timeout=600.0)
        elif args.autocal:
            stream_command(robot, "AUTOCAL_TURN", ("AUTOCAL_DONE,", "AUTOCAL_ERR,", "ERR,"), timeout=90.0)
        elif args.goto is not None:
            gx, gy = args.goto
            stream_command(robot, f"GOTO,{gx},{gy}", nav_ends, timeout=180.0)
        elif args.goto_cm is not None:
            xcm, ycm = args.goto_cm
            stream_command(robot, f"GOTO_CM,{xcm},{ycm}", nav_ends, timeout=180.0)
        elif arena_cm is not None or args.cell_cm is not None:
            pass
        else:
            interactive_loop(robot)
        return 0
    except Exception as e:
        print(c(f"[ERROR] {e}", "red", "bold"))
        return 1
    finally:
        robot.close()


if __name__ == "__main__":
    sys.exit(main())
