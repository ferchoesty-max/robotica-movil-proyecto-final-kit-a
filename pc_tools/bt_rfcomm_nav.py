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
import sys
from typing import List, Optional, Tuple

from robot_serial import (
    RobotSerial,
    list_bluetooth_rfcomm_devices,
    list_bluetooth_serial_ports,
    list_candidate_ports,
    parse_rfcomm_target,
)


def print_scan() -> None:
    print("=== Dispositivos Bluetooth Emparejados (RFCOMM) ===")
    bt_devs = list_bluetooth_rfcomm_devices()
    if bt_devs:
        for dev, desc in bt_devs:
            print(f"  {dev}  ->  {desc}")
    else:
        print("  (ninguno detectado)")

    print("\n=== Puertos Bluetooth SPP / /dev/rfcomm* ===")
    bt_ports = list_bluetooth_serial_ports()
    if bt_ports:
        for dev, desc in bt_ports:
            print(f"  {dev}  ->  {desc}")
    else:
        print("  (ninguno detectado)")

    print("\n=== Puertos USB Serial ===")
    usb_ports = list_candidate_ports()
    if usb_ports:
        for dev, desc in usb_ports:
            print(f"  {dev}  ->  {desc}")
    else:
        print("  (ninguno detectado)")


def resolve_target(args: argparse.Namespace) -> Optional[str]:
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
        print("No se detectaron dispositivos Bluetooth emparejados ni puertos RFCOMM.")
        manual = input("Ingresa MAC Bluetooth (AA:BB:CC:DD:EE:FF) o puerto (/dev/rfcomm0 / COMx): ").strip()
        if not manual:
            return None
        parsed = parse_rfcomm_target(manual)
        if parsed:
            return f"rfcomm://{parsed[0]}:{args.channel}"
        return manual

    # Auto-seleccionar si hay exactamente un HC-05/HC-06 o un solo dispositivo Bluetooth
    hc_matches = [t for t in options if any(k in t[1].upper() for k in ("HC-05", "HC05", "HC-06", "HC06", "ROBOT"))]
    if len(hc_matches) == 1 and (
        args.goto is not None or args.goto_cm is not None or args.explore or args.dump_map or args.autocal
    ):
        return hc_matches[0][0]

    print("Selecciona el destino Bluetooth RFCOMM:")
    for idx, (target, desc) in enumerate(options, start=1):
        print(f"  [{idx}] {target}  ({desc})")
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
    print(f">> {cmd}")
    robot.send_line(cmd)
    import time

    t0 = time.time()
    last_rx = t0
    try:
        while time.time() - t0 < timeout:
            if time.time() - last_rx >= 45.0:
                print("[AVISO] Sin respuesta del robot durante 45 s.")
                break
            line = robot.read_line(timeout=0.3)
            if not line:
                continue
            last_rx = time.time()
            print(f"<< {line}")
            if any(line.startswith(p) for p in end_prefixes):
                break
    except KeyboardInterrupt:
        print("\n[!] Interrupcion detectada: enviando STOP al robot...")
        try:
            resp = robot.stop()
            if resp:
                print(f"<< {resp}")
        except Exception:
            pass


def print_ascii_map(robot: RobotSerial) -> None:
    data = robot.dump_map()
    print(
        f"Mapa valido={'SI' if data['valid'] else 'NO'} | "
        f"celda={data['cell_mm']/10.0:.1f} cm | "
        f"inicio=({data['start_x']},{data['start_y']},dir={data['start_dir']}) | "
        f"goal=({data['goal_x']},{data['goal_y']},valid={data['goal_valid']})"
    )
    grid = data["grid"]
    if not grid:
        print("(mapa vacio)")
        return
    x0 = max(0, min(data["min_x"], data["start_x"]) - 1)
    x1 = min(data["width"] - 1, max(data["max_x"], data["start_x"]) + 1)
    y0 = max(0, min(data["min_y"], data["start_y"]) - 1)
    y1 = min(data["height"] - 1, max(data["max_y"], data["start_y"]) + 1)
    header = "    " + " ".join(f"{x:2d}" for x in range(x0, x1 + 1))
    print(header)
    for y in range(y1, y0 - 1, -1):
        row = " ".join(f" {grid[y][x]}" for x in range(x0, x1 + 1))
        print(f"{y:2d}: {row}")


def interactive_loop(robot: RobotSerial) -> None:
    print("\nModo interactivo RFCOMM listo. Comandos:")
    print("  x,y            -> Envia GOTO,x,y (ej. 12,10)")
    print("  goto x y       -> Planifica y navega a celda (x,y)")
    print("  goto_cm x y    -> Navega por desplazamiento en cm desde inicio")
    print("  explore        -> Ejecuta exploracion autonoma y guarda EEPROM")
    print("  map            -> Descarga y muestra mapa en ASCII")
    print("  pose / home    -> Consulta pose actual / regresa al origen")
    print("  align / autocal-> Alinea frente a pared / autocalibra giros 90 en EEPROM")
    print("  arena <cm>     -> Limite del area de exploracion (ej. arena 200)")
    print("  status / stop  -> Estado general / paro de emergencia")
    print("  quit           -> Salir\n")

    nav_ends = ("NAV_ARRIVED,", "NAV_ABORT,", "NAV_PAUSED_D8", "PATH_UNREACHABLE,", "ERR,")
    exp_ends = ("EXPLORE_DONE,", "EXPLORE_ABORT", "EXPLORE_PAUSED_D8", "EXPLORE_STOPPED_SERIAL", "ERR,")

    while True:
        try:
            raw = input("bt-rfcomm> ").strip()
        except (EOFError, KeyboardInterrupt):
            print("\nSaliendo...")
            break
        if not raw:
            continue
        low = raw.lower()
        if low in ("quit", "exit", "q"):
            break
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
            print("<<", robot.send_and_wait_prefix("GET_POSE", "POSE,", timeout=2.5) or "SIN RESPUESTA")
            continue
        if low == "status":
            print("<<", robot.get_status() or "SIN RESPUESTA")
            continue
        if low == "stop":
            print("<<", robot.stop() or "SIN RESPUESTA")
            continue
        if low == "align":
            stream_command(robot, "ALIGN_WALL", ("ALIGN_DONE,", "ERR,"), timeout=10.0)
            continue
        if low == "autocal":
            stream_command(robot, "AUTOCAL_TURN", ("AUTOCAL_DONE,", "AUTOCAL_ERR,", "ERR,"), timeout=90.0)
            continue

        parts = raw.replace(",", " ").split()
        if len(parts) == 2 and parts[0].isdigit() and parts[1].isdigit():
            stream_command(robot, f"GOTO,{parts[0]},{parts[1]}", nav_ends, timeout=180.0)
            continue
        if parts[0].lower() == "arena" and len(parts) == 2:
            print("<<", robot.send_and_wait_prefix(f"SET_ARENA,{parts[1]}", "ARENA_OK,", timeout=3.0) or "SIN RESPUESTA")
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

        robot.send_line(raw)
        while True:
            ln = robot.read_line(timeout=0.6)
            if not ln:
                break
            print(f"<< {ln}")


def main() -> int:
    parser = argparse.ArgumentParser(description="Control y navegacion RFCOMM (HC-05) para Robot Kit A LaVIRIA")
    parser.add_argument("--scan", action="store_true", help="Escanea dispositivos BT RFCOMM y puertos disponibles")
    parser.add_argument("--mac", type=str, help="Direccion MAC del HC-05 (ej. 98:D3:31:F5:12:34)")
    parser.add_argument("--port", type=str, help="Puerto serial RFCOMM (/dev/rfcomm0, COM7, o rfcomm://MAC)")
    parser.add_argument("--channel", type=int, default=1, help="Canal RFCOMM (por defecto 1)")
    parser.add_argument("--goto", nargs=2, type=int, metavar=("X", "Y"), help="Enviar coordenada de celda (X Y)")
    parser.add_argument("--goto-cm", nargs=2, type=float, metavar=("X_CM", "Y_CM"), help="Enviar destino relativo en cm")
    parser.add_argument("--explore", action="store_true", help="Iniciar exploracion autonoma")
    parser.add_argument("--autocal", action="store_true", help="Auto-calibrar giros 90 frente a una pared y guardar EEPROM")
    parser.add_argument("--dump-map", action="store_true", help="Descargar e imprimir mapa desde EEPROM")
    args = parser.parse_args()

    if args.scan:
        print_scan()
        return 0

    try:
        target = resolve_target(args)
    except ValueError as e:
        print(f"[ERROR] {e}")
        return 1

    if not target:
        print("No se selecciono ningun destino Bluetooth.")
        return 1

    print(f"Conectando a {target} ...")
    robot = RobotSerial(port=target)
    try:
        sketch = robot.connect()
        print(f"[OK] Conectado a {target} | Firmware: {sketch}")
        status = robot.get_status()
        if status:
            print(f"<< {status}")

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
        else:
            interactive_loop(robot)
        return 0
    except Exception as e:
        print(f"[ERROR] {e}")
        return 1
    finally:
        robot.close()


if __name__ == "__main__":
    sys.exit(main())
