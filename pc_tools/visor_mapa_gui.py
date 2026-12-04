"""
visor_mapa_gui.py
Visor de mapa de rejilla de ocupacion (EEPROM) e interfaz interactiva de
exploracion, planificacion BFS y navegacion por coordenadas via USB o Bluetooth RFCOMM.
"""

import json
import os
import threading
import tkinter as tk
from datetime import datetime
from tkinter import messagebox, ttk
from typing import Optional

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from matplotlib.patches import FancyArrow, Patch, Rectangle

from robot_serial import RobotSerial, detect_robot_port, list_all_transports


BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA_DIR = os.path.join(BASE_DIR, "datos_pruebas")


class VisorMapaApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Visor de Mapa y Navegacion (USB / BT RFCOMM) — Kit A LaVIRIA")
        self.geometry("1120x780")
        self.minsize(940, 680)

        self.robot: Optional[RobotSerial] = None
        self.map_data: Optional[dict] = None
        self.path_coords: list[tuple[int, int]] = []
        self.selected_goal: Optional[tuple[int, int]] = None
        self.robot_pose: Optional[tuple[int, int, int]] = None
        self.busy = False

        self._build_ui()
        self._refresh_ports()
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_ui(self):
        top = ttk.Frame(self, padding=8)
        top.pack(fill=tk.X)

        ttk.Label(top, text="Puerto / RFCOMM:").pack(side=tk.LEFT)
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=28, state="normal")
        self.port_combo.pack(side=tk.LEFT, padx=4)
        ttk.Button(top, text="Actualizar", command=self._refresh_ports).pack(side=tk.LEFT, padx=2)
        self.btn_connect = ttk.Button(top, text="Conectar", command=self._toggle_connect)
        self.btn_connect.pack(side=tk.LEFT, padx=4)

        self.status_var = tk.StringVar(value="Desconectado")
        ttk.Label(top, textvariable=self.status_var, font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT, padx=10)

        stop_btn = tk.Button(
            top, text="PARO DE EMERGENCIA (STOP)", bg="#c62828", fg="white",
            font=("Segoe UI", 9, "bold"), command=self._emergency_stop, padx=12, pady=3
        )
        stop_btn.pack(side=tk.RIGHT)

        main = ttk.Frame(self, padding=(8, 0, 8, 8))
        main.pack(fill=tk.BOTH, expand=True)

        side = ttk.LabelFrame(main, text="Control de Mapa, Exploracion y Navegacion", padding=10)
        side.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8))

        ttk.Button(side, text="Leer Mapa desde EEPROM", command=self._read_map).pack(fill=tk.X, pady=3)
        ttk.Button(side, text="Limpiar Mapa (CLEAR_MAP)", command=self._clear_map).pack(fill=tk.X, pady=3)
        ttk.Button(side, text="Explorar Entorno (Autonomo)", command=self._start_explore).pack(fill=tk.X, pady=3)

        arena_f = ttk.Frame(side)
        arena_f.pack(fill=tk.X, pady=(4, 2))
        ttk.Label(arena_f, text="Arena (cm):").pack(side=tk.LEFT)
        self.arena_cm_var = tk.IntVar(value=200)
        ttk.Entry(arena_f, textvariable=self.arena_cm_var, width=6).pack(side=tk.LEFT, padx=4)
        ttk.Button(arena_f, text="Aplicar", command=self._apply_arena_cm).pack(side=tk.LEFT, fill=tk.X, expand=True)

        goal_f = ttk.LabelFrame(side, text="Destino (clic en celda o manual)", padding=8)
        goal_f.pack(fill=tk.X, pady=8)
        self.gx_var = tk.IntVar(value=10)
        self.gy_var = tk.IntVar(value=10)
        ttk.Label(goal_f, text="Celda X:").grid(row=0, column=0, sticky="w")
        ttk.Entry(goal_f, textvariable=self.gx_var, width=8).grid(row=0, column=1, padx=4, pady=2)
        ttk.Label(goal_f, text="Celda Y:").grid(row=1, column=0, sticky="w")
        ttk.Entry(goal_f, textvariable=self.gy_var, width=8).grid(row=1, column=1, padx=4, pady=2)

        ttk.Button(goal_f, text="Solo Planificar (SET_GOAL)", command=self._send_goal_and_plan).grid(
            row=2, column=0, columnspan=2, sticky="ew", pady=(6, 2)
        )
        ttk.Button(goal_f, text="Planificar Destino Guardado", command=self._plan_stored).grid(
            row=3, column=0, columnspan=2, sticky="ew", pady=2
        )
        ttk.Button(goal_f, text="Ir a Destino (GOTO)", command=self._run_goto_now).grid(
            row=4, column=0, columnspan=2, sticky="ew", pady=(4, 2)
        )
        ttk.Button(goal_f, text="Ir al Origen (HOME)", command=self._run_home_now).grid(
            row=5, column=0, columnspan=2, sticky="ew", pady=2
        )
        goal_f.columnconfigure(1, weight=1)

        ttk.Button(side, text="Exportar Figura 300 DPI + JSON", command=self._export_map).pack(fill=tk.X, pady=6)

        self.info_var = tk.StringVar(value="Conecta el robot (USB o BT RFCOMM) y pulsa 'Leer Mapa desde EEPROM'.")
        ttk.Label(side, textvariable=self.info_var, wraplength=250, justify=tk.LEFT).pack(fill=tk.X, pady=4)

        ttk.Label(side, text="Registro en vivo:").pack(anchor="w", pady=(4, 0))
        self.log_box = tk.Text(side, width=32, height=13, font=("Consolas", 8))
        self.log_box.pack(fill=tk.BOTH, expand=True, pady=(2, 0))

        plot_f = ttk.Frame(main)
        plot_f.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        self.fig = Figure(figsize=(7.0, 6.5), dpi=100)
        self.ax = self.fig.add_subplot(111)
        self.canvas = FigureCanvasTkAgg(self.fig, master=plot_f)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self.canvas.mpl_connect("button_press_event", self._on_map_click)
        self._draw_empty()

    def _log(self, msg: str):
        self.log_box.insert(tk.END, msg + "\n")
        self.log_box.see(tk.END)
        try:
            os.makedirs(DATA_DIR, exist_ok=True)
            ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
            log_path = os.path.join(DATA_DIR, "ultima_sesion_log.txt")
            with open(log_path, "a", encoding="utf-8") as f:
                f.write(f"[{ts}] {msg}\n")
        except Exception:
            pass

    def _apply_arena_cm(self):
        if not self._ensure_ready():
            return
        cm = max(90, min(300, int(self.arena_cm_var.get())))
        self.arena_cm_var.set(cm)
        resp = self._call_with_bt_retry(
            lambda: self.robot.send_and_wait_prefix(f"SET_ARENA,{cm}", "ARENA_OK,", timeout=3.0)
        )
        if resp:
            self._log(f"<< {resp}")

    def _refresh_ports(self):
        cands = list_all_transports()
        devs = [d for d, _ in cands]
        self.port_combo["values"] = devs
        bt_pref = [d for d, desc in cands if d.startswith("rfcomm://") and any(k in desc.upper() for k in ("HC-05", "HC05", "HC-06", "ROBOT"))]
        auto = detect_robot_port()
        if auto and auto in devs:
            self.port_var.set(auto)
        elif bt_pref:
            self.port_var.set(bt_pref[0])
        elif devs:
            self.port_var.set(devs[0])

    def _toggle_connect(self):
        if self.robot:
            self.robot.close()
            self.robot = None
            self.busy = False
            self.btn_connect.config(text="Conectar")
            self.status_var.set("Desconectado")
            return
        port = self.port_var.get().strip() or None
        self.status_var.set(f"Conectando a {port or 'auto'}...")
        self.update_idletasks()
        try:
            rs = RobotSerial(port=port)
            sk = rs.connect()
            self.robot = rs
            self.btn_connect.config(text="Desconectar")
            self.status_var.set(f"Conectado: {rs.port_name} [{sk}]")
            self._log(f"Conectado: {rs.port_name} [{sk}]")
            if "ROBOT_KIT_A" not in sk and "03_NAVEGACION" not in sk:
                messagebox.showwarning(
                    "Firmware distinto",
                    f"El robot respondio '{sk}'. Algunas funciones de mapa/navegacion requieren 'robot_kit_a'."
                )
            self._read_map()
        except Exception as e:
            messagebox.showerror("Error", str(e))
            self.status_var.set("Desconectado")

    def _ensure_ready(self) -> bool:
        if not self.robot:
            messagebox.showinfo("Sin conexion", "Conecta el robot primero.")
            return False
        if self.busy:
            messagebox.showinfo("Ocupado", "Hay una rutina en ejecucion. Usa STOP si necesitas detenerla.")
            return False
        return True

    def _mark_disconnected(self, reason: str):
        if self.robot:
            try:
                self.robot.close()
            except Exception:
                pass
            self.robot = None
        self.busy = False
        self.btn_connect.config(text="Conectar")
        self.status_var.set("Desconectado")
        self._log(f"[DESCONECTADO] {reason}")

    def _call_with_bt_retry(self, fn):
        try:
            return fn()
        except (ConnectionError, OSError) as e:
            if self.robot and self.robot.is_bluetooth:
                self._log("Enlace BT caido, reintentando reconexion...")
                self.update_idletasks()
                try:
                    self.robot.reconnect()
                    self._log("[OK] Reconectado por Bluetooth.")
                    return fn()
                except Exception as e2:
                    self._mark_disconnected(str(e2))
                    messagebox.showerror("Conexion perdida", f"Se perdio el enlace Bluetooth y fallo la reconexion:\n{e2}")
                    return None
            self._mark_disconnected(str(e))
            messagebox.showerror("Conexion perdida", str(e))
            return None

    def _emergency_stop(self):
        if not self.robot:
            return
        try:
            self.robot.send_line("STOP")
            self._log(">> STOP enviado")
        except (ConnectionError, OSError) as e:
            if self.robot.is_bluetooth:
                self._log("Enlace BT caido al enviar STOP, reintentando reconexion...")

                def _retry_stop():
                    try:
                        if self.robot:
                            self.robot.reconnect()
                            self.robot.send_line("STOP")
                            self.after(0, lambda: self._log(">> STOP enviado tras reconexion"))
                    except Exception as e2:
                        self.after(0, lambda r=str(e2): self._mark_disconnected(r))

                threading.Thread(target=_retry_stop, daemon=True).start()
            else:
                self._mark_disconnected(str(e))

    def _read_map(self):
        if not self._ensure_ready():
            return
        res = self._call_with_bt_retry(lambda: (self.robot.dump_map(), self.robot.get_pose()))
        if res is None:
            return
        new_map, pose = res
        if not new_map.get("received_meta"):
            self._log("[AVISO] DUMP_MAP no respondio (robot ocupado o enlace saturado); se conserva el mapa en pantalla.")
            return
        self.map_data = new_map
        if pose is not None:
            self.robot_pose = pose
        else:
            self.robot_pose = (self.map_data["start_x"], self.map_data["start_y"], self.map_data["start_dir"])

        self.path_coords = []
        if self.map_data["goal_valid"]:
            self.selected_goal = (self.map_data["goal_x"], self.map_data["goal_y"])
            self.gx_var.set(self.map_data["goal_x"])
            self.gy_var.set(self.map_data["goal_y"])
        self._draw_map()

        d = self.map_data
        cell_cm = d["cell_mm"] / 10.0
        px, py, pd = self.robot_pose
        self.info_var.set(
            f"Mapa valido: {'SI' if d['valid'] else 'NO (EEPROM vacia)'}\n"
            f"Tamano celda: {cell_cm:.1f} cm\n"
            f"Inicio: ({d['start_x']}, {d['start_y']}), dir={d['start_dir']}\n"
            f"Pose actual: ({px}, {py}), dir={pd}\n"
            f"Rango X:[{d['min_x']}..{d['max_x']}], Y:[{d['min_y']}..{d['max_y']}]\n"
            f"Destino guardado: ({d['goal_x']}, {d['goal_y']}) [{'OK' if d['goal_valid'] else 'NO'}]"
        )

    def _on_map_click(self, event):
        if event.inaxes != self.ax or event.xdata is None or event.ydata is None:
            return
        gx = int(round(event.xdata))
        gy = int(round(event.ydata))
        if self.map_data and 0 <= gx < self.map_data["width"] and 0 <= gy < self.map_data["height"]:
            self.gx_var.set(gx)
            self.gy_var.set(gy)
            self.selected_goal = (gx, gy)
            self._draw_map()

    def _parse_path_response(self, resp: str):
        if resp.startswith("PATH_OK,"):
            parts = resp.split(",")
            length = int(parts[1])
            coords = []
            for item in parts[2:]:
                if ":" in item:
                    x, y = item.split(":")
                    coords.append((int(x), int(y)))
            self.path_coords = coords
            self._draw_map()
            self.info_var.set(f"Ruta optima encontrada: {length} pasos.\nDestino: ({self.gx_var.get()}, {self.gy_var.get()})")
        elif resp.startswith("PATH_UNREACHABLE,"):
            reason = resp.split(",", 1)[1]
            self.path_coords = []
            self._draw_map()
            self.info_var.set(f"Destino inalcanzable: {reason}")
            messagebox.showwarning("Destino inalcanzable", f"El planificador reporto destino inalcanzable ({reason}).")
        else:
            messagebox.showerror("Respuesta inesperada", resp)

    def _send_goal_and_plan(self):
        if not self._ensure_ready():
            return
        gx = self.gx_var.get()
        gy = self.gy_var.get()
        self.selected_goal = (gx, gy)
        lines = self._call_with_bt_retry(lambda: self.robot.set_goal(gx, gy))
        if lines:
            self._log(f"<< {lines[-1]}")
            self._parse_path_response(lines[-1])

    def _plan_stored(self):
        if not self._ensure_ready():
            return
        lines = self._call_with_bt_retry(
            lambda: self.robot.collect_until_prefix("PLAN", ("PATH_OK,", "PATH_UNREACHABLE,", "ERR,"), timeout=4.0)
        )
        if lines:
            self._log(f"<< {lines[-1]}")
            self._parse_path_response(lines[-1])

    def _reset_local_map(self):
        w = self.map_data["width"] if self.map_data else 21
        h = self.map_data["height"] if self.map_data else 21
        sx = self.map_data["start_x"] if self.map_data else 10
        sy = self.map_data["start_y"] if self.map_data else 10
        sdir = self.map_data["start_dir"] if self.map_data else 0
        cell_mm = self.map_data["cell_mm"] if self.map_data else 300
        grid = [["?" for _ in range(w)] for _ in range(h)]
        grid[sy][sx] = "V"
        self.map_data = {
            "width": w,
            "height": h,
            "cell_mm": cell_mm,
            "start_x": sx,
            "start_y": sy,
            "start_dir": sdir,
            "min_x": sx,
            "max_x": sx,
            "min_y": sy,
            "max_y": sy,
            "valid": 0,
            "goal_valid": 0,
            "goal_x": sx,
            "goal_y": sy,
            "grid": grid,
        }
        self.path_coords = []
        self.selected_goal = None
        self.robot_pose = (sx, sy, sdir)
        self.gx_var.set(sx)
        self.gy_var.set(sy)
        self._draw_map()

    def _clear_map(self):
        if not self._ensure_ready():
            return
        resp = self._call_with_bt_retry(
            lambda: self.robot.send_and_wait_prefix("CLEAR_MAP", "CLEAR_MAP_OK", timeout=3.0)
        )
        if resp:
            self._reset_local_map()
            self.info_var.set("Mapa limpiado en RAM y EEPROM.\nListo para nueva exploracion desde (10, 10).")
            self._log("<< CLEAR_MAP_OK")

    def _handle_stream_line(self, ln: str):
        self._log(f"<< {ln}")
        if ln.startswith("EXPLORE_START"):
            self._reset_local_map()
        elif ln.startswith("PATH_OK,"):
            parts = ln.split(",")
            coords = []
            for item in parts[2:]:
                if ":" in item:
                    x, y = item.split(":")
                    coords.append((int(x), int(y)))
            self.path_coords = coords
            self._draw_map()
        elif ln.startswith(("NAV_STEP,", "STEP,", "POSE,")):
            p = ln.split(",")
            if len(p) >= 4:
                self.robot_pose = (int(p[1]), int(p[2]), int(p[3]))
                if ln.startswith("STEP,") and self.map_data:
                    rx, ry, _ = self.robot_pose
                    self.map_data["grid"][ry][rx] = "V"
                    self.map_data["min_x"] = min(self.map_data["min_x"], rx)
                    self.map_data["max_x"] = max(self.map_data["max_x"], rx)
                    self.map_data["min_y"] = min(self.map_data["min_y"], ry)
                    self.map_data["max_y"] = max(self.map_data["max_y"], ry)
                self._draw_map()
        elif ln.startswith("SENSE,") and self.map_data:
            p = ln.split(",")
            if len(p) >= 6:
                sx, sy = int(p[1]), int(p[2])
                st = "#" if p[5] == "OCC" else "."
                if 0 <= sx < self.map_data["width"] and 0 <= sy < self.map_data["height"]:
                    if self.map_data["grid"][sy][sx] != "V":
                        self.map_data["grid"][sy][sx] = st
                    self.map_data["min_x"] = min(self.map_data["min_x"], sx)
                    self.map_data["max_x"] = max(self.map_data["max_x"], sx)
                    self.map_data["min_y"] = min(self.map_data["min_y"], sy)
                    self.map_data["max_y"] = max(self.map_data["max_y"], sy)
                    self._draw_map()
        elif ln.startswith("BLOCKED,") and self.map_data:
            p = ln.split(",")
            if len(p) >= 3:
                bx, by = int(p[1]), int(p[2])
                if 0 <= bx < self.map_data["width"] and 0 <= by < self.map_data["height"]:
                    self.map_data["grid"][by][bx] = "#"
                    self._draw_map()

    def _run_threaded_routine(self, cmd: str, end_prefixes: tuple[str, ...], reload_map_after: bool = False):
        def worker():
            self.busy = True
            self.after(0, lambda: self._log(f">> {cmd}"))
            conn_lost = False
            finished_ok = False
            try:
                try:
                    self.robot.send_line(cmd)
                except (ConnectionError, OSError):
                    if self.robot and self.robot.is_bluetooth:
                        self.after(0, lambda: self._log("Enlace BT caido, reintentando reconexion..."))
                        self.robot.reconnect()
                        self.after(0, lambda: self._log("[OK] Reconectado, reenviando comando..."))
                        self.robot.send_line(cmd)
                    else:
                        raise

                import time

                t0 = time.time()
                last_rx = t0
                while self.robot and (time.time() - t0 < 900.0):
                    if time.time() - last_rx >= 45.0:
                        self.after(
                            0,
                            lambda: self._log(
                                "[AVISO] Sin respuesta del robot durante 45 s; se conserva el mapa actual en pantalla."
                            ),
                        )
                        break
                    ln = self.robot.read_line(timeout=0.3)
                    if not ln:
                        continue
                    last_rx = time.time()
                    self.after(0, lambda line=ln: self._handle_stream_line(line))
                    if any(ln.startswith(p) for p in end_prefixes):
                        finished_ok = (not reload_map_after) or ln.startswith("EXPLORE_DONE,")
                        break
            except (ConnectionError, OSError) as e:
                conn_lost = True
                self.after(0, lambda r=str(e): self._mark_disconnected(r))
            except Exception as e:
                self.after(0, lambda err=str(e): self._log(f"[ERROR] {err}"))
            finally:
                self.busy = False
                if reload_map_after and finished_ok and not conn_lost and self.robot:
                    self.after(100, self._read_map)

        threading.Thread(target=worker, daemon=True).start()

    def _start_explore(self):
        if not self._ensure_ready():
            return
        if not messagebox.askyesno("Confirmar Exploracion", "El robot iniciara exploracion autonoma y sobrescribira el mapa en EEPROM. Continuar?"):
            return
        self._reset_local_map()
        self._run_threaded_routine(
            "START_EXPLORE",
            ("EXPLORE_DONE,", "EXPLORE_ABORT", "EXPLORE_PAUSED_D8", "EXPLORE_STOPPED_SERIAL", "ERR,"),
            reload_map_after=True,
        )

    def _run_goto_now(self):
        if not self._ensure_ready():
            return
        gx = self.gx_var.get()
        gy = self.gy_var.get()
        self.selected_goal = (gx, gy)
        if not messagebox.askyesno("Confirmar GOTO", f"El robot navegara autonomamente hacia ({gx}, {gy}). Continuar?"):
            return
        self._run_threaded_routine(
            f"GOTO,{gx},{gy}",
            ("NAV_ARRIVED,", "NAV_ABORT,", "NAV_PAUSED_D8", "PATH_UNREACHABLE,", "ERR,"),
            reload_map_after=False,
        )

    def _run_home_now(self):
        if not self._ensure_ready():
            return
        if self.map_data:
            self.selected_goal = (self.map_data["start_x"], self.map_data["start_y"])
            self.gx_var.set(self.selected_goal[0])
            self.gy_var.set(self.selected_goal[1])
        if not messagebox.askyesno("Confirmar HOME", "El robot regresara al punto de inicio. Continuar?"):
            return
        self._run_threaded_routine(
            "HOME",
            ("NAV_ARRIVED,", "NAV_ABORT,", "NAV_PAUSED_D8", "PATH_UNREACHABLE,", "ERR,"),
            reload_map_after=False,
        )

    def _draw_empty(self):
        self.ax.clear()
        self.ax.set_title("Mapa de Rejilla de Ocupacion (Sin datos cargados)")
        self.ax.set_xlabel("X (celdas)")
        self.ax.set_ylabel("Y (celdas)")
        self.canvas.draw()

    def _draw_map(self):
        if not self.map_data:
            self._draw_empty()
            return
        d = self.map_data
        w, h = d["width"], d["height"]
        grid = d["grid"]

        self.ax.clear()

        x0 = max(0, min(d["min_x"], d["start_x"]) - 2)
        x1 = min(w - 1, max(d["max_x"], d["start_x"]) + 2)
        y0 = max(0, min(d["min_y"], d["start_y"]) - 2)
        y1 = min(h - 1, max(d["max_y"], d["start_y"]) + 2)
        if d["valid"] == 0 and self.robot_pose is None:
            x0, x1, y0, y1 = 5, 15, 5, 15

        for y in range(y0, y1 + 1):
            for x in range(x0, x1 + 1):
                c = grid[y][x]
                if c == "?":
                    rect = Rectangle((x - 0.5, y - 0.5), 1, 1, facecolor="#e0e0e0", edgecolor="#bdbdbd", hatch="...", linewidth=0.6)
                elif c == "#":
                    rect = Rectangle((x - 0.5, y - 0.5), 1, 1, facecolor="#37474f", edgecolor="#263238", hatch="///", linewidth=0.8)
                elif c == "V":
                    rect = Rectangle((x - 0.5, y - 0.5), 1, 1, facecolor="#c8e6c9", edgecolor="#90a4ae", linewidth=0.6)
                else:
                    rect = Rectangle((x - 0.5, y - 0.5), 1, 1, facecolor="#ffffff", edgecolor="#90a4ae", linewidth=0.6)
                self.ax.add_patch(rect)

        sx, sy, sdir = d["start_x"], d["start_y"], d["start_dir"]
        self.ax.plot(sx, sy, marker="s", markersize=11, color="#1565c0", markeredgecolor="black", zorder=5)
        dx_arr = [0, 0.35, 0, -0.35][sdir % 4]
        dy_arr = [0.35, 0, -0.35, 0][sdir % 4]
        self.ax.add_patch(FancyArrow(sx, sy, dx_arr, dy_arr, width=0.09, head_width=0.25, head_length=0.18, color="#ff6f00", zorder=6))

        if self.robot_pose is not None:
            rx, ry, rdir = self.robot_pose
            self.ax.plot(rx, ry, marker="o", markersize=12, color="#00897b", markeredgecolor="black", zorder=7)
            rdx = [0, 0.32, 0, -0.32][rdir % 4]
            rdy = [0.32, 0, -0.32, 0][rdir % 4]
            self.ax.add_patch(FancyArrow(rx, ry, rdx, rdy, width=0.07, head_width=0.22, head_length=0.15, color="#00e676", zorder=8))

        if self.selected_goal:
            gx, gy = self.selected_goal
            self.ax.plot(gx, gy, marker="*", markersize=16, color="#d32f2f", markeredgecolor="black", zorder=9)

        if len(self.path_coords) >= 2:
            px = [p[0] for p in self.path_coords]
            py = [p[1] for p in self.path_coords]
            self.ax.plot(px, py, "-o", color="#1976d2", linewidth=2.5, markersize=5, zorder=6)

        self.ax.set_xlim(x0 - 0.5, x1 + 0.5)
        self.ax.set_ylim(y0 - 0.5, y1 + 0.5)
        self.ax.set_xticks(range(x0, x1 + 1))
        self.ax.set_yticks(range(y0, y1 + 1))
        self.ax.set_aspect("equal")

        cell_cm = d["cell_mm"] / 10.0
        self.ax.set_title(f"Mapa de Rejilla de Ocupacion Deterministico (celda = {cell_cm:.1f} cm)")
        self.ax.set_xlabel("X (celdas)")
        self.ax.set_ylabel("Y (celdas)")

        legend_items = [
            Patch(facecolor="#ffffff", edgecolor="#90a4ae", label="Libre"),
            Patch(facecolor="#c8e6c9", edgecolor="#90a4ae", label="Visitada (Libre)"),
            Patch(facecolor="#37474f", edgecolor="#263238", hatch="///", label="Ocupada"),
            Patch(facecolor="#e0e0e0", edgecolor="#bdbdbd", hatch="...", label="Desconocida"),
            Patch(facecolor="#1565c0", edgecolor="black", label="Inicio"),
            Patch(facecolor="#00897b", edgecolor="black", label="Robot Actual"),
        ]
        if self.selected_goal:
            legend_items.append(Patch(facecolor="#d32f2f", edgecolor="black", label="Destino"))
        self.ax.legend(handles=legend_items, loc="upper right", fontsize=8, framealpha=0.92)
        self.fig.tight_layout()
        self.canvas.draw()

    def _export_map(self):
        if not self.map_data:
            messagebox.showinfo("Sin datos", "Lee primero el mapa desde la EEPROM.")
            return
        os.makedirs(DATA_DIR, exist_ok=True)
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        png_path = os.path.join(DATA_DIR, f"mapa_ocupacion_{ts}.png")
        json_path = os.path.join(DATA_DIR, f"mapa_ocupacion_{ts}.json")
        self.fig.savefig(png_path, dpi=300)
        with open(json_path, "w", encoding="utf-8") as f:
            json.dump({"map": self.map_data, "path": self.path_coords, "pose": self.robot_pose}, f, indent=2)
        messagebox.showinfo("Exportado", f"Guardado:\n{png_path}\n{json_path}")

    def _on_close(self):
        if self.robot:
            self.robot.close()
        self.destroy()


if __name__ == "__main__":
    app = VisorMapaApp()
    app.mainloop()
