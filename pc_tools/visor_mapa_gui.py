"""
visor_mapa_gui.py
Visor de mapa de rejilla de ocupacion (EEPROM) e interfaz interactiva de
exploracion, planificacion A* y navegacion por coordenadas via USB o Bluetooth RFCOMM.
"""

import json
import os
import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import messagebox, ttk
from typing import Optional

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from matplotlib.patches import FancyArrow, Patch, Rectangle

from robot_serial import (
    ARENA_PRESETS,
    CELL_PRESETS,
    RobotSerial,
    detect_robot_port,
    list_all_transports,
    load_arena_config,
    load_cell_config,
    save_arena_config,
)
from ui_widgets import (
    FONTS,
    HeaderBar,
    MetricCard,
    PALETTE,
    ScrollableFrame,
    SectionCard,
    SliderField,
    append_console_line,
    apply_lab_theme,
    enable_high_dpi,
    style_console,
)


BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA_DIR = os.path.join(BASE_DIR, "datos_pruebas")


class VisorMapaApp(tk.Tk):
    """Aplicacion Tkinter para visualizar mapas EEPROM, explorar y navegar con A*."""

    def __init__(self):
        """Inicializa la ventana, tema LaVIRIA, widgets y lista de puertos."""
        enable_high_dpi()
        super().__init__()
        apply_lab_theme(self)

        self.title("Visor de Mapa y Navegacion A* (USB / BT RFCOMM) — Kit A LaVIRIA")
        self.geometry("1220x810")
        self.minsize(980, 700)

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
        """Construye la barra superior, panel lateral scrollable y lienzo Matplotlib."""
        self.port_var = tk.StringVar()
        self.status_var = tk.StringVar(value="Desconectado")
        self.header = HeaderBar(
            self,
            title="Visor de Mapa de Ocupacion y Navegacion A*",
            subtitle="Kit A LaVIRIA · UGTO — Exploracion Autonoma, EEPROM y Bluetooth RFCOMM",
            port_var=self.port_var,
            on_refresh=self._refresh_ports,
            on_connect=self._toggle_connect,
            on_stop=self._emergency_stop,
        )
        self.header.pack(fill=tk.X)
        self.port_combo = self.header.port_combo
        self.btn_connect = self.header.btn_connect

        main = ttk.Frame(self, padding=(10, 8, 10, 10))
        main.pack(fill=tk.BOTH, expand=True)

        # --- Panel izquierdo scrollable con tarjetas ---
        side_scroll = ScrollableFrame(main, width=340)
        side_scroll.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))
        side = side_scroll.inner

        map_card = SectionCard(side, "Mapa y Exploracion", "EEPROM 21x21")
        map_card.pack(fill=tk.X, pady=(0, 8))
        mc = map_card.body
        ttk.Button(mc, text="Explorar Entorno (Autonomo)", style="Primary.TButton",
                   command=self._start_explore).pack(fill=tk.X, pady=(0, 6))
        row_ee = ttk.Frame(mc, style="Card.TFrame")
        row_ee.pack(fill=tk.X, pady=(0, 5))
        ttk.Button(row_ee, text="Leer EEPROM", command=self._read_map).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        ttk.Button(row_ee, text="Limpiar Mapa", command=self._clear_map).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(4, 0))
        ttk.Button(mc, text="Reiniciar Pose al Origen (RESET_POSE)", command=self._reset_pose).pack(fill=tk.X)

        arena_card = SectionCard(side, "Tamano de Arena y Celda", "1x1..3x3 m · 15..50 cm")
        arena_card.pack(fill=tk.X, pady=(0, 8))
        ac = arena_card.body
        self.arena_cm_var = tk.IntVar(value=load_arena_config())
        radios = ttk.Frame(ac, style="Card.TFrame")
        radios.pack(fill=tk.X, pady=(0, 6))
        for cm, label in ARENA_PRESETS:
            ttk.Radiobutton(
                radios, text=label, value=cm, variable=self.arena_cm_var,
                style="Card.TRadiobutton", command=self._on_arena_radio_change,
            ).pack(side=tk.LEFT, padx=(0, 8))

        self.cell_cm_var = tk.DoubleVar(value=load_cell_config())
        SliderField(
            ac, "Celda", 15.0, 50.0, 1.0, "cm",
            variable=self.cell_cm_var, label_width=6, length=120,
            on_change=lambda _v: self._on_cell_slider_change(),
        ).pack(fill=tk.X, pady=(2, 4))

        cpre_f = ttk.Frame(ac, style="Card.TFrame")
        cpre_f.pack(fill=tk.X, pady=(0, 4))
        ttk.Label(cpre_f, text="Celda:", style="CardMuted.TLabel").pack(side=tk.LEFT, padx=(0, 4))
        self.cell_preset_buttons: dict[int, ttk.Button] = {}
        for c_cm in CELL_PRESETS:
            ci = int(round(c_cm))
            b = ttk.Button(
                cpre_f, text=f"{ci}", width=4, style="Preset.TButton",
                command=lambda v=c_cm: self._select_cell_preset(v),
            )
            b.pack(side=tk.LEFT, padx=2)
            self.cell_preset_buttons[ci] = b

        self.scale_cell_ticks_var = tk.IntVar(value=1)
        ttk.Checkbutton(
            ac, text="Auto-escalar ticks F/B y guardar EEPROM",
            variable=self.scale_cell_ticks_var, style="Card.TCheckbutton",
        ).pack(anchor="w", pady=(2, 4))

        self.arena_hint_var = tk.StringVar()
        self._highlight_cell_preset()
        self._refresh_arena_hint()
        ttk.Label(ac, textvariable=self.arena_hint_var, style="CardMuted.TLabel", wraplength=285, justify=tk.LEFT).pack(anchor="w", pady=(0, 6))
        ttk.Button(ac, text="Aplicar Arena y Celda al Robot", style="Teal.TButton",
                   command=self._apply_arena_cm).pack(fill=tk.X)

        goal_card = SectionCard(side, "Destino y Planificacion A*", "Clic en celda o manual")
        goal_card.pack(fill=tk.X, pady=(0, 8))
        gc = goal_card.body
        self.gx_var = tk.IntVar(value=10)
        self.gy_var = tk.IntVar(value=10)

        coord_row = ttk.Frame(gc, style="Card.TFrame")
        coord_row.pack(fill=tk.X, pady=(0, 6))
        ttk.Label(coord_row, text="Celda X:", style="CardBold.TLabel").pack(side=tk.LEFT)
        ttk.Entry(coord_row, textvariable=self.gx_var, width=6, justify="center").pack(side=tk.LEFT, padx=(4, 12))
        ttk.Label(coord_row, text="Celda Y:", style="CardBold.TLabel").pack(side=tk.LEFT)
        ttk.Entry(coord_row, textvariable=self.gy_var, width=6, justify="center").pack(side=tk.LEFT, padx=4)

        plan_row = ttk.Frame(gc, style="Card.TFrame")
        plan_row.pack(fill=tk.X, pady=(0, 5))
        ttk.Button(plan_row, text="Solo Planificar", command=self._send_goal_and_plan).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        ttk.Button(plan_row, text="Plan Guardado", command=self._plan_stored).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(4, 0))

        ttk.Button(gc, text="Ir a Destino (GOTO)", style="Success.TButton",
                   command=self._run_goto_now).pack(fill=tk.X, pady=(2, 4))
        ttk.Button(gc, text="Regresar al Origen (HOME)", command=self._run_home_now).pack(fill=tk.X)

        exp_card = SectionCard(side, "Evidencia para Reporte ACM", "300 DPI + JSON")
        exp_card.pack(fill=tk.X, pady=(0, 8))
        ttk.Button(exp_card.body, text="Exportar Figura 300 DPI + JSON", style="Teal.TButton",
                   command=self._export_map).pack(fill=tk.X)

        log_card = SectionCard(side, "Registro en Vivo", "datos_pruebas/ultima_sesion_log.txt")
        log_card.pack(fill=tk.BOTH, expand=True)
        lc = log_card.body
        log_hdr = ttk.Frame(lc, style="Card.TFrame")
        log_hdr.pack(fill=tk.X, pady=(0, 4))
        ttk.Label(log_hdr, text="Eventos del robot:", style="CardMuted.TLabel").pack(side=tk.LEFT)
        ttk.Button(log_hdr, text="Limpiar", command=lambda: self.log_box.delete("1.0", tk.END)).pack(side=tk.RIGHT)

        log_wrap = ttk.Frame(lc, style="Card.TFrame")
        log_wrap.pack(fill=tk.BOTH, expand=True)
        self.log_box = tk.Text(log_wrap, width=32, height=9, wrap=tk.WORD)
        style_console(self.log_box)
        sb = ttk.Scrollbar(log_wrap, orient=tk.VERTICAL, command=self.log_box.yview)
        self.log_box.configure(yscrollcommand=sb.set)
        self.log_box.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb.pack(side=tk.RIGHT, fill=tk.Y)

        self.info_var = tk.StringVar(value="Conecta el robot (USB o BT RFCOMM) y pulsa 'Leer EEPROM'.")

        # --- Panel derecho: KPIs + mapa Matplotlib ---
        right_col = ttk.Frame(main)
        right_col.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        kpi_row = ttk.Frame(right_col)
        kpi_row.pack(fill=tk.X, pady=(0, 8))
        self.kpi_arena = MetricCard(kpi_row, "Arena / EEPROM", self._arena_text(), "Sin leer", PALETTE["primary"])
        self.kpi_pose = MetricCard(kpi_row, "Pose Actual", "(10, 10) · N", "Inicio (10, 10)", PALETTE["teal"])
        self.kpi_cells = MetricCard(kpi_row, "Celdas Mapa", "Vis 0 · Lib 0", "Ocupadas: 0", PALETTE["success"])
        self.kpi_path = MetricCard(kpi_row, "Ruta A*", "Sin ruta", "Haz clic en el mapa", PALETTE["gold"])
        for i, card in enumerate((self.kpi_arena, self.kpi_pose, self.kpi_cells, self.kpi_path)):
            card.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0 if i == 0 else 6, 0))

        plot_card = SectionCard(right_col, "Mapa de Rejilla de Ocupacion (A*)", "Clic izquierdo para fijar destino")
        plot_card.pack(fill=tk.BOTH, expand=True)

        self.fig = Figure(figsize=(7.2, 6.4), dpi=100, facecolor="#FFFFFF")
        self.ax = self.fig.add_subplot(111)
        self.canvas = FigureCanvasTkAgg(self.fig, master=plot_card.body)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self.canvas.mpl_connect("button_press_event", self._on_map_click)
        self._draw_empty()

    def _set_connection_status(self, kind: str, text: str) -> None:
        self.status_var.set(text)
        self.header.status_badge.set_state(kind, text)

    def _highlight_cell_preset(self):
        cur = round(float(self.cell_cm_var.get()), 1)
        for ci, btn in self.cell_preset_buttons.items():
            btn.configure(style="PresetActive.TButton" if abs(cur - ci) < 0.1 else "Preset.TButton")

    def _refresh_arena_hint(self):
        """Calcula y muestra cuantas celdas N x N caben segun arena y cm/celda."""
        cm = int(self.arena_cm_var.get())
        cell_cm = max(15.0, min(50.0, float(self.cell_cm_var.get())))
        cells = max(3, min(21, int(cm / cell_cm)))
        warn = " (inicia cerca del centro si pasa 10x10)" if cells > 10 else ""
        self.arena_hint_var.set(f"Rejilla: {cells} x {cells} celdas ({cell_cm:g} cm/celda){warn}")

    def _on_arena_radio_change(self):
        self._refresh_arena_hint()
        self._update_info_panel()

    def _on_cell_slider_change(self):
        self._highlight_cell_preset()
        self._refresh_arena_hint()
        self._update_info_panel()

    def _select_cell_preset(self, cm: float):
        self.cell_cm_var.set(cm)
        self._on_cell_slider_change()

    def _log(self, msg: str):
        """Agrega evento a la consola visual y lo registra en datos_pruebas/ultima_sesion_log.txt."""
        append_console_line(self.log_box, msg)
        try:
            os.makedirs(DATA_DIR, exist_ok=True)
            ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
            log_path = os.path.join(DATA_DIR, "ultima_sesion_log.txt")
            with open(log_path, "a", encoding="utf-8") as f:
                f.write(f"[{ts}] {msg}\n")
        except Exception:
            pass

    def _arena_text(self) -> str:
        cm = int(self.arena_cm_var.get())
        return f"{cm / 100:g} x {cm / 100:g} m"

    def _update_info_panel(self):
        """Actualiza tarjetas KPI de arena, pose, conteo de celdas y distancia/giros A*."""
        if not self.map_data:
            self.kpi_arena.set(self._arena_text(), "Sin mapa cargado")
            return
        d = self.map_data
        cell_cm = d["cell_mm"] / 10.0 if d.get("valid") else float(self.cell_cm_var.get())
        max_cells = max(3, min(d["width"], int(int(self.arena_cm_var.get()) / max(1.0, cell_cm))))
        grid = d["grid"]
        cnt_v = sum(1 for row in grid for c in row if c == "V")
        cnt_f = sum(1 for row in grid for c in row if c == ".")
        cnt_o = sum(1 for row in grid for c in row if c == "#")
        px, py, pd = self.robot_pose or (d["start_x"], d["start_y"], d["start_dir"])
        dir_names = ("N", "E", "S", "O")
        dir_full = ("Norte", "Este", "Sur", "Oeste")
        dir_txt = f"{pd} ({dir_names[pd % 4]})"

        path_txt = ""
        if len(self.path_coords) >= 2:
            steps = len(self.path_coords) - 1
            turns = 0
            prev_dx = self.path_coords[1][0] - self.path_coords[0][0]
            prev_dy = self.path_coords[1][1] - self.path_coords[0][1]
            for i in range(1, steps):
                dx = self.path_coords[i + 1][0] - self.path_coords[i][0]
                dy = self.path_coords[i + 1][1] - self.path_coords[i][1]
                if (dx, dy) != (prev_dx, prev_dy):
                    turns += 1
                prev_dx, prev_dy = dx, dy
            dist_cm = steps * cell_cm
            path_txt = f"\nRuta A*: {steps} pasos (~{dist_cm:.0f} cm, {turns} giros)"
            self.kpi_path.set(f"{steps} pasos · {dist_cm:.0f} cm", f"{turns} giros hacia ({self.gx_var.get()}, {self.gy_var.get()})", PALETTE["primary"])
        else:
            goal_sub = f"Meta ({d['goal_x']}, {d['goal_y']})" if d["goal_valid"] else "Haz clic en el mapa"
            self.kpi_path.set("Sin ruta", goal_sub, PALETTE["gold"])

        ee_txt = "EEPROM VALIDA" if d["valid"] else "EEPROM VACIA"
        ee_acc = PALETTE["success"] if d["valid"] else PALETTE["warning"]
        self.kpi_arena.set(f"{self._arena_text()} ({max_cells}x{max_cells})", f"{ee_txt} · {cell_cm:.0f} cm/celda", ee_acc)
        self.kpi_pose.set(f"({px}, {py}) · {dir_full[pd % 4]}", f"Inicio ({d['start_x']}, {d['start_y']})")
        self.kpi_cells.set(f"Vis {cnt_v} · Lib {cnt_f}", f"Ocupadas: {cnt_o}")

        self.info_var.set(
            f"Mapa valido: {'SI' if d['valid'] else 'NO (EEPROM vacia)'}\n"
            f"Celda: {cell_cm:.1f} cm | Arena: {self._arena_text()} ({max_cells}x{max_cells})\n"
            f"Celdas -> Vis:{cnt_v}  Lib:{cnt_f}  Ocup:{cnt_o}\n"
            f"Inicio: ({d['start_x']}, {d['start_y']}), dir={d['start_dir']} | Pose: ({px}, {py}), {dir_txt}\n"
            f"Rango X:[{d['min_x']}..{d['max_x']}], Y:[{d['min_y']}..{d['max_y']}]\n"
            f"Destino: ({d['goal_x']}, {d['goal_y']}) [{'OK' if d['goal_valid'] else 'NO'}]"
            f"{path_txt}"
        )

    def _apply_arena_cm(self):
        """Envia SET_ARENA y cellSizeCm al robot (auto-escalando ticks F/B en EEPROM)."""
        if not self._ensure_ready():
            return
        cm = max(90, min(300, int(self.arena_cm_var.get())))
        cell_cm = max(15.0, min(50.0, round(float(self.cell_cm_var.get()), 1)))
        self.arena_cm_var.set(cm)
        self.cell_cm_var.set(cell_cm)
        self._highlight_cell_preset()
        self._refresh_arena_hint()

        auto_scale = bool(self.scale_cell_ticks_var.get())
        res = self._call_with_bt_retry(
            lambda: (
                self.robot.send_and_wait_prefix(f"SET_ARENA,{cm}", "ARENA_OK,", timeout=3.0),
                self.robot.set_cell_size_cm(cell_cm, auto_scale_ticks=auto_scale, save_eeprom=auto_scale),
            )
        )
        if res:
            arena_resp, cell_res = res
            save_arena_config(cm, cell_cm=cell_cm)
            if arena_resp:
                self._log(f"<< {arena_resp}  (arena {self._arena_text()})")
            if cell_res:
                if self.map_data and not self.map_data.get("valid"):
                    self.map_data["cell_mm"] = int(round(cell_res["cellSizeCm"] * 10))
                self._log(
                    f"[OK] Celda={cell_res['cellSizeCm']:g} cm | "
                    f"Ticks F/B={int(cell_res['ticksPerCellFwd'])}/{int(cell_res['ticksPerCellRev'])}"
                )
            self._update_info_panel()
            self._draw_map()

    def _reset_pose(self):
        if not self._ensure_ready():
            return
        resp = self._call_with_bt_retry(
            lambda: self.robot.send_and_wait_prefix("RESET_POSE", "POSE,", timeout=2.5)
        )
        if resp:
            parts = resp.split(",")
            if len(parts) >= 4:
                self.robot_pose = (int(parts[1]), int(parts[2]), int(parts[3]))
            self._log(f"<< {resp}")
            self._update_info_panel()
            self._draw_map()

    def _sync_arena_from_robot(self):
        """Lee la arena y cellSizeCm activos en el robot y los refleja en la GUI."""
        cm = self._call_with_bt_retry(lambda: self.robot.get_arena()) if self.robot else None
        if cm:
            self.arena_cm_var.set(cm)
            self._log(f"Arena activa en el robot: {cm} cm ({self._arena_text()})")
        else:
            self._log("[AVISO] El firmware no reporto la arena; recompila con 01_compilar_y_subir_todo.bat.")
        cfg = self._call_with_bt_retry(lambda: self.robot.get_config()) if self.robot else None
        if cfg and "cellSizeCm" in cfg:
            cell_cm = max(15.0, min(50.0, round(float(cfg["cellSizeCm"]), 1)))
            self.cell_cm_var.set(cell_cm)
            self._highlight_cell_preset()
            self._log(f"Tamano de celda activo en el robot: {cell_cm:g} cm")
        self._refresh_arena_hint()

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
        """Abre o cierra conexion USB/BT, sincroniza arena y lee mapa desde EEPROM."""
        if self.robot:
            self.robot.close()
            self.robot = None
            self.busy = False
            self.btn_connect.config(text="Conectar", style="Primary.TButton")
            self._set_connection_status("idle", "Desconectado")
            return
        port = self.port_var.get().strip() or None
        self._set_connection_status("warn", f"Conectando a {port or 'auto'}...")
        self.update_idletasks()
        try:
            rs = RobotSerial(port=port)
            sk = rs.connect()
            self.robot = rs
            self.btn_connect.config(text="Desconectar", style="TButton")
            kind = "bt" if rs.is_bluetooth else "usb"
            mode_lbl = "BT RFCOMM" if rs.is_bluetooth else "USB"
            self._set_connection_status(kind, f"{mode_lbl}: {rs.port_name} [{sk}]")
            self._log(f"[OK] Conectado: {rs.port_name} [{sk}]")
            if "ROBOT_KIT_A" not in sk and "03_NAVEGACION" not in sk:
                messagebox.showwarning(
                    "Firmware distinto",
                    f"El robot respondio '{sk}'. Algunas funciones de mapa/navegacion requieren 'robot_kit_a'."
                )
            self._sync_arena_from_robot()
            self._read_map()
        except Exception as e:
            messagebox.showerror("Error", str(e))
            self._set_connection_status("idle", "Desconectado")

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
        self.btn_connect.config(text="Conectar", style="Primary.TButton")
        self._set_connection_status("idle", "Desconectado")
        self._log(f"[DESCONECTADO] {reason}")

    def _call_with_bt_retry(self, fn):
        """Ejecuta una operacion I/O y reintenta una vez si el socket Bluetooth RFCOMM cayo."""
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
        """Envia STOP inmediato al firmware; si BT cayo, reconecta en hilo para frenar."""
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
        """Descarga la rejilla actual de EEPROM (DUMP_MAP) y la pose discreta (GET_POSE)."""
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
        self._update_info_panel()

    def _on_map_click(self, event):
        """Convierte clic izquierdo en el mapa Matplotlib a coordenada destino (X, Y)."""
        if event.inaxes != self.ax or event.xdata is None or event.ydata is None:
            return
        gx = int(round(event.xdata))
        gy = int(round(event.ydata))
        if self.map_data and 0 <= gx < self.map_data["width"] and 0 <= gy < self.map_data["height"]:
            self.gx_var.set(gx)
            self.gy_var.set(gy)
            self.selected_goal = (gx, gy)
            self._draw_map()
            self._update_info_panel()

    def _parse_path_response(self, resp: str):
        """Interpreta PATH_OK o PATH_UNREACHABLE y actualiza la ruta A* dibujada."""
        if resp.startswith("PATH_OK,"):
            parts = resp.split(",")
            coords = []
            for item in parts[2:]:
                if ":" in item:
                    x, y = item.split(":")
                    coords.append((int(x), int(y)))
            self.path_coords = coords
            self._draw_map()
            self._update_info_panel()
        elif resp.startswith("PATH_UNREACHABLE,"):
            reason = resp.split(",", 1)[1]
            self.path_coords = []
            self._draw_map()
            self._update_info_panel()
            self.info_var.set(f"Destino inalcanzable: {reason}")
            self.kpi_path.set("Inalcanzable", reason, PALETTE["danger"])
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
        cell_mm = self.map_data["cell_mm"] if self.map_data else int(round(float(self.cell_cm_var.get()) * 10))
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
            self._update_info_panel()
            self._log("<< CLEAR_MAP_OK")

    def _handle_stream_line(self, ln: str):
        """Procesa eventos en vivo (EXPLORE_START, STEP, SENSE, BLOCKED, NAV_STEP, PATH_OK)."""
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
            self._update_info_panel()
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
                self._update_info_panel()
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
                    self._update_info_panel()
        elif ln.startswith("BLOCKED,") and self.map_data:
            p = ln.split(",")
            if len(p) >= 3:
                bx, by = int(p[1]), int(p[2])
                if 0 <= bx < self.map_data["width"] and 0 <= by < self.map_data["height"]:
                    self.map_data["grid"][by][bx] = "#"
                    self._draw_map()
                    self._update_info_panel()

    def _run_threaded_routine(self, cmd: str, end_prefixes: tuple[str, ...], reload_map_after: bool = False):
        """Ejecuta START_EXPLORE, GOTO o HOME en hilo secundario sin congelar Tkinter."""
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
                self.after(0, self._update_info_panel)
                if reload_map_after and finished_ok and not conn_lost and self.robot:
                    self.after(100, self._read_map)

        threading.Thread(target=worker, daemon=True).start()

    def _start_explore(self):
        """Lanza exploracion autonoma por fronteras y recarga mapa guardado al finalizar."""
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
        """Ordena navegar autonomamente con A* hacia la celda seleccionada (gx, gy)."""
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
        """Ordena regresar con A* a la celda inicial del mapa (normalmente 10, 10)."""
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
        self.ax.set_facecolor("#F8FAFC")
        self.ax.set_title("Mapa de Rejilla de Ocupacion (Sin datos cargados)", fontsize=10.5, fontweight="bold", color=PALETTE["header_bg"])
        self.ax.set_xlabel("X (celdas)", fontsize=9, color=PALETTE["muted"])
        self.ax.set_ylabel("Y (celdas)", fontsize=9, color=PALETTE["muted"])
        self.ax.text(
            0.5, 0.5,
            "Conecta por USB o Bluetooth RFCOMM\ny pulsa 'Leer EEPROM' o 'Explorar Entorno'",
            ha="center", va="center", transform=self.ax.transAxes,
            color=PALETTE["muted"], fontsize=10,
        )
        self.ax.grid(True, linestyle=":", color="#CBD5E1", alpha=0.6)
        self.fig.tight_layout()
        self.canvas.draw()

    def _draw_map(self):
        """Dibuja rejilla de ocupacion, ruta A*, pose actual del robot y meta en Matplotlib."""
        if not self.map_data:
            self._draw_empty()
            return
        d = self.map_data
        w, h = d["width"], d["height"]
        grid = d["grid"]

        self.ax.clear()
        self.ax.set_facecolor("#FFFFFF")

        x0 = max(0, min(d["min_x"], d["start_x"]) - 2)
        x1 = min(w - 1, max(d["max_x"], d["start_x"]) + 2)
        y0 = max(0, min(d["min_y"], d["start_y"]) - 2)
        y1 = min(h - 1, max(d["max_y"], d["start_y"]) + 2)
        if d["valid"] == 0 and self.robot_pose is None:
            x0, x1, y0, y1 = 5, 15, 5, 15

        # Dibuja celdas dentro del bounding box activo con margen de 2 celdas
        for y in range(y0, y1 + 1):
            for x in range(x0, x1 + 1):
                c = grid[y][x]
                if c == "?":
                    rect = Rectangle((x - 0.5, y - 0.5), 1, 1, facecolor="#E2E8F0", edgecolor="#CBD5E1", linewidth=0.6)
                elif c == "#":
                    rect = Rectangle((x - 0.5, y - 0.5), 1, 1, facecolor="#1E293B", edgecolor="#0F172A", hatch="///", linewidth=0.8)
                elif c == "V":
                    rect = Rectangle((x - 0.5, y - 0.5), 1, 1, facecolor="#D1FAE5", edgecolor="#6EE7B7", linewidth=0.7)
                else:
                    rect = Rectangle((x - 0.5, y - 0.5), 1, 1, facecolor="#FFFFFF", edgecolor="#94A3B8", linewidth=0.7)
                self.ax.add_patch(rect)

        # Dibuja marca de inicio (10,10), trayectoria planeada, pose actual y estrella de meta
        sx, sy, sdir = d["start_x"], d["start_y"], d["start_dir"]
        self.ax.plot(sx, sy, marker="s", markersize=11, color="#1D4ED8", markeredgecolor="#FFFFFF", markeredgewidth=1.3, zorder=5)
        dx_arr = [0, 0.34, 0, -0.34][sdir % 4]
        dy_arr = [0.34, 0, -0.34, 0][sdir % 4]
        self.ax.add_patch(FancyArrow(sx, sy, dx_arr, dy_arr, width=0.08, head_width=0.24, head_length=0.17, color="#F59E0B", zorder=6))

        if len(self.path_coords) >= 2:
            px = [p[0] for p in self.path_coords]
            py = [p[1] for p in self.path_coords]
            self.ax.plot(px, py, "-", color="#93C5FD", linewidth=6.0, alpha=0.55, solid_capstyle="round", zorder=5)
            self.ax.plot(px, py, "-o", color="#1D4ED8", linewidth=2.4, markersize=5, markerfacecolor="#FFFFFF", markeredgecolor="#1D4ED8", zorder=6)

        if self.robot_pose is not None:
            rx, ry, rdir = self.robot_pose
            self.ax.plot(rx, ry, marker="o", markersize=13, color="#0F766E", markeredgecolor="#FFFFFF", markeredgewidth=1.5, zorder=7)
            rdx = [0, 0.32, 0, -0.32][rdir % 4]
            rdy = [0.32, 0, -0.32, 0][rdir % 4]
            self.ax.add_patch(FancyArrow(rx, ry, rdx, rdy, width=0.07, head_width=0.22, head_length=0.15, color="#14B8A6", zorder=8))

        if self.selected_goal:
            gx, gy = self.selected_goal
            self.ax.plot(gx, gy, marker="*", markersize=17, color="#DC2626", markeredgecolor="#FFFFFF", markeredgewidth=0.9, zorder=9)

        self.ax.set_xlim(x0 - 0.5, x1 + 0.5)
        self.ax.set_ylim(y0 - 0.5, y1 + 0.5)
        self.ax.set_xticks(range(x0, x1 + 1))
        self.ax.set_yticks(range(y0, y1 + 1))
        self.ax.tick_params(colors=PALETTE["muted"], labelsize=8.5)
        self.ax.set_aspect("equal")

        cell_cm = d["cell_mm"] / 10.0
        self.ax.set_title(
            f"Mapa de Rejilla de Ocupacion A* (celda = {cell_cm:.1f} cm, arena {self._arena_text()})",
            fontsize=10.5, fontweight="bold", color=PALETTE["header_bg"], pad=10,
        )
        self.ax.set_xlabel("X (celdas)", fontsize=9, color=PALETTE["text"])
        self.ax.set_ylabel("Y (celdas)", fontsize=9, color=PALETTE["text"])

        legend_items = [
            Patch(facecolor="#FFFFFF", edgecolor="#94A3B8", label="Libre"),
            Patch(facecolor="#D1FAE5", edgecolor="#6EE7B7", label="Visitada"),
            Patch(facecolor="#1E293B", edgecolor="#0F172A", hatch="///", label="Ocupada"),
            Patch(facecolor="#E2E8F0", edgecolor="#CBD5E1", label="Desconocida"),
            Patch(facecolor="#1D4ED8", edgecolor="#FFFFFF", label="Inicio / Ruta A*"),
            Patch(facecolor="#0F766E", edgecolor="#FFFFFF", label="Robot"),
        ]
        if self.selected_goal:
            legend_items.append(Patch(facecolor="#DC2626", edgecolor="#FFFFFF", label="Destino"))
        self.ax.legend(
            handles=legend_items, loc="upper right", fontsize=8,
            frameon=True, fancybox=True, facecolor="#FFFFFF", edgecolor=PALETTE["border"], framealpha=0.95,
        )
        self.fig.tight_layout()
        self.canvas.draw()

    def _export_map(self):
        """Exporta el mapa actual como figura PNG de 300 DPI y respaldo JSON en datos_pruebas/."""
        if not self.map_data:
            messagebox.showinfo("Sin datos", "Lee primero el mapa desde la EEPROM.")
            return
        os.makedirs(DATA_DIR, exist_ok=True)
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        png_path = os.path.join(DATA_DIR, f"mapa_ocupacion_{ts}.png")
        json_path = os.path.join(DATA_DIR, f"mapa_ocupacion_{ts}.json")
        self.fig.savefig(png_path, dpi=300, facecolor="#FFFFFF", edgecolor="none")
        with open(json_path, "w", encoding="utf-8") as f:
            json.dump({"map": self.map_data, "path": self.path_coords, "pose": self.robot_pose,
                       "arena_cm": int(self.arena_cm_var.get())}, f, indent=2)
        messagebox.showinfo("Exportado", f"Guardado:\n{png_path}\n{json_path}")

    def _on_close(self):
        if self.robot:
            self.robot.close()
        self.destroy()


if __name__ == "__main__":
    app = VisorMapaApp()
    app.mainloop()
