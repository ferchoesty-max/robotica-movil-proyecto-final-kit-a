"""
banco_pruebas_gui.py
Interfaz interactiva de escritorio (Tkinter + Matplotlib) para:
  1) Verificacion de hardware, polaridad de motores, encoders, HC-SR04 y EEPROM
  2) Sintonizacion PID independiente por rueda con graficas y metricas
  3) Calibracion y prueba de primitivas de movimiento en rejilla
"""

import csv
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

from robot_serial import (
    CELL_PRESETS,
    RobotSerial,
    compute_scaled_cell_ticks,
    detect_robot_port,
    list_all_transports,
    load_arena_config,
    load_cell_config,
    save_arena_config,
)
from ui_widgets import (
    DistanceBar,
    FONTS,
    HeaderBar,
    MetricCard,
    PALETTE,
    ScrollableFrame,
    SectionCard,
    SliderField,
    StatusBadge,
    append_console_line,
    apply_lab_theme,
    enable_high_dpi,
    style_console,
    style_matplotlib_axes,
)


BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA_DIR = os.path.join(BASE_DIR, "datos_pruebas")

# (clave CFG, etiqueta, min, max, paso, unidad, default_fabrica) -> deslizadores pestana 3
SPEED_SLIDERS = [
    ("cruiseSpeedCmS", "Velocidad crucero (F)", 6.0, 30.0, 0.5, "cm/s", 13.0),
    ("revSpeedCmS", "Velocidad reversa (B)", 6.0, 30.0, 0.5, "cm/s", 12.0),
    ("turnSpeedCmS", "Velocidad de giro (L/R)", 5.0, 25.0, 0.5, "cm/s", 9.0),
    ("kSync", "Sincronizacion kSync", 0.0, 2.0, 0.05, "", 0.65),
]
# Presets (crucero, reversa, giro) en cm/s. "Normal" = valores de fabrica del firmware.
SPEED_PRESETS = {
    "Lento": (10.0, 9.0, 7.0),
    "Normal": (13.0, 12.0, 9.0),
    "Rapido": (18.0, 15.0, 11.0),
}
INT_CFG_KEYS = ("useChangeEdges", "ticksPerCellFwd", "ticksPerCellRev", "ticksTurnLeft90", "ticksTurnRight90")

DEFAULT_CAL_VALUES = {
    "wheelDiameterCm": 6.5,
    "trackWidthCm": 14.5,
    "cellSizeCm": 30.0,
    "useChangeEdges": 1,
    "ticksPerCellFwd": 58,
    "ticksPerCellRev": 58,
    "ticksTurnLeft90": 22,
    "ticksTurnRight90": 22,
}

DEFAULT_PID_VALUES = {
    "kpL": 1.3,
    "kiL": 5.5,
    "kdL": 0.04,
    "ffMinL": 18.0,
    "ffSlopeL": 1.75,
    "kpR": 1.3,
    "kiR": 5.5,
    "kdR": 0.04,
    "ffMinR": 20.0,
    "ffSlopeR": 1.95,
}


def compute_step_metrics(t_sec: list[float], sp: list[float], vel: list[float]) -> dict[str, Optional[float]]:
    """Calcula error en estado estable, sobrepaso %, tiempo de subida y establecimiento."""
    if not t_sec or not sp or not vel:
        return {"ess": 0.0, "ess_pct": 0.0, "ov_pct": 0.0, "tr_ms": None, "ts_ms": None}

    target = sp[-1]
    half = max(1, len(t_sec) // 2)
    ess = sum(abs(sp[i] - vel[i]) for i in range(half, len(t_sec))) / max(1, len(t_sec) - half)
    ess_pct = (ess / target * 100.0) if target > 0.1 else 0.0
    peak = max(vel)
    ov_pct = max(0.0, (peak - target) / target * 100.0) if target > 0.1 else 0.0

    tr_ms: Optional[float] = None
    ts_ms: Optional[float] = None
    if target > 0.1:
        t10 = next((t_sec[i] for i, v in enumerate(vel) if v >= 0.10 * target), None)
        t90 = next((t_sec[i] for i, v in enumerate(vel) if v >= 0.90 * target), None)
        if t10 is not None and t90 is not None and t90 >= t10:
            tr_ms = (t90 - t10) * 1000.0

        band = max(0.5, 0.10 * target)
        last_out = -1
        for i, v in enumerate(vel):
            if abs(v - target) > band:
                last_out = i
        if last_out == -1:
            ts_ms = t_sec[0] * 1000.0
        elif last_out + 1 < len(t_sec):
            ts_ms = t_sec[last_out + 1] * 1000.0

    return {"ess": ess, "ess_pct": ess_pct, "ov_pct": ov_pct, "tr_ms": tr_ms, "ts_ms": ts_ms}


class BancoPruebasApp(tk.Tk):
    """Aplicacion Tkinter de banco de pruebas: hardware, PID dual, velocidades y primitivas."""

    def __init__(self):
        """Inicializa estado interno, locks de I/O, pestanas y deteccion de puertos."""
        enable_high_dpi()
        super().__init__()
        apply_lab_theme(self)

        self.title("Banco de Pruebas y Sintonizacion PID — Kit A LaVIRIA")
        self.geometry("1220x810")
        self.minsize(1000, 700)

        self.robot: RobotSerial | None = None
        self.cfg: dict[str, float] = {}
        self.streaming = False
        self.busy = False
        self.pid_rows: list[list[float]] = []
        self._io_lock = threading.Lock()
        self._pending_cfg: dict[str, float] = {}
        self._cfg_worker_active = False
        self._ticks_ref: tuple[float, float, float] = (
            DEFAULT_CAL_VALUES["cellSizeCm"],
            float(DEFAULT_CAL_VALUES["ticksPerCellFwd"]),
            float(DEFAULT_CAL_VALUES["ticksPerCellRev"]),
        )
        self._suppress_ticks_trace = False

        self._build_topbar()
        self._build_tabs()
        self._highlight_speed_preset()
        self._highlight_cell_preset()
        self._refresh_ports()
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    # ------------------------------------------------------------------ UI
    def _build_topbar(self):
        self.port_var = tk.StringVar()
        self.status_var = tk.StringVar(value="Desconectado")
        self.header = HeaderBar(
            self,
            title="Banco de Pruebas y Sintonizacion PID",
            subtitle="Kit A LaVIRIA · UGTO — Diagnostico HW, PID Dual, Velocidades y EEPROM",
            port_var=self.port_var,
            on_refresh=self._refresh_ports,
            on_connect=self._toggle_connect,
            on_stop=self._emergency_stop,
        )
        self.header.pack(fill=tk.X)
        self.port_combo = self.header.port_combo
        self.btn_connect = self.header.btn_connect

    def _set_connection_status(self, kind: str, text: str) -> None:
        self.status_var.set(text)
        self.header.status_badge.set_state(kind, text)

    def _build_tabs(self):
        """Crea el cuaderno con las 3 pestanas principales de diagnostico y calibracion."""
        self.nb = ttk.Notebook(self)
        self.nb.pack(fill=tk.BOTH, expand=True, padx=10, pady=(4, 10))

        self.tab_hw = ttk.Frame(self.nb, padding=10)
        self.tab_pid = ttk.Frame(self.nb, padding=10)
        self.tab_prim = ttk.Frame(self.nb, padding=10)

        self.nb.add(self.tab_hw, text="  1. Hardware y Sensores  ")
        self.nb.add(self.tab_pid, text="  2. Sintonizacion PID y Graficas  ")
        self.nb.add(self.tab_prim, text="  3. Primitivas, Velocidades y Calibracion  ")

        self._build_tab_hw()
        self._build_tab_pid()
        self._build_tab_prim()

    def _build_tab_hw(self):
        """Pestana 1: pulsos de motor, polaridad, verificacion EEPROM y lectura HC-SR04/encoders."""
        left_card = SectionCard(self.tab_hw, "Motores, Polaridad y EEPROM", "Llantas elevadas")
        left_card.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 8))
        left = left_card.body

        self.test_pwm_var = tk.IntVar(value=140)
        self.test_ms_var = tk.IntVar(value=600)
        SliderField(left, "PWM de prueba", 60, 255, 5, "/255", self.test_pwm_var, label_width=18).pack(fill=tk.X, pady=3)
        SliderField(left, "Duracion del pulso", 200, 2500, 100, "ms", self.test_ms_var, label_width=18).pack(fill=tk.X, pady=3)

        btns = ttk.Frame(left, style="Card.TFrame")
        btns.pack(fill=tk.X, pady=10)
        ttk.Button(btns, text="Izq Adelante", command=lambda: self._pulse_motor(1, 0)).grid(row=0, column=0, padx=4, pady=4, sticky="ew")
        ttk.Button(btns, text="Izq Atras",    command=lambda: self._pulse_motor(-1, 0)).grid(row=0, column=1, padx=4, pady=4, sticky="ew")
        ttk.Button(btns, text="Der Adelante", command=lambda: self._pulse_motor(0, 1)).grid(row=1, column=0, padx=4, pady=4, sticky="ew")
        ttk.Button(btns, text="Der Atras",    command=lambda: self._pulse_motor(0, -1)).grid(row=1, column=1, padx=4, pady=4, sticky="ew")
        ttk.Button(btns, text="Ambas Ruedas Adelante", style="Primary.TButton",
                   command=lambda: self._pulse_motor(1, 1)).grid(row=2, column=0, columnspan=2, padx=4, pady=(6, 2), sticky="ew")
        btns.columnconfigure(0, weight=1)
        btns.columnconfigure(1, weight=1)

        self.inv_l_var = tk.IntVar(value=0)
        self.inv_r_var = tk.IntVar(value=0)
        inv_f = ttk.Frame(left, style="CardAlt.TFrame", padding=8)
        inv_f.pack(fill=tk.X, pady=6)
        ttk.Checkbutton(inv_f, text="Invertir motor izquierdo (D9 / D4 / D5)", variable=self.inv_l_var,
                        style="Card.TCheckbutton",
                        command=lambda: self._push_cfg_key("invertLeft", self.inv_l_var.get())).pack(anchor="w", pady=1)
        ttk.Checkbutton(inv_f, text="Invertir motor derecho (D10 / D6 / D7)", variable=self.inv_r_var,
                        style="Card.TCheckbutton",
                        command=lambda: self._push_cfg_key("invertRight", self.inv_r_var.get())).pack(anchor="w", pady=1)

        self.mot_result_var = tk.StringVar(value="Ultima prueba: --")
        tk.Label(
            left, textvariable=self.mot_result_var, bg=PALETTE["primary_soft"], fg=PALETTE["primary"],
            font=FONTS["mono"], padx=8, pady=6, anchor="w",
        ).pack(fill=tk.X, pady=(4, 8))

        ee_f = ttk.Frame(left, style="Card.TFrame")
        ee_f.pack(fill=tk.X, pady=(2, 4))
        ttk.Button(ee_f, text="Guardar Polaridad/Umbrales en EEPROM", style="Success.TButton",
                   command=self._save_eeprom).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 6))
        ttk.Button(ee_f, text="Verificar EEPROM (CRC)", command=self._test_eeprom).pack(side=tk.LEFT)

        chips = ttk.Frame(left, style="Card.TFrame")
        chips.pack(fill=tk.X, pady=(6, 2))
        ttk.Label(chips, text="Estado CRC:", style="CardMuted.TLabel").pack(side=tk.LEFT, padx=(0, 6))
        self.ee_chips: dict[str, StatusBadge] = {}
        for k, lbl in [("calib", "Calib: --"), ("map", "Mapa: --"), ("goal", "Meta: --")]:
            b = StatusBadge(chips, text=lbl, kind="idle")
            b.pack(side=tk.LEFT, padx=3)
            self.ee_chips[k] = b

        self.eeprom_status_var = tk.StringVar(value="EEPROM: sin verificar")
        ttk.Label(left, textvariable=self.eeprom_status_var, style="CardMuted.TLabel").pack(anchor="w", pady=(4, 0))

        # --- Panel derecho: sensores ---
        right_card = SectionCard(self.tab_hw, "Lectura en Vivo · HC-SR04 y Encoders", "D13/D12, A1/A0, D2/D3")
        right_card.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=(8, 0))
        right = right_card.body

        ctrl = ttk.Frame(right, style="Card.TFrame")
        ctrl.pack(fill=tk.X, pady=(0, 8))
        ttk.Button(ctrl, text="Leer Una Vez", style="Primary.TButton", command=self._read_sens_once).pack(side=tk.LEFT, padx=(0, 6))
        self.btn_stream = ttk.Button(ctrl, text="Iniciar Stream (10 Hz)", style="Teal.TButton", command=self._toggle_stream)
        self.btn_stream.pack(side=tk.LEFT, padx=(0, 6))
        ttk.Button(ctrl, text="Reset Ticks", command=self._reset_ticks).pack(side=tk.LEFT)

        self.dist_bar_l = DistanceBar(right, "HC-SR04 Izquierdo")
        self.dist_bar_l.pack(fill=tk.X, pady=4)
        self.dist_bar_r = DistanceBar(right, "HC-SR04 Derecho")
        self.dist_bar_r.pack(fill=tk.X, pady=4)

        self.sens_dl_var = tk.StringVar(value="HC-SR04 Izquierdo: -- cm")
        self.sens_dr_var = tk.StringVar(value="HC-SR04 Derecho:   -- cm")
        self.sens_tl_var = tk.StringVar(value="Ticks Izquierdo:   --")
        self.sens_tr_var = tk.StringVar(value="Ticks Derecho:     --")
        self.sens_blk_var = tk.StringVar(value="Estado Frontal: --")

        tick_row = ttk.Frame(right, style="Card.TFrame")
        tick_row.pack(fill=tk.X, pady=(8, 6))
        self.card_ticks_l = MetricCard(tick_row, "Encoder Izquierdo (D2)", "--", "flancos acumulados", PALETTE["primary"])
        self.card_ticks_l.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 6))
        self.card_ticks_r = MetricCard(tick_row, "Encoder Derecho (D3)", "--", "flancos acumulados", PALETTE["teal"])
        self.card_ticks_r.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(6, 0))

        self.front_banner = tk.Label(
            right, text="ESTADO FRONTAL: SIN LECTURA", bg="#E2E8F0", fg=PALETTE["muted"],
            font=FONTS["section"], pady=7, padx=10,
        )
        self.front_banner.pack(fill=tk.X, pady=(4, 10))

        thr_box = ttk.Frame(right, style="CardAlt.TFrame", padding=10)
        thr_box.pack(fill=tk.X, pady=(2, 0))
        ttk.Label(thr_box, text="Umbrales Obstaculo Angulado (cm)", style="CardBold.TLabel").pack(anchor="w", pady=(0, 6))
        self.obs_both_var = tk.DoubleVar(value=28.0)
        self.obs_single_var = tk.DoubleVar(value=18.0)
        self.safety_stop_var = tk.DoubleVar(value=12.0)

        for lbl, var, lo, hi in [
            ("Ambos sensores <", self.obs_both_var, 10, 60),
            ("Un sensor <", self.obs_single_var, 8, 45),
            ("Paro emergencia <", self.safety_stop_var, 5, 30),
        ]:
            SliderField(thr_box, lbl, lo, hi, 0.5, "cm", var, label_width=17, length=150).pack(fill=tk.X, pady=2)
        ttk.Button(thr_box, text="Aplicar Umbrales al Robot", style="Primary.TButton",
                   command=self._apply_thresholds).pack(fill=tk.X, pady=(8, 0))

    def _build_tab_pid(self):
        """Pestana 2: consignas escalon, ganancias PID por rueda, KPIs y graficas en tiempo real."""
        ctrl_scroll = ScrollableFrame(self.tab_pid, width=345)
        ctrl_scroll.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))
        ctrl = ctrl_scroll.inner

        sp_card = SectionCard(ctrl, "Prueba Escalon PID", "Solo USB 115200")
        sp_card.pack(fill=tk.X, pady=(0, 8))
        sp_f = sp_card.body

        self.sp_l_var = tk.DoubleVar(value=15.0)
        self.sp_r_var = tk.DoubleVar(value=15.0)
        self.pid_ms_var = tk.IntVar(value=2500)
        self.sp_link_var = tk.IntVar(value=1)
        SliderField(sp_f, "Consigna Izq", 0, 35, 0.5, "cm/s", self.sp_l_var, label_width=12, length=120,
                    on_change=lambda v: self._link_setpoints("L", v)).pack(fill=tk.X, pady=2)
        SliderField(sp_f, "Consigna Der", 0, 35, 0.5, "cm/s", self.sp_r_var, label_width=12, length=120,
                    on_change=lambda v: self._link_setpoints("R", v)).pack(fill=tk.X, pady=2)
        ttk.Checkbutton(sp_f, text="Misma consigna en ambas ruedas", variable=self.sp_link_var,
                        style="Card.TCheckbutton").pack(anchor="w", pady=3)
        SliderField(sp_f, "Duracion", 1000, 6000, 250, "ms", self.pid_ms_var, label_width=12, length=120).pack(fill=tk.X, pady=2)
        ttk.Button(sp_f, text="Ejecutar Escalon PID", style="Primary.TButton",
                   command=self._run_pid_test).pack(fill=tk.X, pady=(8, 0))

        gains_card = SectionCard(ctrl, "Ganancias PID Independientes", "Feedforward + anti-windup")
        gains_card.pack(fill=tk.X, pady=(0, 8))
        gains_f = gains_card.body

        ttk.Label(gains_f, text="Parametro", style="CardBold.TLabel").grid(row=0, column=0, sticky="w", pady=(0, 4))
        ttk.Label(gains_f, text="Izq", style="CardBold.TLabel").grid(row=0, column=1, pady=(0, 4))
        ttk.Label(gains_f, text="Der", style="CardBold.TLabel").grid(row=0, column=2, pady=(0, 4))

        self.pid_vars: dict[str, tk.DoubleVar] = {}
        gain_rows = [
            ("Kp", "kpL", "kpR"),
            ("Ki", "kiL", "kiR"),
            ("Kd", "kdL", "kdR"),
            ("FF Min", "ffMinL", "ffMinR"),
            ("FF Pend", "ffSlopeL", "ffSlopeR"),
        ]
        for r_idx, (label, kL, kR) in enumerate(gain_rows, start=1):
            vL = tk.DoubleVar(value=DEFAULT_PID_VALUES[kL])
            vR = tk.DoubleVar(value=DEFAULT_PID_VALUES[kR])
            self.pid_vars[kL] = vL
            self.pid_vars[kR] = vR
            ttk.Label(gains_f, text=label, style="Card.TLabel").grid(row=r_idx, column=0, sticky="w", pady=2, padx=(0, 6))
            ttk.Entry(gains_f, textvariable=vL, width=9, justify="right").grid(row=r_idx, column=1, padx=3, pady=2)
            ttk.Entry(gains_f, textvariable=vR, width=9, justify="right").grid(row=r_idx, column=2, padx=3, pady=2)

        btn_row = len(gain_rows) + 1
        ttk.Button(gains_f, text="Aplicar Ganancias (RAM)", style="Primary.TButton",
                   command=self._apply_pid_gains).grid(row=btn_row, column=0, columnspan=3, sticky="ew", pady=(8, 3))
        ttk.Button(gains_f, text="Guardar en EEPROM", style="Success.TButton",
                   command=self._save_eeprom).grid(row=btn_row + 1, column=0, columnspan=3, sticky="ew", pady=2)

        ttk.Button(ctrl, text="Exportar Grafica 300 DPI + CSV", style="Teal.TButton",
                   command=self._export_pid_data).pack(fill=tk.X, pady=(2, 6))

        self.pid_metrics_var = tk.StringVar(value="Metricas: ejecuta una prueba escalon.")

        # --- Panel derecho: KPIs + grafica ---
        right_col = ttk.Frame(self.tab_pid)
        right_col.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        kpi_row = ttk.Frame(right_col)
        kpi_row.pack(fill=tk.X, pady=(0, 8))
        self.kpi_ess = MetricCard(kpi_row, "Error Estacionario (Ess)", "--", "Izq / Der", PALETTE["primary"])
        self.kpi_mp = MetricCard(kpi_row, "Sobrepaso Max (Mp)", "--", "Izq / Der", PALETTE["warning"])
        self.kpi_tr = MetricCard(kpi_row, "Tiempo Subida (tr)", "--", "10% -> 90%", PALETTE["teal"])
        self.kpi_ts = MetricCard(kpi_row, "Establecimiento (ts)", "--", "banda ±10%", PALETTE["success"])
        for i, card in enumerate((self.kpi_ess, self.kpi_mp, self.kpi_tr, self.kpi_ts)):
            card.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0 if i == 0 else 6, 0))

        plot_card = SectionCard(right_col, "Respuesta Temporal al Escalon", "Exportacion 300 DPI fondo blanco")
        plot_card.pack(fill=tk.BOTH, expand=True)

        self.fig = Figure(figsize=(6.8, 5.0), dpi=100, facecolor="#FFFFFF")
        self.ax_vel = self.fig.add_subplot(211)
        self.ax_pwm = self.fig.add_subplot(212, sharex=self.ax_vel)
        self._draw_empty_pid_plot()
        self.canvas = FigureCanvasTkAgg(self.fig, master=plot_card.body)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    def _draw_empty_pid_plot(self):
        self.ax_vel.clear()
        self.ax_pwm.clear()
        style_matplotlib_axes(self.ax_vel)
        style_matplotlib_axes(self.ax_pwm)
        self.ax_vel.set_title("Respuesta al Escalon PID Independiente por Rueda", fontsize=10, fontweight="bold", color=PALETTE["header_bg"])
        self.ax_vel.set_ylabel("Velocidad (cm/s)")
        self.ax_vel.text(0.5, 0.5, "Conecta por USB y pulsa 'Ejecutar Escalon PID'",
                         ha="center", va="center", transform=self.ax_vel.transAxes, color=PALETTE["muted"], fontsize=9.5)
        self.ax_pwm.set_ylabel("PWM (0-255)")
        self.ax_pwm.set_xlabel("Tiempo (s)")
        self.ax_pwm.set_ylim(0, 265)
        self.fig.tight_layout(pad=2.0)

    def _build_tab_prim(self):
        """Pestana 3: deslizadores de velocidad, tamano de celda, ticks y cruceta de primitivas."""
        left_scroll = ScrollableFrame(self.tab_prim, width=455)
        left_scroll.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))
        left = left_scroll.inner

        spd_card = SectionCard(left, "Velocidades de Movimiento (Deslizadores)", "Aplica en vivo en RAM")
        spd_card.pack(fill=tk.X, pady=(0, 8))
        spd = spd_card.body

        self.cal_vars: dict[str, tk.DoubleVar] = {}
        for k, lbl, lo, hi, step, unit, default_val in SPEED_SLIDERS:
            v = tk.DoubleVar(value=default_val)
            self.cal_vars[k] = v
            SliderField(
                spd, lbl, lo, hi, step, unit, v, label_width=21, length=140,
                on_change=lambda _val, key=k: self._on_speed_slide(key),
                on_release=lambda val, key=k: self._on_speed_release(key, val),
            ).pack(fill=tk.X, pady=2)

        preset_f = ttk.Frame(spd, style="Card.TFrame")
        preset_f.pack(fill=tk.X, pady=(8, 4))
        ttk.Label(preset_f, text="Presets:", style="CardBold.TLabel").pack(side=tk.LEFT, padx=(0, 6))
        self.preset_buttons: dict[str, ttk.Button] = {}
        for name in SPEED_PRESETS:
            b = ttk.Button(
                preset_f, text=name, width=9, style="Preset.TButton",
                command=lambda n=name: self._apply_speed_preset(n),
            )
            b.pack(side=tk.LEFT, padx=3)
            self.preset_buttons[name] = b

        self.live_apply_var = tk.IntVar(value=1)
        ttk.Checkbutton(spd, text="Enviar al robot al soltar el deslizador (solo RAM)", variable=self.live_apply_var,
                        style="Card.TCheckbutton").pack(anchor="w", pady=(4, 2))
        self.speed_status_var = tk.StringVar(value="Tip: los deslizadores aplican en RAM; usa 'Guardar Todo en EEPROM' para fijarlos.")
        tk.Label(
            spd, textvariable=self.speed_status_var, bg=PALETTE["primary_soft"], fg=PALETTE["primary"],
            font=FONTS["small"], wraplength=395, justify=tk.LEFT, padx=8, pady=5,
        ).pack(fill=tk.X, pady=(4, 6))

        btn_spd = ttk.Frame(spd, style="Card.TFrame")
        btn_spd.pack(fill=tk.X)
        ttk.Button(btn_spd, text="Aplicar Parametros (RAM)", style="Primary.TButton",
                   command=self._apply_cal_params).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        ttk.Button(btn_spd, text="Guardar Todo en EEPROM", style="Success.TButton",
                   command=self._save_eeprom).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(4, 0))

        cell_card = SectionCard(left, "Tamano de Celda (Rejilla)", "Escala ticks automaticamente")
        cell_card.pack(fill=tk.X, pady=(0, 8))
        cc = cell_card.body
        init_cell_cm = load_cell_config(DEFAULT_CAL_VALUES["cellSizeCm"])
        init_fwd, init_rev = compute_scaled_cell_ticks(
            DEFAULT_CAL_VALUES["cellSizeCm"], init_cell_cm,
            DEFAULT_CAL_VALUES["ticksPerCellFwd"], DEFAULT_CAL_VALUES["ticksPerCellRev"],
        )
        self.cal_vars["cellSizeCm"] = tk.DoubleVar(value=init_cell_cm)
        self._ticks_ref = (init_cell_cm, float(init_fwd), float(init_rev))

        SliderField(
            cc, "Tamano de celda", 15.0, 50.0, 1.0, "cm",
            variable=self.cal_vars["cellSizeCm"], label_width=17, length=155,
            on_change=lambda val: self._on_cell_change(val),
            on_release=lambda val: self._on_cell_release(val),
        ).pack(fill=tk.X, pady=2)

        cell_pre_f = ttk.Frame(cc, style="Card.TFrame")
        cell_pre_f.pack(fill=tk.X, pady=(6, 4))
        ttk.Label(cell_pre_f, text="Presets:", style="CardBold.TLabel").pack(side=tk.LEFT, padx=(0, 6))
        self.cell_preset_buttons: dict[int, ttk.Button] = {}
        for cm in CELL_PRESETS:
            cm_i = int(round(cm))
            b = ttk.Button(
                cell_pre_f, text=f"{cm_i} cm", width=7, style="Preset.TButton",
                command=lambda val=cm: self._apply_cell_preset(val),
            )
            b.pack(side=tk.LEFT, padx=2)
            self.cell_preset_buttons[cm_i] = b

        self.auto_scale_ticks_var = tk.IntVar(value=1)
        ttk.Checkbutton(
            cc, text="Auto-escalar ticks F/B proporcionalmente",
            variable=self.auto_scale_ticks_var, style="Card.TCheckbutton",
        ).pack(anchor="w", pady=(2, 4))

        self.cell_ratio_var = tk.StringVar()
        tk.Label(
            cc, textvariable=self.cell_ratio_var, bg=PALETTE["teal_soft"], fg=PALETTE["teal"],
            font=FONTS["mono"], padx=8, pady=4, anchor="w",
        ).pack(fill=tk.X)

        geo_card = SectionCard(left, "Calibracion Geometrica y Ticks", "Valores fisicos del Kit A")
        geo_card.pack(fill=tk.X, pady=(0, 8))
        geo = geo_card.body

        cal_keys = [
            ("wheelDiameterCm", "Diametro llanta (cm)"),
            ("trackWidthCm", "Distancia entre llantas L (cm)"),
            ("useChangeEdges", "Usar flancos CHANGE (1=40, 0=20)"),
            ("ticksPerCellFwd", "Ticks 1 celda Adelante"),
            ("ticksPerCellRev", "Ticks 1 celda Atras"),
            ("ticksTurnLeft90", "Ticks Giro Izq 90"),
            ("ticksTurnRight90", "Ticks Giro Der 90"),
        ]
        for i, (k, lbl) in enumerate(cal_keys):
            def_val = init_fwd if k == "ticksPerCellFwd" else (init_rev if k == "ticksPerCellRev" else DEFAULT_CAL_VALUES[k])
            v = tk.DoubleVar(value=def_val)
            self.cal_vars[k] = v
            ttk.Label(geo, text=lbl, style="Card.TLabel").grid(row=i, column=0, sticky="w", pady=2)
            ttk.Entry(geo, textvariable=v, width=10, justify="right").grid(row=i, column=1, padx=6, pady=2)
        geo.columnconfigure(0, weight=1)

        self.cal_vars["ticksPerCellFwd"].trace_add("write", lambda *_: self._on_manual_ticks_edit())
        self.cal_vars["ticksPerCellRev"].trace_add("write", lambda *_: self._on_manual_ticks_edit())
        self._update_cell_ratio_label()

        ttk.Button(geo, text="Restaurar Valores Fabrica", command=self._reset_factory_cfg).grid(
            row=len(cal_keys), column=0, columnspan=2, sticky="ew", pady=(8, 0)
        )

        # --- Panel derecho: Primitivas y consola ---
        right_card = SectionCard(self.tab_prim, "Ejecucion de Primitivas y Auto-Calibracion", "En suelo o banco")
        right_card.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)
        right = right_card.body

        self.prim_safety_var = tk.IntVar(value=0)
        ttk.Checkbutton(right, text="Activar paro de seguridad HC-SR04 al avanzar (F)", variable=self.prim_safety_var,
                        style="Card.TCheckbutton").pack(anchor="w", pady=(0, 6))

        dpad_wrap = ttk.Frame(right, style="CardAlt.TFrame", padding=12)
        dpad_wrap.pack(fill=tk.X, pady=(0, 8))
        grid_btn = ttk.Frame(dpad_wrap, style="CardAlt.TFrame")
        grid_btn.pack()
        ttk.Button(grid_btn, text="▲  Avanzar 1 Celda (F)", style="Primary.TButton", width=23,
                   command=lambda: self._run_prim("F")).grid(row=0, column=1, padx=5, pady=4)
        ttk.Button(grid_btn, text="◀  Girar Izq 90° (L)", width=21,
                   command=lambda: self._run_prim("L")).grid(row=1, column=0, padx=5, pady=4)
        ttk.Button(grid_btn, text="■ STOP", style="Danger.TButton", width=12,
                   command=self._emergency_stop).grid(row=1, column=1, padx=5, pady=4)
        ttk.Button(grid_btn, text="Girar Der 90° (R)  ▶", width=21,
                   command=lambda: self._run_prim("R")).grid(row=1, column=2, padx=5, pady=4)
        ttk.Button(grid_btn, text="▼  Retroceder 1 Celda (B)", width=23,
                   command=lambda: self._run_prim("B")).grid(row=2, column=1, padx=5, pady=4)

        auto_f = ttk.Frame(right, style="Card.TFrame")
        auto_f.pack(fill=tk.X, pady=(0, 8))
        ttk.Button(auto_f, text="Prueba Cuadrado (4x F+R)", command=self._run_square_test).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 4))
        ttk.Button(auto_f, text="Alinear con Pared (ALIGN_WALL)", command=self._run_align_wall).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=4)
        ttk.Button(auto_f, text="Auto-Calibrar Giros 90° (AUTOCAL)", style="Teal.TButton",
                   command=self._run_autocal_turn).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(4, 0))

        log_hdr = ttk.Frame(right, style="Card.TFrame")
        log_hdr.pack(fill=tk.X, pady=(2, 3))
        ttk.Label(log_hdr, text="Consola de Primitivas y Calibracion", style="CardBold.TLabel").pack(side=tk.LEFT)
        ttk.Button(log_hdr, text="Limpiar", command=lambda: self.prim_log.delete("1.0", tk.END)).pack(side=tk.RIGHT)

        log_wrap = ttk.Frame(right, style="Card.TFrame")
        log_wrap.pack(fill=tk.BOTH, expand=True)
        self.prim_log = tk.Text(log_wrap, height=13, wrap=tk.WORD)
        style_console(self.prim_log)
        sb = ttk.Scrollbar(log_wrap, orient=tk.VERTICAL, command=self.prim_log.yview)
        self.prim_log.configure(yscrollcommand=sb.set)
        self.prim_log.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb.pack(side=tk.RIGHT, fill=tk.Y)

    # ------------------------------------------------------------------ Helpers
    def _highlight_speed_preset(self):
        c = round(self.cal_vars["cruiseSpeedCmS"].get(), 2)
        r = round(self.cal_vars["revSpeedCmS"].get(), 2)
        t = round(self.cal_vars["turnSpeedCmS"].get(), 2)
        for name, (pc, pr, pt) in SPEED_PRESETS.items():
            match = abs(c - pc) < 0.1 and abs(r - pr) < 0.1 and abs(t - pt) < 0.1
            self.preset_buttons[name].configure(style="PresetActive.TButton" if match else "Preset.TButton")

    def _highlight_cell_preset(self):
        cur = round(self.cal_vars["cellSizeCm"].get(), 1)
        for cm_i, btn in self.cell_preset_buttons.items():
            btn.configure(style="PresetActive.TButton" if abs(cur - cm_i) < 0.1 else "Preset.TButton")

    def _update_cell_ratio_label(self):
        try:
            cm = max(1.0, float(self.cal_vars["cellSizeCm"].get()))
            fwd = int(round(self.cal_vars["ticksPerCellFwd"].get()))
            rev = int(round(self.cal_vars["ticksPerCellRev"].get()))
        except (tk.TclError, ValueError):
            return
        self.cell_ratio_var.set(f"Celda {cm:g} cm -> Ticks F={fwd} / B={rev} ({fwd / cm:.2f} ticks/cm)")

    def _on_manual_ticks_edit(self):
        if self._suppress_ticks_trace:
            return
        try:
            cm = float(self.cal_vars["cellSizeCm"].get())
            fwd = float(self.cal_vars["ticksPerCellFwd"].get())
            rev = float(self.cal_vars["ticksPerCellRev"].get())
        except (tk.TclError, ValueError):
            return
        if cm >= 5.0 and fwd >= 5.0 and rev >= 5.0:
            self._ticks_ref = (cm, fwd, rev)
        self._update_cell_ratio_label()

    def _scale_ticks_for_cell(self, new_cell_cm: float):
        """Recalcula ticksPerCellFwd/Rev proporcionalmente respecto a la referencia _ticks_ref."""
        if not self.auto_scale_ticks_var.get():
            self._update_cell_ratio_label()
            return
        ref_cell, ref_fwd, ref_rev = self._ticks_ref
        try:
            diam = float(self.cal_vars["wheelDiameterCm"].get())
            edges = int(round(self.cal_vars["useChangeEdges"].get()))
        except (tk.TclError, ValueError):
            diam, edges = 6.5, 1
        new_fwd, new_rev = compute_scaled_cell_ticks(ref_cell, new_cell_cm, ref_fwd, ref_rev, diam, edges)
        self._suppress_ticks_trace = True
        try:
            self.cal_vars["ticksPerCellFwd"].set(new_fwd)
            self.cal_vars["ticksPerCellRev"].set(new_rev)
        finally:
            self._suppress_ticks_trace = False
        self._update_cell_ratio_label()

    def _on_cell_change(self, val: float):
        self._highlight_cell_preset()
        self._scale_ticks_for_cell(val)

    def _on_cell_release(self, val: float):
        self._highlight_cell_preset()
        self._scale_ticks_for_cell(val)
        save_arena_config(load_arena_config(), cell_cm=val)
        if self.live_apply_var.get():
            pairs: list[tuple[str, float]] = [("cellSizeCm", round(val, 1))]
            if self.auto_scale_ticks_var.get():
                pairs.append(("ticksPerCellFwd", int(round(self.cal_vars["ticksPerCellFwd"].get()))))
                pairs.append(("ticksPerCellRev", int(round(self.cal_vars["ticksPerCellRev"].get()))))
            self._send_cfg_async(pairs)

    def _apply_cell_preset(self, cm: float):
        self.cal_vars["cellSizeCm"].set(cm)
        self._on_cell_release(cm)

    def _refresh_ports(self):
        cands = list_all_transports()
        devs = [d for d, _ in cands]
        self.port_combo["values"] = devs
        bt_pref = [
            d for d, desc in cands
            if d.startswith("rfcomm://") and any(k in desc.upper() for k in ("HC-05", "HC05", "HC-06", "ROBOT"))
        ]
        auto = detect_robot_port()
        if auto and auto in devs:
            self.port_var.set(auto)
        elif bt_pref:
            self.port_var.set(bt_pref[0])
        elif devs:
            self.port_var.set(devs[0])

    def _stop_stream_if_active(self):
        if not self.streaming:
            return
        self.streaming = False
        self.btn_stream.config(text="Iniciar Stream (10 Hz)")
        if self.robot:
            try:
                self.robot.send_line("STREAM_SENS,0")
                time.sleep(0.08)
            except (ConnectionError, OSError):
                pass

    def _mark_disconnected(self, reason: str):
        self.streaming = False
        self.busy = False
        if self.robot:
            try:
                self.robot.close()
            except Exception:
                pass
            self.robot = None
        self.btn_stream.config(text="Iniciar Stream (10 Hz)")
        self.btn_connect.config(text="Conectar", style="Primary.TButton")
        self._set_connection_status("idle", "Desconectado")
        if reason:
            self._log_prim(f"[DESCONECTADO] {reason}")

    def _call_with_bt_retry(self, fn):
        """Serializa acceso I/O bajo _io_lock y reintenta una vez si se pierde RFCOMM."""
        self._stop_stream_if_active()
        with self._io_lock:
            try:
                return fn()
            except (ConnectionError, OSError) as e:
                if self.robot and self.robot.is_bluetooth:
                    try:
                        self.robot.reconnect()
                        return fn()
                    except Exception as e2:
                        self._mark_disconnected(str(e2))
                        messagebox.showerror("Conexion perdida", f"Se perdio el enlace Bluetooth y fallo la reconexion:\n{e2}")
                        return None
                self._mark_disconnected(str(e))
                messagebox.showerror("Conexion perdida", str(e))
                return None

    def _toggle_connect(self):
        """Conecta o desconecta el robot por USB o RFCOMM y descarga su configuracion EEPROM."""
        if self.robot:
            self._stop_stream_if_active()
            self.robot.close()
            self.robot = None
            self.btn_connect.config(text="Conectar", style="Primary.TButton")
            self._set_connection_status("idle", "Desconectado")
            return

        port = self.port_var.get().strip() or None
        self._set_connection_status("warn", f"Conectando a {port or 'auto'}...")
        self.update_idletasks()
        try:
            rs = RobotSerial(port=port)
            sketch = rs.connect()
            self.robot = rs
            self.btn_connect.config(text="Desconectar", style="TButton")
            kind = "bt" if rs.is_bluetooth else "usb"
            mode_lbl = "BT RFCOMM" if rs.is_bluetooth else "USB"
            self._set_connection_status(kind, f"{mode_lbl}: {rs.port_name} [{sketch}]")
            if "01_DIAGNOSTICO" in sketch or "ROBOT_KIT_A" in sketch:
                self._load_config_from_robot()
            else:
                messagebox.showwarning(
                    "Sketch diferente",
                    f"El robot tiene cargado '{sketch}'. Sube el firmware unificado 'robot_kit_a'."
                )
        except Exception as e:
            messagebox.showerror("Error de conexion", str(e))
            self._set_connection_status("idle", "Desconectado")

    def _ensure_connected(self) -> bool:
        if not self.robot:
            messagebox.showinfo("Sin conexion", "Conecta primero el robot (USB o Bluetooth RFCOMM).")
            return False
        if self.busy:
            messagebox.showinfo("Ocupado", "Espera a que termine la prueba actual.")
            return False
        return True

    def _load_config_from_robot(self):
        """Consulta GET_CFG y sincroniza todos los controles, checkboxes y deslizadores de la GUI."""
        if not self.robot:
            return
        cfg = self._call_with_bt_retry(lambda: self.robot.get_config())
        if cfg is None:
            return
        self.cfg = cfg
        self.inv_l_var.set(int(self.cfg.get("invertLeft", 0)))
        self.inv_r_var.set(int(self.cfg.get("invertRight", 0)))
        self.obs_both_var.set(self.cfg.get("obsBothCm", 28.0))
        self.obs_single_var.set(self.cfg.get("obsSingleCm", 18.0))
        self.safety_stop_var.set(self.cfg.get("safetyStopCm", 12.0))
        for k, var in self.pid_vars.items():
            if k in self.cfg:
                var.set(self.cfg[k])
        self._suppress_ticks_trace = True
        try:
            for k, var in self.cal_vars.items():
                if k in self.cfg:
                    var.set(self.cfg[k])
        finally:
            self._suppress_ticks_trace = False
        self._ticks_ref = (
            float(self.cal_vars["cellSizeCm"].get()),
            float(self.cal_vars["ticksPerCellFwd"].get()),
            float(self.cal_vars["ticksPerCellRev"].get()),
        )
        self._highlight_speed_preset()
        self._highlight_cell_preset()
        self._update_cell_ratio_label()

    def _push_cfg_key(self, key: str, val: float):
        if self.robot and not self.busy:
            self._call_with_bt_retry(lambda: self.robot.set_config(key, val))

    def _link_setpoints(self, side: str, value: float):
        """Si esta activado, mover una consigna PID mueve tambien la otra."""
        if not self.sp_link_var.get():
            return
        other = self.sp_r_var if side == "L" else self.sp_l_var
        if abs(other.get() - value) > 1e-6:
            other.set(value)

    def _send_cfg_async(self, pairs: list[tuple[str, float]]):
        """Encola SET_CFG y los envia en segundo plano coalesciendo valores repetidos."""
        if not self.robot:
            self.speed_status_var.set("Sin conexion: los valores se aplicaran al conectar y pulsar 'Aplicar'.")
            return
        if self.busy:
            self.speed_status_var.set("Robot ocupado: pulsa 'Aplicar Parametros' cuando termine.")
            return
        self._stop_stream_if_active()

        with self._io_lock:
            for k, v in pairs:
                self._pending_cfg[k] = v
            if self._cfg_worker_active:
                return
            self._cfg_worker_active = True

        def worker():
            results = []
            try:
                while True:
                    with self._io_lock:
                        if not self._pending_cfg or not self.robot:
                            self._cfg_worker_active = False
                            break
                        batch = list(self._pending_cfg.items())
                        self._pending_cfg.clear()
                        for key, val in batch:
                            try:
                                ok = self.robot.set_config(key, val) if self.robot else False
                            except (ConnectionError, OSError):
                                ok = False
                            results.append(f"{key}={val:g}{'' if ok else ' (?)'}")
            finally:
                with self._io_lock:
                    self._cfg_worker_active = False
            if results:
                txt = "RAM actualizada: " + ", ".join(results[-4:]) + " (usa 'Guardar Todo en EEPROM' para fijar)"
                if any(r.endswith("(?)") for r in results[-4:]):
                    txt += " -- (?) sin confirmacion"
                self.after(0, lambda t=txt: self.speed_status_var.set(t))

        threading.Thread(target=worker, daemon=True).start()

    def _on_speed_slide(self, key: str):
        if key in ("cruiseSpeedCmS", "revSpeedCmS", "turnSpeedCmS"):
            self._highlight_speed_preset()

    def _on_speed_release(self, key: str, value: float):
        if key in ("cruiseSpeedCmS", "revSpeedCmS", "turnSpeedCmS"):
            self._highlight_speed_preset()
        if self.live_apply_var.get():
            self._send_cfg_async([(key, value)])

    def _apply_speed_preset(self, name: str):
        cruise, rev, turn = SPEED_PRESETS[name]
        self.cal_vars["cruiseSpeedCmS"].set(cruise)
        self.cal_vars["revSpeedCmS"].set(rev)
        self.cal_vars["turnSpeedCmS"].set(turn)
        self._highlight_speed_preset()
        if self.live_apply_var.get():
            self._send_cfg_async([("cruiseSpeedCmS", cruise), ("revSpeedCmS", rev), ("turnSpeedCmS", turn)])
        else:
            self.speed_status_var.set(f"Preset '{name}' cargado. Pulsa 'Aplicar Parametros (RAM)'.")

    def _emergency_stop(self):
        self.streaming = False
        self.btn_stream.config(text="Iniciar Stream (10 Hz)")
        if self.robot:
            try:
                self.robot.send_line("STOP")
                self._log_prim(">> STOP enviado")
            except Exception:
                pass

    def _pulse_motor(self, dir_l: int, dir_r: int):
        """Envía comando MOT para probar giro en lazo abierto y contar ticks/ranuras."""
        if not self._ensure_connected():
            return
        self._stop_stream_if_active()
        pwm = self.test_pwm_var.get()
        ms = self.test_ms_var.get()
        pL = dir_l * pwm
        pR = dir_r * pwm

        def worker():
            self.busy = True
            try:
                with self._io_lock:
                    resp = self.robot.send_and_wait_prefix(f"MOT,{pL},{pR},{ms}", "MOT_DONE,", timeout=(ms / 1000.0) + 2.0)
                if resp:
                    parts = resp.split(",")
                    msg = f"Ultima prueba: ticksL={parts[1]}, ticksR={parts[2]}, slotUsL={parts[3]}, slotUsR={parts[4]}"
                    self.after(0, lambda m=msg: self.mot_result_var.set(m))
            except (ConnectionError, OSError) as e:
                self.after(0, lambda r=str(e): self._mark_disconnected(r))
            finally:
                self.busy = False

        threading.Thread(target=worker, daemon=True).start()

    def _read_sens_once(self):
        if not self._ensure_connected():
            return
        resp = self._call_with_bt_retry(lambda: self.robot.send_and_wait_prefix("SENS", "SENS,", timeout=2.0))
        if resp:
            self._update_sens_ui(resp)

    def _reset_ticks(self):
        if not self._ensure_connected():
            return
        self._call_with_bt_retry(lambda: self.robot.send_and_wait_prefix("RESET_TICKS", "RESET_TICKS_OK", timeout=1.5))
        if self.robot:
            self._read_sens_once()

    def _test_eeprom(self):
        """Ejecuta TEST_EEPROM y actualiza los badges CRC de Calib, Mapa y Meta."""
        if not self._ensure_connected():
            return
        st = self._call_with_bt_retry(lambda: self.robot.test_eeprom())
        if st is None:
            self.eeprom_status_var.set("EEPROM: sin respuesta")
            for k, lbl in [("calib", "Calib: ?"), ("map", "Mapa: ?"), ("goal", "Meta: ?")]:
                self.ee_chips[k].set_state("warn", lbl)
            return
        self.ee_chips["calib"].set_state("ok" if st.get("calib") else "err", f"Calib: {'OK' if st.get('calib') else 'ERR'}")
        self.ee_chips["map"].set_state("ok" if st.get("map") else "idle", f"Mapa: {'OK' if st.get('map') else 'VACIO'}")
        self.ee_chips["goal"].set_state("ok" if st.get("goal") else "idle", f"Meta: {'OK' if st.get('goal') else 'VACIA'}")
        self.eeprom_status_var.set(
            f"EEPROM CRC -> Calib: {'OK' if st.get('calib') else 'VACIA/ERR'} | "
            f"Mapa: {'OK' if st.get('map') else 'VACIO'} | "
            f"Meta: {'OK' if st.get('goal') else 'VACIA'}"
        )

    def _toggle_stream(self):
        """Activa o detiene la recepcion continua de sensores (STREAM_SENS) en hilo aparte."""
        if not self.robot:
            messagebox.showinfo("Sin conexion", "Conecta primero el robot.")
            return
        if self.streaming:
            self._stop_stream_if_active()
            return

        self.streaming = True
        self.btn_stream.config(text="Detener Stream")
        try:
            with self._io_lock:
                self.robot.send_line("STREAM_SENS,1")
        except (ConnectionError, OSError) as e:
            self._mark_disconnected(str(e))
            return

        def loop():
            while self.streaming and self.robot:
                try:
                    ln = self.robot.read_line(timeout=0.3)
                except (ConnectionError, OSError):
                    self.after(0, lambda: self._mark_disconnected("Enlace perdido durante stream"))
                    break
                if ln and ln.startswith("SENS,"):
                    self.after(0, lambda line=ln: self._update_sens_ui(line))

        threading.Thread(target=loop, daemon=True).start()

    def _update_sens_ui(self, line: str):
        p = line.split(",")
        if len(p) >= 6:
            dL = float(p[1])
            dR = float(p[2])
            self.sens_dl_var.set(f"HC-SR04 Izquierdo: {dL:6.2f} cm")
            self.sens_dr_var.set(f"HC-SR04 Derecho:   {dR:6.2f} cm")
            self.sens_tl_var.set(f"Ticks Izquierdo:   {p[3]}")
            self.sens_tr_var.set(f"Ticks Derecho:     {p[4]}")

            safety_cm = self.safety_stop_var.get()
            obs_cm = self.obs_both_var.get()
            self.dist_bar_l.set_distance(dL, safety_cm=safety_cm, obs_cm=obs_cm)
            self.dist_bar_r.set_distance(dR, safety_cm=safety_cm, obs_cm=obs_cm)
            self.card_ticks_l.set(str(p[3]))
            self.card_ticks_r.set(str(p[4]))

            blocked = (dL < obs_cm and dR < obs_cm) or (dL < self.obs_single_var.get() or dR < self.obs_single_var.get())
            self.sens_blk_var.set("Estado Frontal: OBSTACULO DETECTADO" if blocked else "Estado Frontal: LIBRE")
            if blocked:
                self.front_banner.configure(
                    text="ESTADO FRONTAL: OBSTACULO DETECTADO",
                    bg=PALETTE["danger_soft"],
                    fg=PALETTE["danger"],
                )
            else:
                self.front_banner.configure(
                    text="ESTADO FRONTAL: FRENTE LIBRE",
                    bg=PALETTE["success_soft"],
                    fg=PALETTE["success"],
                )

    def _apply_thresholds(self):
        if not self._ensure_connected():
            return
        ok = self._call_with_bt_retry(lambda: (
            self.robot.set_config("obsBothCm", self.obs_both_var.get()) and
            self.robot.set_config("obsSingleCm", self.obs_single_var.get()) and
            self.robot.set_config("safetyStopCm", self.safety_stop_var.get())
        ))
        if ok is not None:
            messagebox.showinfo("Aplicado", "Umbrales actualizados en RAM del robot.")

    def _apply_pid_gains(self):
        if not self._ensure_connected():
            return
        def _send():
            for k, var in self.pid_vars.items():
                self.robot.set_config(k, var.get())
            return True
        if self._call_with_bt_retry(_send):
            messagebox.showinfo("PID", "Ganancias PID aplicadas en RAM del robot.")

    def _apply_cal_params(self):
        if not self._ensure_connected():
            return
        def _send():
            for k, var in self.cal_vars.items():
                val = int(round(var.get())) if k in INT_CFG_KEYS else var.get()
                self.robot.set_config(k, val)
            return True
        if self._call_with_bt_retry(_send):
            save_arena_config(load_arena_config(), cell_cm=self.cal_vars["cellSizeCm"].get())
            self.speed_status_var.set("Parametros, celda y velocidades aplicados en RAM.")
            messagebox.showinfo("Calibracion", "Parametros aplicados en RAM del robot.")

    def _save_eeprom(self):
        """Envia todas las ganancias, ticks, polaridad y umbrales y los guarda con SAVE_CFG."""
        if not self._ensure_connected():
            return
        def _save():
            for k, var in self.pid_vars.items():
                self.robot.set_config(k, var.get())
            for k, var in self.cal_vars.items():
                val = int(round(var.get())) if k in INT_CFG_KEYS else var.get()
                self.robot.set_config(k, val)
            self.robot.set_config("invertLeft", self.inv_l_var.get())
            self.robot.set_config("invertRight", self.inv_r_var.get())
            self.robot.set_config("obsBothCm", self.obs_both_var.get())
            self.robot.set_config("obsSingleCm", self.obs_single_var.get())
            self.robot.set_config("safetyStopCm", self.safety_stop_var.get())
            return self.robot.save_config()

        ok = self._call_with_bt_retry(_save)
        if ok is True:
            save_arena_config(load_arena_config(), cell_cm=self.cal_vars["cellSizeCm"].get())
            self.speed_status_var.set("Guardado permanente en EEPROM (SAVE_CFG_OK).")
            messagebox.showinfo("EEPROM", "Configuracion guardada permanentemente en EEPROM.")
        elif ok is False:
            messagebox.showerror("Error", "No se recibio confirmacion SAVE_CFG_OK.")

    def _reset_factory_cfg(self):
        if not self._ensure_connected():
            return
        resp = self._call_with_bt_retry(
            lambda: self.robot.send_and_wait_prefix("RESET_CFG", "RESET_CFG_OK", timeout=2.0)
        )
        if resp:
            self._load_config_from_robot()
            self.speed_status_var.set("Valores de fabrica restaurados en EEPROM.")
            messagebox.showinfo("Restaurado", "Valores por defecto restaurados y guardados en EEPROM.")

    def _run_pid_test(self):
        """Corre prueba al escalon PID_TEST por USB (40 Hz) y dispara el graficado al terminar."""
        if not self._ensure_connected():
            return
        if self.robot.is_bluetooth:
            messagebox.showinfo(
                "Solo por USB",
                "La prueba escalon PID (40 Hz) solo corre por USB (115200 bps). "
                "Sensores, primitivas (F/B/L/R), giros, cuadrado y EEPROM si funcionan por Bluetooth RFCOMM.",
            )
            return
        self._stop_stream_if_active()
        for k, var in self.pid_vars.items():
            self.robot.set_config(k, var.get())
        spL = self.sp_l_var.get()
        spR = self.sp_r_var.get()
        ms = self.pid_ms_var.get()

        def worker():
            self.busy = True
            try:
                with self._io_lock:
                    lines = self.robot.collect_until_prefix(f"PID_TEST,{spL},{spR},{ms}", ("PID_DONE",), timeout=(ms / 1000.0) + 3.0)
                rows = []
                for ln in lines:
                    if ln.startswith("PID,"):
                        parts = ln.split(",")[1:]
                        if len(parts) == 9:
                            rows.append([float(x) for x in parts])
                self.pid_rows = rows
                self.after(0, self._plot_pid_results)
            except (ConnectionError, OSError) as e:
                self.after(0, lambda r=str(e): self._mark_disconnected(r))
            finally:
                self.busy = False

        threading.Thread(target=worker, daemon=True).start()

    def _plot_pid_results(self):
        """Grafica velocidad vs consigna y PWM aplicado, y calcula Ess, Mp, tr y ts."""
        if not self.pid_rows:
            self.pid_metrics_var.set("Sin datos PID recibidos.")
            return
        t = [r[0] / 1000.0 for r in self.pid_rows]
        spL = [r[1] for r in self.pid_rows]
        vL = [r[2] for r in self.pid_rows]
        pwmL = [r[3] for r in self.pid_rows]
        spR = [r[5] for r in self.pid_rows]
        vR = [r[6] for r in self.pid_rows]
        pwmR = [r[7] for r in self.pid_rows]

        self.ax_vel.clear()
        self.ax_pwm.clear()
        style_matplotlib_axes(self.ax_vel)
        style_matplotlib_axes(self.ax_pwm)

        same_sp = all(abs(a - b) <= 1e-3 for a, b in zip(spL, spR))
        if same_sp:
            ref = spL[-1]
            band = max(0.5, 0.10 * ref)
            self.ax_vel.axhspan(ref - band, ref + band, color="#DBEAFE", alpha=0.35, label="Banda ±10%")
            self.ax_vel.plot(t, spL, "--", color="#0F172A", linewidth=1.6, label="Consigna")
        else:
            self.ax_vel.plot(t, spL, "--", color="#1E3A8A", linewidth=1.4, label="Consigna Izq")
            self.ax_vel.plot(t, spR, ":", color="#9A3412", linewidth=1.6, label="Consigna Der")

        self.ax_vel.plot(t, vL, "-o", color="#1D4ED8", linewidth=1.8, markersize=2.6, label="Vel Izq (cm/s)")
        self.ax_vel.plot(t, vR, "-s", color="#EA580C", linewidth=1.8, markersize=2.6, label="Vel Der (cm/s)")
        self.ax_vel.set_ylabel("Velocidad (cm/s)", fontsize=9, color=PALETTE["text"])
        self.ax_vel.set_title("Respuesta al Escalon PID Independiente por Rueda", fontsize=10, fontweight="bold", color=PALETTE["header_bg"])
        self.ax_vel.legend(loc="lower right", fontsize=8, frameon=True, facecolor="#FFFFFF", edgecolor=PALETTE["border"])

        self.ax_pwm.plot(t, pwmL, "-", color="#1D4ED8", linewidth=1.6, label="PWM Izq")
        self.ax_pwm.plot(t, pwmR, "--", color="#EA580C", linewidth=1.6, label="PWM Der")
        self.ax_pwm.set_ylabel("PWM (0-255)", fontsize=9, color=PALETTE["text"])
        self.ax_pwm.set_xlabel("Tiempo (s)", fontsize=9, color=PALETTE["text"])
        self.ax_pwm.set_ylim(0, 265)
        self.ax_pwm.legend(loc="lower right", fontsize=8, frameon=True, facecolor="#FFFFFF", edgecolor=PALETTE["border"])

        self.fig.tight_layout(pad=2.0)
        self.canvas.draw()

        mL = compute_step_metrics(t, spL, vL)
        mR = compute_step_metrics(t, spR, vR)

        def _fmt_ms(v: Optional[float]) -> str:
            return f"{v:.0f}" if v is not None else "--"

        self.kpi_ess.set(
            f"{mL['ess']:.2f} / {mR['ess']:.2f}",
            f"cm/s ({mL['ess_pct']:.1f}% / {mR['ess_pct']:.1f}%)",
        )
        self.kpi_mp.set(
            f"{mL['ov_pct']:.1f}% / {mR['ov_pct']:.1f}%",
            "sobrepaso Izq / Der",
        )
        self.kpi_tr.set(
            f"{_fmt_ms(mL['tr_ms'])} / {_fmt_ms(mR['tr_ms'])} ms",
            f"{len(t)} muestras",
        )
        self.kpi_ts.set(
            f"{_fmt_ms(mL['ts_ms'])} / {_fmt_ms(mR['ts_ms'])} ms",
            "criterio ±10%",
        )

        self.pid_metrics_var.set(
            f"Muestras: {len(t)}\n"
            f"IZQ: Ess={mL['ess']:.2f} cm/s ({mL['ess_pct']:.1f}%) | Mp={mL['ov_pct']:.1f}%\n"
            f"     tr={_fmt_ms(mL['tr_ms'])} ms | ts={_fmt_ms(mL['ts_ms'])} ms\n"
            f"DER: Ess={mR['ess']:.2f} cm/s ({mR['ess_pct']:.1f}%) | Mp={mR['ov_pct']:.1f}%\n"
            f"     tr={_fmt_ms(mR['tr_ms'])} ms | ts={_fmt_ms(mR['ts_ms'])} ms"
        )

    def _export_pid_data(self):
        """Guarda la grafica actual en PNG (300 DPI) y las muestras crudas en CSV."""
        if not self.pid_rows:
            messagebox.showinfo("Sin datos", "Ejecuta primero una prueba PID.")
            return
        os.makedirs(DATA_DIR, exist_ok=True)
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        png_path = os.path.join(DATA_DIR, f"pid_step_{ts}.png")
        csv_path = os.path.join(DATA_DIR, f"pid_step_{ts}.csv")
        self.fig.savefig(png_path, dpi=300, facecolor="#FFFFFF", edgecolor="none")
        with open(csv_path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t_ms", "spL", "vL", "pwmL", "ticksL", "spR", "vR", "pwmR", "ticksR"])
            w.writerows(self.pid_rows)
        messagebox.showinfo("Exportado", f"Guardado:\n{png_path}\n{csv_path}")

    def _log_prim(self, msg: str):
        append_console_line(self.prim_log, msg)

    def _run_prim(self, code: str):
        """Ejecuta una primitiva individual (F, B, L o R) en segundo plano."""
        if not self._ensure_connected():
            return
        self._stop_stream_if_active()
        safety = 1 if (code == "F" and self.prim_safety_var.get()) else 0

        def worker():
            self.busy = True
            try:
                with self._io_lock:
                    resp = self.robot.send_and_wait_prefix(f"PRIM,{code},{safety}", "PRIM_DONE,", timeout=8.0)
                self.after(0, lambda r=resp: self._log_prim(f"PRIM {code} -> {r or 'TIMEOUT'}"))
            except (ConnectionError, OSError) as e:
                self.after(0, lambda r=str(e): self._mark_disconnected(r))
            finally:
                self.busy = False

        threading.Thread(target=worker, daemon=True).start()

    def _run_square_test(self):
        """Encadena 4 avances (F) y 4 giros a la derecha (R) para evaluar deriva en cuadrado."""
        if not self._ensure_connected():
            return
        self._stop_stream_if_active()

        def worker():
            self.busy = True
            try:
                self.after(0, lambda: self._log_prim("=== Iniciando Prueba Cuadrado (4x F + R) ==="))
                with self._io_lock:
                    for step in range(4):
                        r1 = self.robot.send_and_wait_prefix("PRIM,F,0", "PRIM_DONE,", timeout=8.0)
                        self.after(0, lambda s=step, r=r1: self._log_prim(f"Lado {s+1} F -> {r}"))
                        time.sleep(0.25)
                        r2 = self.robot.send_and_wait_prefix("PRIM,R,0", "PRIM_DONE,", timeout=8.0)
                        self.after(0, lambda s=step, r=r2: self._log_prim(f"Giro {s+1} R -> {r}"))
                        time.sleep(0.25)
                self.after(0, lambda: self._log_prim("=== Prueba Cuadrado Terminada ==="))
            except (ConnectionError, OSError) as e:
                self.after(0, lambda r=str(e): self._mark_disconnected(r))
            finally:
                self.busy = False

        threading.Thread(target=worker, daemon=True).start()

    def _run_align_wall(self):
        """Ejecuta ALIGN_WALL para igualar lecturas HC-SR04 frente a una pared plana."""
        if not self._ensure_connected():
            return
        self._stop_stream_if_active()

        def worker():
            self.busy = True
            try:
                self.after(0, lambda: self._log_prim(">> ALIGN_WALL"))
                with self._io_lock:
                    resp = self.robot.send_and_wait_prefix("ALIGN_WALL", "ALIGN_DONE,", timeout=8.0)
                self.after(0, lambda r=resp: self._log_prim(f"<< {r or 'TIMEOUT'}"))
            except (ConnectionError, OSError) as e:
                self.after(0, lambda r=str(e): self._mark_disconnected(r))
            except Exception as e:
                self.after(0, lambda err=str(e): self._log_prim(f"[ERROR] {err}"))
            finally:
                self.busy = False

        threading.Thread(target=worker, daemon=True).start()

    def _run_autocal_turn(self):
        """Ejecuta AUTOCAL_TURN (giros 360 deg R/L frente a pared) y recarga ticks guardados."""
        if not self._ensure_connected():
            return
        if not messagebox.askyesno(
            "Auto-Calibrar Giros 90",
            "Coloca el robot en el suelo mirando de frente a una pared plana (a 15-20 cm).\n"
            "El robot se alineara, hara giros de 360 grados (R y L) y guardara los ticks en EEPROM.\n\n"
            "Continuar?",
        ):
            return
        self._stop_stream_if_active()

        def worker():
            self.busy = True
            got_done = False
            try:
                self.after(0, lambda: self._log_prim("=== Iniciando AUTOCAL_TURN ==="))
                with self._io_lock:
                    lines = self.robot.collect_until_prefix(
                        "AUTOCAL_TURN", ("AUTOCAL_DONE,", "AUTOCAL_ERR,", "ERR,"), timeout=90.0
                    )
                for ln in lines:
                    self.after(0, lambda line=ln: self._log_prim(f"<< {line}"))
                    if ln.startswith("AUTOCAL_DONE,"):
                        got_done = True
            except (ConnectionError, OSError) as e:
                self.after(0, lambda r=str(e): self._mark_disconnected(r))
            except Exception as e:
                self.after(0, lambda err=str(e): self._log_prim(f"[ERROR] {err}"))
            finally:
                self.busy = False
                if got_done and self.robot:
                    self.after(50, self._load_config_from_robot)

        threading.Thread(target=worker, daemon=True).start()

    def _on_close(self):
        self.streaming = False
        if self.robot:
            self.robot.close()
        self.destroy()


if __name__ == "__main__":
    app = BancoPruebasApp()
    app.mainloop()
