"""
banco_pruebas_gui.py
Interfaz interactiva de escritorio (Tkinter + Matplotlib) para:
  1) Verificacion de hardware, polaridad de motores, encoders y HC-SR04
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

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

from robot_serial import RobotSerial, detect_robot_port, list_all_transports


BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA_DIR = os.path.join(BASE_DIR, "datos_pruebas")


class BancoPruebasApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Banco de Pruebas y Sintonizacion PID — Kit A LaVIRIA")
        self.geometry("1120x760")
        self.minsize(980, 680)

        self.robot: RobotSerial | None = None
        self.cfg: dict[str, float] = {}
        self.streaming = False
        self.busy = False
        self.pid_rows: list[list[float]] = []

        self._build_topbar()
        self._build_tabs()
        self._refresh_ports()
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    # ------------------------------------------------------------------ UI
    def _build_topbar(self):
        bar = ttk.Frame(self, padding=8)
        bar.pack(fill=tk.X)

        ttk.Label(bar, text="Puerto / RFCOMM:").pack(side=tk.LEFT)
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(bar, textvariable=self.port_var, width=28, state="normal")
        self.port_combo.pack(side=tk.LEFT, padx=4)

        ttk.Button(bar, text="Actualizar", command=self._refresh_ports).pack(side=tk.LEFT, padx=2)
        self.btn_connect = ttk.Button(bar, text="Conectar", command=self._toggle_connect)
        self.btn_connect.pack(side=tk.LEFT, padx=4)

        self.status_var = tk.StringVar(value="Desconectado")
        ttk.Label(bar, textvariable=self.status_var, font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT, padx=12)

        stop_btn = tk.Button(
            bar, text="PARO DE EMERGENCIA (STOP)", bg="#c62828", fg="white",
            font=("Segoe UI", 9, "bold"), command=self._emergency_stop, padx=12, pady=3
        )
        stop_btn.pack(side=tk.RIGHT)

    def _build_tabs(self):
        self.nb = ttk.Notebook(self)
        self.nb.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 8))

        self.tab_hw = ttk.Frame(self.nb, padding=10)
        self.tab_pid = ttk.Frame(self.nb, padding=10)
        self.tab_prim = ttk.Frame(self.nb, padding=10)

        self.nb.add(self.tab_hw, text="1. Hardware y Polaridad")
        self.nb.add(self.tab_pid, text="2. Sintonizacion PID y Graficas")
        self.nb.add(self.tab_prim, text="3. Primitivas y Calibracion")

        self._build_tab_hw()
        self._build_tab_pid()
        self._build_tab_prim()

    def _build_tab_hw(self):
        left = ttk.LabelFrame(self.tab_hw, text="Prueba de Motores y Polaridad (llantas elevadas)", padding=10)
        left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 6))

        pwm_f = ttk.Frame(left)
        pwm_f.pack(fill=tk.X, pady=4)
        ttk.Label(pwm_f, text="PWM prueba:").pack(side=tk.LEFT)
        self.test_pwm_var = tk.IntVar(value=140)
        ttk.Spinbox(pwm_f, from_=60, to=255, increment=10, textvariable=self.test_pwm_var, width=6).pack(side=tk.LEFT, padx=6)
        ttk.Label(pwm_f, text="Duracion (ms):").pack(side=tk.LEFT)
        self.test_ms_var = tk.IntVar(value=600)
        ttk.Spinbox(pwm_f, from_=200, to=2500, increment=100, textvariable=self.test_ms_var, width=7).pack(side=tk.LEFT, padx=6)

        btns = ttk.Frame(left)
        btns.pack(fill=tk.X, pady=8)
        ttk.Button(btns, text="Izq Adelante", command=lambda: self._pulse_motor(1, 0)).grid(row=0, column=0, padx=4, pady=4, sticky="ew")
        ttk.Button(btns, text="Izq Atras",    command=lambda: self._pulse_motor(-1, 0)).grid(row=0, column=1, padx=4, pady=4, sticky="ew")
        ttk.Button(btns, text="Der Adelante", command=lambda: self._pulse_motor(0, 1)).grid(row=1, column=0, padx=4, pady=4, sticky="ew")
        ttk.Button(btns, text="Der Atras",    command=lambda: self._pulse_motor(0, -1)).grid(row=1, column=1, padx=4, pady=4, sticky="ew")
        ttk.Button(btns, text="Ambas Adelante", command=lambda: self._pulse_motor(1, 1)).grid(row=2, column=0, columnspan=2, padx=4, pady=4, sticky="ew")
        btns.columnconfigure(0, weight=1)
        btns.columnconfigure(1, weight=1)

        self.inv_l_var = tk.IntVar(value=0)
        self.inv_r_var = tk.IntVar(value=0)
        inv_f = ttk.Frame(left)
        inv_f.pack(fill=tk.X, pady=6)
        ttk.Checkbutton(inv_f, text="Invertir motor izquierdo", variable=self.inv_l_var,
                        command=lambda: self._push_cfg_key("invertLeft", self.inv_l_var.get())).pack(anchor="w")
        ttk.Checkbutton(inv_f, text="Invertir motor derecho", variable=self.inv_r_var,
                        command=lambda: self._push_cfg_key("invertRight", self.inv_r_var.get())).pack(anchor="w")

        self.mot_result_var = tk.StringVar(value="Ultima prueba: --")
        ttk.Label(left, textvariable=self.mot_result_var, foreground="#1565c0").pack(anchor="w", pady=6)

        ttk.Button(left, text="Guardar Polaridad/Umbrales en EEPROM", command=self._save_eeprom).pack(anchor="w", pady=4)

        right = ttk.LabelFrame(self.tab_hw, text="Lectura en Vivo: Encoders + HC-SR04", padding=10)
        right.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=(6, 0))

        ctrl = ttk.Frame(right)
        ctrl.pack(fill=tk.X, pady=4)
        ttk.Button(ctrl, text="Leer Una Vez", command=self._read_sens_once).pack(side=tk.LEFT, padx=4)
        self.btn_stream = ttk.Button(ctrl, text="Iniciar Stream (10 Hz)", command=self._toggle_stream)
        self.btn_stream.pack(side=tk.LEFT, padx=4)
        ttk.Button(ctrl, text="Reset Ticks", command=self._reset_ticks).pack(side=tk.LEFT, padx=4)

        self.sens_dl_var = tk.StringVar(value="HC-SR04 Izquierdo: -- cm")
        self.sens_dr_var = tk.StringVar(value="HC-SR04 Derecho:   -- cm")
        self.sens_tl_var = tk.StringVar(value="Ticks Izquierdo:   --")
        self.sens_tr_var = tk.StringVar(value="Ticks Derecho:     --")
        self.sens_blk_var = tk.StringVar(value="Estado Frontal: --")

        for v in (self.sens_dl_var, self.sens_dr_var, self.sens_tl_var, self.sens_tr_var):
            ttk.Label(right, textvariable=v, font=("Consolas", 11)).pack(anchor="w", pady=3)
        ttk.Label(right, textvariable=self.sens_blk_var, font=("Segoe UI", 11, "bold")).pack(anchor="w", pady=6)

        thr = ttk.LabelFrame(right, text="Umbrales Obstaculo Angulado (cm)", padding=8)
        thr.pack(fill=tk.X, pady=8)
        self.obs_both_var = tk.DoubleVar(value=28.0)
        self.obs_single_var = tk.DoubleVar(value=18.0)
        self.safety_stop_var = tk.DoubleVar(value=12.0)

        for row_i, (lbl, var) in enumerate([
            ("Ambos sensores < (cm):", self.obs_both_var),
            ("Un sensor < (cm):", self.obs_single_var),
            ("Paro emergencia avance < (cm):", self.safety_stop_var),
        ]):
            ttk.Label(thr, text=lbl).grid(row=row_i, column=0, sticky="w", pady=2)
            ttk.Entry(thr, textvariable=var, width=8).grid(row=row_i, column=1, padx=6, pady=2)
        ttk.Button(thr, text="Aplicar Umbrales al Robot", command=self._apply_thresholds).grid(row=3, column=0, columnspan=2, pady=6)

    def _build_tab_pid(self):
        ctrl = ttk.Frame(self.tab_pid)
        ctrl.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8))

        sp_f = ttk.LabelFrame(ctrl, text="Prueba Escalon PID", padding=8)
        sp_f.pack(fill=tk.X, pady=(0, 6))
        self.sp_l_var = tk.DoubleVar(value=15.0)
        self.sp_r_var = tk.DoubleVar(value=15.0)
        self.pid_ms_var = tk.IntVar(value=2500)
        for i, (t, v) in enumerate([("Consigna Izq (cm/s):", self.sp_l_var),
                                    ("Consigna Der (cm/s):", self.sp_r_var),
                                    ("Duracion (ms):", self.pid_ms_var)]):
            ttk.Label(sp_f, text=t).grid(row=i, column=0, sticky="w", pady=2)
            ttk.Entry(sp_f, textvariable=v, width=9).grid(row=i, column=1, padx=4, pady=2)

        ttk.Button(sp_f, text="Ejecutar Escalon PID", command=self._run_pid_test).grid(row=3, column=0, columnspan=2, sticky="ew", pady=6)

        gains_f = ttk.LabelFrame(ctrl, text="Ganancias PID Independientes", padding=8)
        gains_f.pack(fill=tk.X, pady=4)

        self.pid_vars: dict[str, tk.DoubleVar] = {}
        keys = [
            ("kpL", "Kp Izq"), ("kiL", "Ki Izq"), ("kdL", "Kd Izq"), ("ffMinL", "FF Min Izq"), ("ffSlopeL", "FF Pend Izq"),
            ("kpR", "Kp Der"), ("kiR", "Ki Der"), ("kdR", "Kd Der"), ("ffMinR", "FF Min Der"), ("ffSlopeR", "FF Pend Der"),
        ]
        for idx, (k, label) in enumerate(keys):
            v = tk.DoubleVar(value=0.0)
            self.pid_vars[k] = v
            ttk.Label(gains_f, text=label).grid(row=idx, column=0, sticky="w", pady=1)
            ttk.Entry(gains_f, textvariable=v, width=9).grid(row=idx, column=1, padx=4, pady=1)

        ttk.Button(gains_f, text="Aplicar Ganancias", command=self._apply_pid_gains).grid(row=len(keys), column=0, columnspan=2, sticky="ew", pady=4)
        ttk.Button(gains_f, text="Guardar en EEPROM", command=self._save_eeprom).grid(row=len(keys) + 1, column=0, columnspan=2, sticky="ew", pady=2)
        ttk.Button(ctrl, text="Exportar Grafica PNG + CSV", command=self._export_pid_data).pack(fill=tk.X, pady=6)

        self.pid_metrics_var = tk.StringVar(value="Metricas: ejecuta una prueba escalon.")
        ttk.Label(ctrl, textvariable=self.pid_metrics_var, wraplength=230, justify=tk.LEFT).pack(fill=tk.X, pady=4)

        plot_f = ttk.Frame(self.tab_pid)
        plot_f.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        self.fig = Figure(figsize=(6.8, 5.2), dpi=100)
        self.ax_vel = self.fig.add_subplot(211)
        self.ax_pwm = self.fig.add_subplot(212, sharex=self.ax_vel)
        self.fig.tight_layout(pad=2.5)
        self.canvas = FigureCanvasTkAgg(self.fig, master=plot_f)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    def _build_tab_prim(self):
        left = ttk.LabelFrame(self.tab_prim, text="Parametros Geometricos y de Movimiento", padding=10)
        left.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8))

        self.cal_vars: dict[str, tk.DoubleVar] = {}
        cal_keys = [
            ("wheelDiameterCm", "Diametro llanta (cm)"),
            ("trackWidthCm", "Distancia entre llantas L (cm)"),
            ("cellSizeCm", "Tamano de celda (cm)"),
            ("useChangeEdges", "Usar flancos CHANGE (1=40, 0=20)"),
            ("ticksPerCellFwd", "Ticks 1 celda Adelante"),
            ("ticksPerCellRev", "Ticks 1 celda Atras"),
            ("ticksTurnLeft90", "Ticks Giro Izq 90"),
            ("ticksTurnRight90", "Ticks Giro Der 90"),
            ("kSync", "Ganancia sincronizacion kSync"),
            ("cruiseSpeedCmS", "Velocidad crucero (cm/s)"),
            ("revSpeedCmS", "Velocidad reversa (cm/s)"),
            ("turnSpeedCmS", "Velocidad giro (cm/s)"),
        ]
        for i, (k, lbl) in enumerate(cal_keys):
            v = tk.DoubleVar(value=0.0)
            self.cal_vars[k] = v
            ttk.Label(left, text=lbl).grid(row=i, column=0, sticky="w", pady=2)
            ttk.Entry(left, textvariable=v, width=10).grid(row=i, column=1, padx=6, pady=2)

        ttk.Button(left, text="Aplicar Parametros al Robot", command=self._apply_cal_params).grid(row=len(cal_keys), column=0, columnspan=2, sticky="ew", pady=6)
        ttk.Button(left, text="Guardar Todo en EEPROM", command=self._save_eeprom).grid(row=len(cal_keys) + 1, column=0, columnspan=2, sticky="ew", pady=2)
        ttk.Button(left, text="Restaurar Valores Fabrica", command=self._reset_factory_cfg).grid(row=len(cal_keys) + 2, column=0, columnspan=2, sticky="ew", pady=2)

        right = ttk.LabelFrame(self.tab_prim, text="Ejecucion de Primitivas (en suelo o banco)", padding=10)
        right.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        self.prim_safety_var = tk.IntVar(value=0)
        ttk.Checkbutton(right, text="Activar paro de seguridad HC-SR04 al avanzar", variable=self.prim_safety_var).pack(anchor="w", pady=4)

        grid_btn = ttk.Frame(right)
        grid_btn.pack(pady=10)
        ttk.Button(grid_btn, text="Avanzar 1 Celda (F)", width=22, command=lambda: self._run_prim("F")).grid(row=0, column=1, padx=4, pady=4)
        ttk.Button(grid_btn, text="Girar Izq 90 (L)",    width=22, command=lambda: self._run_prim("L")).grid(row=1, column=0, padx=4, pady=4)
        ttk.Button(grid_btn, text="Girar Der 90 (R)",    width=22, command=lambda: self._run_prim("R")).grid(row=1, column=2, padx=4, pady=4)
        ttk.Button(grid_btn, text="Retroceder 1 Celda (B)", width=22, command=lambda: self._run_prim("B")).grid(row=2, column=1, padx=4, pady=4)

        ttk.Button(right, text="Prueba Cuadrado (4x Avanzar + Giro Der 90)", command=self._run_square_test).pack(pady=(6, 3))

        auto_f = ttk.Frame(right)
        auto_f.pack(fill=tk.X, pady=(0, 6))
        ttk.Button(auto_f, text="Alinear con Pared (ALIGN_WALL)", command=self._run_align_wall).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 4))
        ttk.Button(auto_f, text="Auto-Calibrar Giros 90 (AUTOCAL_TURN)", command=self._run_autocal_turn).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(4, 0))

        self.prim_log = tk.Text(right, height=16, font=("Consolas", 9))
        self.prim_log.pack(fill=tk.BOTH, expand=True, pady=4)

    # ------------------------------------------------------------------ Helpers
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

    def _toggle_connect(self):
        if self.robot:
            self.streaming = False
            self.robot.close()
            self.robot = None
            self.btn_connect.config(text="Conectar")
            self.status_var.set("Desconectado")
            return

        port = self.port_var.get().strip() or None
        self.status_var.set(f"Conectando a {port or 'auto'}...")
        self.update_idletasks()
        try:
            rs = RobotSerial(port=port)
            sketch = rs.connect()
            self.robot = rs
            self.btn_connect.config(text="Desconectar")
            self.status_var.set(f"Conectado: {rs.port_name} [{sketch}]")
            if "01_DIAGNOSTICO" in sketch or "ROBOT_KIT_A" in sketch:
                self._load_config_from_robot()
            else:
                messagebox.showwarning(
                    "Sketch diferente",
                    f"El robot tiene cargado '{sketch}'. Sube el firmware unificado 'robot_kit_a'."
                )
        except Exception as e:
            messagebox.showerror("Error de conexion", str(e))
            self.status_var.set("Desconectado")

    def _ensure_connected(self) -> bool:
        if not self.robot:
            messagebox.showinfo("Sin conexion", "Conecta primero el robot (USB o Bluetooth RFCOMM).")
            return False
        if self.busy:
            messagebox.showinfo("Ocupado", "Espera a que termine la prueba actual.")
            return False
        return True

    def _load_config_from_robot(self):
        if not self.robot:
            return
        self.cfg = self.robot.get_config()
        self.inv_l_var.set(int(self.cfg.get("invertLeft", 0)))
        self.inv_r_var.set(int(self.cfg.get("invertRight", 0)))
        self.obs_both_var.set(self.cfg.get("obsBothCm", 28.0))
        self.obs_single_var.set(self.cfg.get("obsSingleCm", 18.0))
        self.safety_stop_var.set(self.cfg.get("safetyStopCm", 12.0))
        for k, var in self.pid_vars.items():
            if k in self.cfg:
                var.set(self.cfg[k])
        for k, var in self.cal_vars.items():
            if k in self.cfg:
                var.set(self.cfg[k])

    def _push_cfg_key(self, key: str, val: float):
        if self.robot:
            self.robot.set_config(key, val)

    def _emergency_stop(self):
        self.streaming = False
        self.btn_stream.config(text="Iniciar Stream (10 Hz)")
        if self.robot:
            try:
                self.robot.send_line("STOP")
            except Exception:
                pass

    def _pulse_motor(self, dir_l: int, dir_r: int):
        if not self._ensure_connected():
            return
        pwm = self.test_pwm_var.get()
        ms = self.test_ms_var.get()
        pL = dir_l * pwm
        pR = dir_r * pwm

        def worker():
            self.busy = True
            try:
                resp = self.robot.send_and_wait_prefix(f"MOT,{pL},{pR},{ms}", "MOT_DONE,", timeout=(ms / 1000.0) + 2.0)
                if resp:
                    parts = resp.split(",")
                    msg = f"Ultima prueba: ticksL={parts[1]}, ticksR={parts[2]}, slotUsL={parts[3]}, slotUsR={parts[4]}"
                    self.after(0, lambda: self.mot_result_var.set(msg))
            finally:
                self.busy = False

        threading.Thread(target=worker, daemon=True).start()

    def _read_sens_once(self):
        if not self._ensure_connected():
            return
        resp = self.robot.send_and_wait_prefix("SENS", "SENS,", timeout=2.0)
        if resp:
            self._update_sens_ui(resp)

    def _reset_ticks(self):
        if self.robot and not self.busy:
            self.robot.send_and_wait_prefix("RESET_TICKS", "RESET_TICKS_OK", timeout=1.5)
            self._read_sens_once()

    def _toggle_stream(self):
        if not self.robot:
            messagebox.showinfo("Sin conexion", "Conecta primero el robot.")
            return
        if self.streaming:
            self.streaming = False
            self.robot.send_line("STREAM_SENS,0")
            self.btn_stream.config(text="Iniciar Stream (10 Hz)")
            return

        self.streaming = True
        self.btn_stream.config(text="Detener Stream")
        self.robot.send_line("STREAM_SENS,1")

        def loop():
            while self.streaming and self.robot:
                try:
                    ln = self.robot.read_line(timeout=0.3)
                except (ConnectionError, OSError):
                    self.streaming = False
                    self.after(0, lambda: self.btn_stream.config(text="Iniciar Stream (10 Hz)"))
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
            blocked = (dL < self.obs_both_var.get() and dR < self.obs_both_var.get()) or \
                      (dL < self.obs_single_var.get() or dR < self.obs_single_var.get())
            self.sens_blk_var.set("Estado Frontal: OBSTACULO DETECTADO" if blocked else "Estado Frontal: LIBRE")

    def _apply_thresholds(self):
        if not self._ensure_connected():
            return
        self.robot.set_config("obsBothCm", self.obs_both_var.get())
        self.robot.set_config("obsSingleCm", self.obs_single_var.get())
        self.robot.set_config("safetyStopCm", self.safety_stop_var.get())
        messagebox.showinfo("Aplicado", "Umbrales actualizados en RAM del robot.")

    def _apply_pid_gains(self):
        if not self._ensure_connected():
            return
        for k, var in self.pid_vars.items():
            self.robot.set_config(k, var.get())
        messagebox.showinfo("PID", "Ganancias PID aplicadas en RAM del robot.")

    def _apply_cal_params(self):
        if not self._ensure_connected():
            return
        for k, var in self.cal_vars.items():
            val = int(round(var.get())) if k in ("useChangeEdges", "ticksPerCellFwd", "ticksPerCellRev", "ticksTurnLeft90", "ticksTurnRight90") else var.get()
            self.robot.set_config(k, val)
        messagebox.showinfo("Calibracion", "Parametros aplicados en RAM del robot.")

    def _save_eeprom(self):
        if not self._ensure_connected():
            return
        for k, var in self.pid_vars.items():
            self.robot.set_config(k, var.get())
        for k, var in self.cal_vars.items():
            val = int(round(var.get())) if k in ("useChangeEdges", "ticksPerCellFwd", "ticksPerCellRev", "ticksTurnLeft90", "ticksTurnRight90") else var.get()
            self.robot.set_config(k, val)
        self.robot.set_config("invertLeft", self.inv_l_var.get())
        self.robot.set_config("invertRight", self.inv_r_var.get())
        self.robot.set_config("obsBothCm", self.obs_both_var.get())
        self.robot.set_config("obsSingleCm", self.obs_single_var.get())
        self.robot.set_config("safetyStopCm", self.safety_stop_var.get())
        if self.robot.save_config():
            messagebox.showinfo("EEPROM", "Configuracion guardada permanentemente en EEPROM.")
        else:
            messagebox.showerror("Error", "No se recibio confirmacion SAVE_CFG_OK.")

    def _reset_factory_cfg(self):
        if not self._ensure_connected():
            return
        resp = self.robot.send_and_wait_prefix("RESET_CFG", "RESET_CFG_OK", timeout=2.0)
        if resp:
            self._load_config_from_robot()
            messagebox.showinfo("Restaurado", "Valores por defecto restaurados y guardados en EEPROM.")

    def _run_pid_test(self):
        if not self._ensure_connected():
            return
        if self.robot.is_bluetooth:
            messagebox.showinfo(
                "Solo por USB",
                "La prueba escalon PID (40 Hz) solo corre por USB (115200 bps). "
                "Sensores, primitivas (F/B/L/R), giros, cuadrado y EEPROM si funcionan por Bluetooth RFCOMM.",
            )
            return
        if self.streaming:
            self._toggle_stream()
        for k, var in self.pid_vars.items():
            self.robot.set_config(k, var.get())
        spL = self.sp_l_var.get()
        spR = self.sp_r_var.get()
        ms = self.pid_ms_var.get()

        def worker():
            self.busy = True
            try:
                lines = self.robot.collect_until_prefix(f"PID_TEST,{spL},{spR},{ms}", ("PID_DONE",), timeout=(ms / 1000.0) + 3.0)
                rows = []
                for ln in lines:
                    if ln.startswith("PID,"):
                        parts = ln.split(",")[1:]
                        if len(parts) == 9:
                            rows.append([float(x) for x in parts])
                self.pid_rows = rows
                self.after(0, self._plot_pid_results)
            finally:
                self.busy = False

        threading.Thread(target=worker, daemon=True).start()

    def _plot_pid_results(self):
        if not self.pid_rows:
            self.pid_metrics_var.set("Sin datos PID recibidos.")
            return
        t = [r[0] / 1000.0 for r in self.pid_rows]
        spL = [r[1] for r in self.pid_rows]
        vL  = [r[2] for r in self.pid_rows]
        pwmL = [r[3] for r in self.pid_rows]
        spR = [r[5] for r in self.pid_rows]
        vR  = [r[6] for r in self.pid_rows]
        pwmR = [r[7] for r in self.pid_rows]

        self.ax_vel.clear()
        self.ax_pwm.clear()

        self.ax_vel.plot(t, spL, "k--", linewidth=1.5, label="Consigna")
        self.ax_vel.plot(t, vL, "-o", markersize=2.5, label="Vel Izq (cm/s)")
        self.ax_vel.plot(t, vR, "-s", markersize=2.5, label="Vel Der (cm/s)")
        self.ax_vel.set_ylabel("Velocidad (cm/s)")
        self.ax_vel.set_title("Respuesta al Escalon PID Independiente por Rueda")
        self.ax_vel.grid(True, linestyle=":", alpha=0.6)
        self.ax_vel.legend(loc="lower right", fontsize=8)

        self.ax_pwm.plot(t, pwmL, "-", label="PWM Izq")
        self.ax_pwm.plot(t, pwmR, "--", label="PWM Der")
        self.ax_pwm.set_ylabel("PWM (0-255)")
        self.ax_pwm.set_xlabel("Tiempo (s)")
        self.ax_pwm.set_ylim(0, 265)
        self.ax_pwm.grid(True, linestyle=":", alpha=0.6)
        self.ax_pwm.legend(loc="lower right", fontsize=8)

        self.fig.tight_layout(pad=2.0)
        self.canvas.draw()

        # Metricas en segunda mitad del ensayo (estado estable)
        half = max(1, len(self.pid_rows) // 2)
        essL = sum(abs(spL[i] - vL[i]) for i in range(half, len(t))) / max(1, len(t) - half)
        essR = sum(abs(spR[i] - vR[i]) for i in range(half, len(t))) / max(1, len(t) - half)
        maxL = max(vL) if vL else 0.0
        maxR = max(vR) if vR else 0.0
        ovL = max(0.0, (maxL - spL[0]) / spL[0] * 100.0) if spL[0] > 0 else 0.0
        ovR = max(0.0, (maxR - spR[0]) / spR[0] * 100.0) if spR[0] > 0 else 0.0

        self.pid_metrics_var.set(
            f"Muestras: {len(t)}\n"
            f"Error EE Izq: {essL:.2f} cm/s (Sobrepaso: {ovL:.1f}%)\n"
            f"Error EE Der: {essR:.2f} cm/s (Sobrepaso: {ovR:.1f}%)"
        )

    def _export_pid_data(self):
        if not self.pid_rows:
            messagebox.showinfo("Sin datos", "Ejecuta primero una prueba PID.")
            return
        os.makedirs(DATA_DIR, exist_ok=True)
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        png_path = os.path.join(DATA_DIR, f"pid_step_{ts}.png")
        csv_path = os.path.join(DATA_DIR, f"pid_step_{ts}.csv")
        self.fig.savefig(png_path, dpi=300)
        with open(csv_path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t_ms", "spL", "vL", "pwmL", "ticksL", "spR", "vR", "pwmR", "ticksR"])
            w.writerows(self.pid_rows)
        messagebox.showinfo("Exportado", f"Guardado:\n{png_path}\n{csv_path}")

    def _log_prim(self, msg: str):
        self.prim_log.insert(tk.END, msg + "\n")
        self.prim_log.see(tk.END)

    def _run_prim(self, code: str):
        if not self._ensure_connected():
            return
        safety = 1 if (code == "F" and self.prim_safety_var.get()) else 0

        def worker():
            self.busy = True
            try:
                resp = self.robot.send_and_wait_prefix(f"PRIM,{code},{safety}", "PRIM_DONE,", timeout=8.0)
                self.after(0, lambda: self._log_prim(f"PRIM {code} -> {resp or 'TIMEOUT'}"))
            finally:
                self.busy = False

        threading.Thread(target=worker, daemon=True).start()

    def _run_square_test(self):
        if not self._ensure_connected():
            return

        def worker():
            self.busy = True
            try:
                self.after(0, lambda: self._log_prim("=== Iniciando Prueba Cuadrado (4x F + R) ==="))
                for step in range(4):
                    r1 = self.robot.send_and_wait_prefix("PRIM,F,0", "PRIM_DONE,", timeout=8.0)
                    self.after(0, lambda s=step, r=r1: self._log_prim(f"Lado {s+1} F -> {r}"))
                    time.sleep(0.25)
                    r2 = self.robot.send_and_wait_prefix("PRIM,R,0", "PRIM_DONE,", timeout=8.0)
                    self.after(0, lambda s=step, r=r2: self._log_prim(f"Giro {s+1} R -> {r}"))
                    time.sleep(0.25)
                self.after(0, lambda: self._log_prim("=== Prueba Cuadrado Terminada ==="))
            finally:
                self.busy = False

        threading.Thread(target=worker, daemon=True).start()

    def _run_align_wall(self):
        if not self._ensure_connected():
            return

        def worker():
            self.busy = True
            try:
                self.after(0, lambda: self._log_prim(">> ALIGN_WALL"))
                resp = self.robot.send_and_wait_prefix("ALIGN_WALL", "ALIGN_DONE,", timeout=8.0)
                self.after(0, lambda r=resp: self._log_prim(f"<< {r or 'TIMEOUT'}"))
            except Exception as e:
                self.after(0, lambda err=str(e): self._log_prim(f"[ERROR] {err}"))
            finally:
                self.busy = False

        threading.Thread(target=worker, daemon=True).start()

    def _run_autocal_turn(self):
        if not self._ensure_connected():
            return
        if not messagebox.askyesno(
            "Auto-Calibrar Giros 90",
            "Coloca el robot en el suelo mirando de frente a una pared plana (a 15-20 cm).\n"
            "El robot se alineara, hara giros de 360 grados (R y L) y guardara los ticks en EEPROM.\n\n"
            "Continuar?",
        ):
            return

        def worker():
            self.busy = True
            got_done = False
            try:
                self.after(0, lambda: self._log_prim("=== Iniciando AUTOCAL_TURN ==="))
                lines = self.robot.collect_until_prefix(
                    "AUTOCAL_TURN", ("AUTOCAL_DONE,", "AUTOCAL_ERR,", "ERR,"), timeout=90.0
                )
                for ln in lines:
                    self.after(0, lambda line=ln: self._log_prim(f"<< {line}"))
                    if ln.startswith("AUTOCAL_DONE,"):
                        got_done = True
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
