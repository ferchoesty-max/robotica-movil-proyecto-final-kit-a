"""
visor_mapa_gui.py
Visor externo del mapa de rejilla de ocupacion almacenado en EEPROM del robot
e interfaz interactiva de seleccion de destino / planificacion BFS sin colisiones.
"""

import json
import os
import tkinter as tk
from datetime import datetime
from tkinter import messagebox, ttk

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from matplotlib.patches import FancyArrow, Patch, Rectangle

from robot_serial import RobotSerial, detect_robot_port, list_candidate_ports


BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA_DIR = os.path.join(BASE_DIR, "datos_pruebas")


class VisorMapaApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Visor de Mapa de Ocupacion y Planificacion — Kit A LaVIRIA")
        self.geometry("1040x760")
        self.minsize(900, 650)

        self.robot: RobotSerial | None = None
        self.map_data: dict | None = None
        self.path_coords: list[tuple[int, int]] = []
        self.selected_goal: tuple[int, int] | None = None

        self._build_ui()
        self._refresh_ports()
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_ui(self):
        top = ttk.Frame(self, padding=8)
        top.pack(fill=tk.X)

        ttk.Label(top, text="Puerto COM:").pack(side=tk.LEFT)
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=12, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=4)
        ttk.Button(top, text="Actualizar", command=self._refresh_ports).pack(side=tk.LEFT, padx=2)
        self.btn_connect = ttk.Button(top, text="Conectar", command=self._toggle_connect)
        self.btn_connect.pack(side=tk.LEFT, padx=4)

        self.status_var = tk.StringVar(value="Desconectado")
        ttk.Label(top, textvariable=self.status_var, font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT, padx=10)

        main = ttk.Frame(self, padding=(8, 0, 8, 8))
        main.pack(fill=tk.BOTH, expand=True)

        side = ttk.LabelFrame(main, text="Control de Mapa y Ruta", padding=10)
        side.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8))

        ttk.Button(side, text="Leer Mapa desde EEPROM", command=self._read_map).pack(fill=tk.X, pady=4)

        goal_f = ttk.LabelFrame(side, text="Destino (clic en celda o manual)", padding=8)
        goal_f.pack(fill=tk.X, pady=8)
        self.gx_var = tk.IntVar(value=10)
        self.gy_var = tk.IntVar(value=10)
        ttk.Label(goal_f, text="Celda X:").grid(row=0, column=0, sticky="w")
        ttk.Entry(goal_f, textvariable=self.gx_var, width=7).grid(row=0, column=1, padx=4, pady=2)
        ttk.Label(goal_f, text="Celda Y:").grid(row=1, column=0, sticky="w")
        ttk.Entry(goal_f, textvariable=self.gy_var, width=7).grid(row=1, column=1, padx=4, pady=2)

        ttk.Button(goal_f, text="Enviar Destino y Planificar", command=self._send_goal_and_plan).grid(
            row=2, column=0, columnspan=2, sticky="ew", pady=6
        )
        ttk.Button(goal_f, text="Planificar Destino Guardado", command=self._plan_stored).grid(
            row=3, column=0, columnspan=2, sticky="ew", pady=2
        )
        ttk.Button(goal_f, text="Ejecutar Navegacion (03)", command=self._run_nav_now).grid(
            row=4, column=0, columnspan=2, sticky="ew", pady=4
        )

        ttk.Button(side, text="Exportar Figura 300 DPI + JSON", command=self._export_map).pack(fill=tk.X, pady=8)

        self.info_var = tk.StringVar(value="Conecta el robot y pulsa 'Leer Mapa desde EEPROM'.")
        ttk.Label(side, textvariable=self.info_var, wraplength=230, justify=tk.LEFT).pack(fill=tk.X, pady=6)

        plot_f = ttk.Frame(main)
        plot_f.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        self.fig = Figure(figsize=(7.0, 6.5), dpi=100)
        self.ax = self.fig.add_subplot(111)
        self.canvas = FigureCanvasTkAgg(self.fig, master=plot_f)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self.canvas.mpl_connect("button_press_event", self._on_map_click)
        self._draw_empty()

    def _refresh_ports(self):
        cands = list_candidate_ports()
        devs = [d for d, _ in cands]
        self.port_combo["values"] = devs
        auto = detect_robot_port()
        if auto and auto in devs:
            self.port_var.set(auto)
        elif devs:
            self.port_var.set(devs[0])

    def _toggle_connect(self):
        if self.robot:
            self.robot.close()
            self.robot = None
            self.btn_connect.config(text="Conectar")
            self.status_var.set("Desconectado")
            return
        port = self.port_var.get().strip() or None
        try:
            rs = RobotSerial(port=port)
            sk = rs.connect()
            self.robot = rs
            self.btn_connect.config(text="Desconectar")
            self.status_var.set(f"Conectado: {rs.port_name} [{sk}]")
            self._read_map()
        except Exception as e:
            messagebox.showerror("Error", str(e))

    def _read_map(self):
        if not self.robot:
            messagebox.showinfo("Sin conexion", "Conecta el robot primero.")
            return
        self.map_data = self.robot.dump_map()
        self.path_coords = []
        if self.map_data["goal_valid"]:
            self.selected_goal = (self.map_data["goal_x"], self.map_data["goal_y"])
            self.gx_var.set(self.map_data["goal_x"])
            self.gy_var.set(self.map_data["goal_y"])
        self._draw_map()

        d = self.map_data
        cell_cm = d["cell_mm"] / 10.0
        self.info_var.set(
            f"Mapa valido: {'SI' if d['valid'] else 'NO (EEPROM vacia)'}\n"
            f"Tamano celda: {cell_cm:.1f} cm\n"
            f"Inicio: ({d['start_x']}, {d['start_y']}), dir={d['start_dir']}\n"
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
        if not self.robot:
            messagebox.showinfo("Sin conexion", "Conecta el robot primero.")
            return
        if "03_NAVEGACION" not in self.robot.sketch_id:
            messagebox.showinfo("Sketch requerido", "Para planificar en el robot, sube el sketch '03_navegacion_planificacion'.")
            return
        gx = self.gx_var.get()
        gy = self.gy_var.get()
        self.selected_goal = (gx, gy)
        lines = self.robot.collect_until_prefix(f"SET_GOAL,{gx},{gy}", ("PATH_OK,", "PATH_UNREACHABLE,", "ERR,"), timeout=3.0)
        if lines:
            self._parse_path_response(lines[-1])

    def _plan_stored(self):
        if not self.robot:
            return
        if "03_NAVEGACION" not in self.robot.sketch_id:
            messagebox.showinfo("Sketch requerido", "Sube primero '03_navegacion_planificacion'.")
            return
        lines = self.robot.collect_until_prefix("PLAN", ("PATH_OK,", "PATH_UNREACHABLE,", "ERR,"), timeout=3.0)
        if lines:
            self._parse_path_response(lines[-1])

    def _run_nav_now(self):
        if not self.robot or "03_NAVEGACION" not in self.robot.sketch_id:
            messagebox.showinfo("Sketch requerido", "Conecta un robot con '03_navegacion_planificacion'.")
            return
        if messagebox.askyesno("Confirmar Navegacion", "El robot comenzara a moverse por la ruta planificada. Continuar?"):
            self.robot.send_line("RUN_NAV")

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

        # Recorte automatico alrededor del area explorada (con margen de 2 celdas)
        x0 = max(0, min(d["min_x"], d["start_x"]) - 2)
        x1 = min(w - 1, max(d["max_x"], d["start_x"]) + 2)
        y0 = max(0, min(d["min_y"], d["start_y"]) - 2)
        y1 = min(h - 1, max(d["max_y"], d["start_y"]) + 2)
        if d["valid"] == 0:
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
                else:  # '.' Libre
                    rect = Rectangle((x - 0.5, y - 0.5), 1, 1, facecolor="#ffffff", edgecolor="#90a4ae", linewidth=0.6)
                self.ax.add_patch(rect)

        # Celda inicial y flecha de orientacion (0=N:+Y, 1=E:+X, 2=S:-Y, 3=O:-X)
        sx, sy, sdir = d["start_x"], d["start_y"], d["start_dir"]
        self.ax.plot(sx, sy, marker="s", markersize=11, color="#1565c0", markeredgecolor="black", zorder=5)
        dx_arr = [0, 0.35, 0, -0.35][sdir % 4]
        dy_arr = [0.35, 0, -0.35, 0][sdir % 4]
        self.ax.add_patch(FancyArrow(sx, sy, dx_arr, dy_arr, width=0.09, head_width=0.25, head_length=0.18, color="#ff6f00", zorder=6))

        # Destino seleccionado
        if self.selected_goal:
            gx, gy = self.selected_goal
            self.ax.plot(gx, gy, marker="*", markersize=16, color="#d32f2f", markeredgecolor="black", zorder=7)

        # Ruta planificada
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
            Patch(facecolor="#1565c0", edgecolor="black", label="Inicio + Orientacion"),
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
            json.dump({"map": self.map_data, "path": self.path_coords}, f, indent=2)
        messagebox.showinfo("Exportado", f"Guardado:\n{png_path}\n{json_path}")

    def _on_close(self):
        if self.robot:
            self.robot.close()
        self.destroy()


if __name__ == "__main__":
    app = VisorMapaApp()
    app.mainloop()
