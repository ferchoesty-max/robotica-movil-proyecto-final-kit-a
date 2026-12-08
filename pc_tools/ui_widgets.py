"""
ui_widgets.py
Sistema de diseno y widgets Tkinter reutilizables para Kit A LaVIRIA (UGTO).

Incluye:
  - enable_high_dpi() / apply_lab_theme(root): paleta institucional y ttk.Style('clam')
  - HeaderBar, SectionCard, MetricCard, StatusBadge, DistanceBar
  - SliderField (etiqueta + deslizador + entrada numerica sincronizados)
  - ScrollableFrame (contenedor vertical con rueda de raton segura)
  - style_console / append_console_line y style_matplotlib_axes
"""

import ctypes
import platform
import tkinter as tk
from tkinter import ttk
from typing import Callable, Optional, Union

TkNumVar = Union[tk.DoubleVar, tk.IntVar]

PALETTE = {
    "bg": "#F1F5F9",
    "card": "#FFFFFF",
    "card_alt": "#F8FAFC",
    "border": "#CBD5E1",
    "header_bg": "#0B2545",
    "header_fg": "#F8FAFC",
    "header_muted": "#94A3B8",
    "gold": "#D4A017",
    "primary": "#1D4ED8",
    "primary_hover": "#1E40AF",
    "primary_soft": "#DBEAFE",
    "teal": "#0F766E",
    "teal_hover": "#115E59",
    "teal_soft": "#CCFBF1",
    "success": "#15803D",
    "success_hover": "#166534",
    "success_soft": "#DCFCE7",
    "warning": "#B45309",
    "warning_soft": "#FEF3C7",
    "danger": "#DC2626",
    "danger_hover": "#991B1B",
    "danger_soft": "#FEE2E2",
    "text": "#0F172A",
    "muted": "#475569",
    "console_bg": "#0F172A",
    "console_fg": "#E2E8F0",
}

_IS_WIN = platform.system() == "Windows"
_SANS = "Segoe UI" if _IS_WIN else "DejaVu Sans"
_MONO = "Consolas" if _IS_WIN else "DejaVu Sans Mono"

FONTS = {
    "title": (_SANS, 12, "bold"),
    "subtitle": (_SANS, 9),
    "section": (_SANS, 10, "bold"),
    "body": (_SANS, 9),
    "body_bold": (_SANS, 9, "bold"),
    "small": (_SANS, 8),
    "small_bold": (_SANS, 8, "bold"),
    "kpi": (_MONO, 13, "bold"),
    "mono": (_MONO, 9),
    "mono_bold": (_MONO, 10, "bold"),
    "console": (_MONO, 8),
}


def enable_high_dpi() -> None:
    """Activa escalado HiDPI en Windows antes de crear la ventana principal."""
    if not _IS_WIN:
        return
    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        try:
            ctypes.windll.user32.SetProcessDPIAware()
        except Exception:
            pass


def apply_lab_theme(root: tk.Misc) -> ttk.Style:
    """Configura el tema 'clam' de ttk con la paleta de laboratorio UGTO LaVIRIA."""
    root.configure(bg=PALETTE["bg"])
    style = ttk.Style(root)
    style.theme_use("clam")

    style.configure(".", background=PALETTE["bg"], foreground=PALETTE["text"], font=FONTS["body"])
    style.configure("TFrame", background=PALETTE["bg"])
    style.configure("Card.TFrame", background=PALETTE["card"])
    style.configure("CardAlt.TFrame", background=PALETTE["card_alt"])

    style.configure("TLabel", background=PALETTE["bg"], foreground=PALETTE["text"], font=FONTS["body"])
    style.configure("Card.TLabel", background=PALETTE["card"], foreground=PALETTE["text"], font=FONTS["body"])
    style.configure("CardMuted.TLabel", background=PALETTE["card"], foreground=PALETTE["muted"], font=FONTS["small"])
    style.configure("CardBold.TLabel", background=PALETTE["card"], foreground=PALETTE["text"], font=FONTS["body_bold"])
    style.configure("CardTitle.TLabel", background=PALETTE["card_alt"], foreground=PALETTE["header_bg"], font=FONTS["section"])

    style.configure("TNotebook", background=PALETTE["bg"], borderwidth=0, tabmargins=[2, 6, 2, 0])
    style.configure(
        "TNotebook.Tab",
        background="#E2E8F0",
        foreground=PALETTE["muted"],
        padding=[16, 8],
        font=FONTS["body_bold"],
        borderwidth=0,
    )
    style.map(
        "TNotebook.Tab",
        background=[("selected", PALETTE["card"]), ("active", "#CBD5E1")],
        foreground=[("selected", PALETTE["header_bg"]), ("active", PALETTE["text"])],
    )

    style.configure(
        "TButton",
        background="#E2E8F0",
        foreground=PALETTE["text"],
        borderwidth=1,
        bordercolor=PALETTE["border"],
        focusthickness=1,
        focuscolor=PALETTE["primary"],
        padding=[10, 5],
        font=FONTS["body_bold"],
    )
    style.map(
        "TButton",
        background=[("active", "#CBD5E1"), ("disabled", "#F1F5F9")],
        foreground=[("disabled", "#94A3B8")],
    )

    for name, bg, hov in [
        ("Primary.TButton", PALETTE["primary"], PALETTE["primary_hover"]),
        ("Success.TButton", PALETTE["success"], PALETTE["success_hover"]),
        ("Teal.TButton", PALETTE["teal"], PALETTE["teal_hover"]),
        ("Danger.TButton", PALETTE["danger"], PALETTE["danger_hover"]),
    ]:
        style.configure(
            name,
            background=bg,
            foreground="#FFFFFF",
            borderwidth=0,
            padding=[11, 6],
            font=FONTS["body_bold"],
        )
        style.map(
            name,
            background=[("active", hov), ("disabled", "#94A3B8")],
            foreground=[("disabled", "#E2E8F0")],
        )

    style.configure(
        "Preset.TButton",
        background=PALETTE["card_alt"],
        foreground=PALETTE["text"],
        borderwidth=1,
        bordercolor=PALETTE["border"],
        padding=[8, 4],
        font=FONTS["small_bold"],
    )
    style.map("Preset.TButton", background=[("active", PALETTE["primary_soft"])])

    style.configure(
        "PresetActive.TButton",
        background=PALETTE["primary_soft"],
        foreground=PALETTE["primary"],
        borderwidth=1,
        bordercolor=PALETTE["primary"],
        padding=[8, 4],
        font=FONTS["small_bold"],
    )
    style.map("PresetActive.TButton", background=[("active", "#BFDBFE")])

    style.configure("Card.TCheckbutton", background=PALETTE["card"], foreground=PALETTE["text"], font=FONTS["body"])
    style.map("Card.TCheckbutton", background=[("active", PALETTE["card"])])
    style.configure("Card.TRadiobutton", background=PALETTE["card"], foreground=PALETTE["text"], font=FONTS["body"])
    style.map("Card.TRadiobutton", background=[("active", PALETTE["card"])])

    style.configure(
        "TEntry",
        fieldbackground="#FFFFFF",
        foreground=PALETTE["text"],
        bordercolor=PALETTE["border"],
        padding=[5, 3],
        font=FONTS["mono"],
    )
    style.configure(
        "TCombobox",
        fieldbackground="#FFFFFF",
        background="#E2E8F0",
        foreground=PALETTE["text"],
        bordercolor=PALETTE["border"],
        padding=[5, 3],
        font=FONTS["body"],
    )

    style.configure(
        "Card.Horizontal.TScale",
        background=PALETTE["card"],
        troughcolor="#E2E8F0",
        sliderlength=16,
        sliderthickness=14,
        borderwidth=0,
    )
    style.configure(
        "Vertical.TScrollbar",
        background="#CBD5E1",
        troughcolor=PALETTE["bg"],
        borderwidth=0,
        arrowsize=12,
    )
    return style


class StatusBadge(tk.Label):
    """Pill de estado de color semantico."""

    _STATES = {
        "idle": ("#E2E8F0", "#475569"),
        "usb": (PALETTE["primary_soft"], PALETTE["primary"]),
        "bt": (PALETTE["teal_soft"], PALETTE["teal"]),
        "ok": (PALETTE["success_soft"], PALETTE["success"]),
        "warn": (PALETTE["warning_soft"], PALETTE["warning"]),
        "err": (PALETTE["danger_soft"], PALETTE["danger"]),
    }

    def __init__(self, master, text: str = "Desconectado", kind: str = "idle"):
        bg, fg = self._STATES.get(kind, self._STATES["idle"])
        super().__init__(
            master,
            text=text,
            bg=bg,
            fg=fg,
            font=FONTS["small_bold"],
            padx=10,
            pady=4,
            relief=tk.FLAT,
        )

    def set_state(self, kind: str, text: str) -> None:
        """Actualiza el color semantico ('idle','usb','bt','ok','warn','err') y texto del badge."""
        bg, fg = self._STATES.get(kind, self._STATES["idle"])
        self.configure(bg=bg, fg=fg, text=text)


class HeaderBar(tk.Frame):
    """Barra superior institucional con selector de puerto, estado y paro STOP."""

    def __init__(
        self,
        master,
        title: str,
        subtitle: str,
        port_var: tk.StringVar,
        on_refresh: Callable[[], None],
        on_connect: Callable[[], None],
        on_stop: Callable[[], None],
    ):
        super().__init__(master, bg=PALETTE["header_bg"])

        top = tk.Frame(self, bg=PALETTE["header_bg"], padx=14, pady=9)
        top.pack(fill=tk.X)

        left = tk.Frame(top, bg=PALETTE["header_bg"])
        left.pack(side=tk.LEFT, fill=tk.Y)
        tk.Label(
            left, text=title, bg=PALETTE["header_bg"], fg=PALETTE["header_fg"], font=FONTS["title"], anchor="w"
        ).pack(anchor="w")
        tk.Label(
            left, text=subtitle, bg=PALETTE["header_bg"], fg=PALETTE["header_muted"], font=FONTS["small"], anchor="w"
        ).pack(anchor="w")

        right = tk.Frame(top, bg=PALETTE["header_bg"])
        right.pack(side=tk.RIGHT)

        self.stop_btn = tk.Button(
            right,
            text="PARO DE EMERGENCIA (STOP)",
            bg=PALETTE["danger"],
            fg="#FFFFFF",
            activebackground=PALETTE["danger_hover"],
            activeforeground="#FFFFFF",
            font=FONTS["body_bold"],
            relief=tk.FLAT,
            cursor="hand2",
            padx=14,
            pady=6,
            command=on_stop,
        )
        self.stop_btn.pack(side=tk.RIGHT, padx=(10, 0))

        self.status_badge = StatusBadge(right, text="Desconectado", kind="idle")
        self.status_badge.pack(side=tk.RIGHT, padx=(8, 0))

        self.btn_connect = ttk.Button(right, text="Conectar", style="Primary.TButton", command=on_connect)
        self.btn_connect.pack(side=tk.RIGHT, padx=(6, 0))

        ttk.Button(right, text="Actualizar", command=on_refresh).pack(side=tk.RIGHT, padx=(6, 0))

        self.port_combo = ttk.Combobox(right, textvariable=port_var, width=28, state="normal")
        self.port_combo.pack(side=tk.RIGHT, padx=(6, 0))

        tk.Label(
            right, text="Puerto / RFCOMM:", bg=PALETTE["header_bg"], fg=PALETTE["header_fg"], font=FONTS["small_bold"]
        ).pack(side=tk.RIGHT, padx=(0, 4))

        # Franja dorada institucional UGTO
        tk.Frame(self, bg=PALETTE["gold"], height=3).pack(fill=tk.X)


class SectionCard(tk.Frame):
    """Tarjeta blanca con borde sutil, cabecera limpia y contenedor self.body."""

    def __init__(self, master, title: str, subtitle: str = "", padding: int = 10):
        super().__init__(
            master,
            bg=PALETTE["card"],
            highlightbackground=PALETTE["border"],
            highlightthickness=1,
            bd=0,
        )
        hdr = tk.Frame(self, bg=PALETTE["card_alt"], padx=10, pady=6)
        hdr.pack(fill=tk.X)
        tk.Label(
            hdr, text=title, bg=PALETTE["card_alt"], fg=PALETTE["header_bg"], font=FONTS["section"], anchor="w"
        ).pack(side=tk.LEFT)
        if subtitle:
            tk.Label(
                hdr, text=subtitle, bg=PALETTE["card_alt"], fg=PALETTE["muted"], font=FONTS["small"], anchor="e"
            ).pack(side=tk.RIGHT)
        tk.Frame(self, bg=PALETTE["border"], height=1).pack(fill=tk.X)

        self.body = ttk.Frame(self, style="Card.TFrame", padding=padding)
        self.body.pack(fill=tk.BOTH, expand=True)


class MetricCard(tk.Frame):
    """Tarjeta KPI compacta con barra lateral de color."""

    def __init__(self, master, label: str, initial: str = "--", subtext: str = "", accent: str = PALETTE["primary"]):
        super().__init__(
            master,
            bg=PALETTE["card"],
            highlightbackground=PALETTE["border"],
            highlightthickness=1,
            bd=0,
        )
        self._bar = tk.Frame(self, bg=accent, width=4)
        self._bar.pack(side=tk.LEFT, fill=tk.Y)

        inner = tk.Frame(self, bg=PALETTE["card"], padx=10, pady=6)
        inner.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        tk.Label(
            inner, text=label.upper(), bg=PALETTE["card"], fg=PALETTE["muted"], font=FONTS["small_bold"], anchor="w"
        ).pack(fill=tk.X)
        self._val_lbl = tk.Label(
            inner, text=initial, bg=PALETTE["card"], fg=PALETTE["text"], font=FONTS["kpi"], anchor="w"
        )
        self._val_lbl.pack(fill=tk.X, pady=(1, 0))
        self._sub_lbl = tk.Label(
            inner, text=subtext, bg=PALETTE["card"], fg=PALETTE["muted"], font=FONTS["small"], anchor="w"
        )
        self._sub_lbl.pack(fill=tk.X)

    def set(self, value: str, subtext: Optional[str] = None, accent: Optional[str] = None) -> None:
        """Actualiza valor principal, subtitulo y color de acento lateral de la tarjeta KPI."""
        self._val_lbl.configure(text=value)
        if subtext is not None:
            self._sub_lbl.configure(text=subtext)
        if accent is not None:
            self._bar.configure(bg=accent)


class DistanceBar(tk.Frame):
    """Medidor visual horizontal de distancia HC-SR04 (0..100 cm) con marcas de umbral."""

    def __init__(self, master, label: str, max_cm: float = 100.0):
        super().__init__(master, bg=PALETTE["card"])
        self.max_cm = max_cm
        self._last_cm: Optional[float] = None
        self._safety = 12.0
        self._obs = 28.0

        tk.Label(
            self, text=label, bg=PALETTE["card"], fg=PALETTE["text"], font=FONTS["body_bold"], width=15, anchor="w"
        ).grid(row=0, column=0, sticky="w")
        self.canvas = tk.Canvas(
            self, height=18, bg="#E2E8F0", highlightthickness=1, highlightbackground=PALETTE["border"], bd=0
        )
        self.canvas.grid(row=0, column=1, sticky="ew", padx=6)
        self.val_lbl = tk.Label(
            self, text="-- cm", bg=PALETTE["card"], fg=PALETTE["text"], font=FONTS["mono_bold"], width=10, anchor="e"
        )
        self.val_lbl.grid(row=0, column=2, sticky="e")
        self.columnconfigure(1, weight=1)
        self.canvas.bind("<Configure>", lambda _e: self._redraw())

    def set_distance(self, cm: Optional[float], safety_cm: float = 12.0, obs_cm: float = 28.0) -> None:
        """Fija la distancia medida (cm) y umbrales para colorear la barra (verde/ambar/rojo)."""
        self._last_cm = cm
        self._safety = safety_cm
        self._obs = obs_cm
        self._redraw()

    def _redraw(self) -> None:
        """Redibuja la barra proporcional y las lineas punteadas de safetyStopCm y obsBothCm."""
        w = max(40, self.canvas.winfo_width())
        h = max(14, self.canvas.winfo_height())
        self.canvas.delete("all")

        cm = self._last_cm
        if cm is None:
            self.val_lbl.configure(text="-- cm", fg=PALETTE["muted"])
            return

        if cm >= 900.0:
            self.val_lbl.configure(text=">400 cm", fg=PALETTE["success"])
            fill_w = w
            color = PALETTE["success"]
        else:
            frac = max(0.0, min(1.0, cm / self.max_cm))
            fill_w = int(round(frac * w))
            if cm < self._safety:
                color = PALETTE["danger"]
            elif cm < self._obs:
                color = PALETTE["warning"]
            else:
                color = PALETTE["success"]
            self.val_lbl.configure(text=f"{cm:5.1f} cm", fg=color)

        if fill_w > 0:
            self.canvas.create_rectangle(0, 0, fill_w, h, fill=color, width=0)

        for thr_cm, line_col in [(self._safety, "#991B1B"), (self._obs, "#92400E")]:
            x = int(round(max(0.0, min(1.0, thr_cm / self.max_cm)) * w))
            self.canvas.create_line(x, 0, x, h, fill=line_col, dash=(2, 2), width=1)


def style_console(text_widget: tk.Text) -> None:
    """Aplica estilo terminal oscuro y etiquetas de color a un widget tk.Text."""
    text_widget.configure(
        bg=PALETTE["console_bg"],
        fg=PALETTE["console_fg"],
        insertbackground=PALETTE["console_fg"],
        selectbackground="#334155",
        relief=tk.FLAT,
        borderwidth=0,
        padx=8,
        pady=6,
        font=FONTS["console"],
    )
    text_widget.tag_configure("tx", foreground="#38BDF8")
    text_widget.tag_configure("ok", foreground="#4ADE80")
    text_widget.tag_configure("warn", foreground="#FBBF24")
    text_widget.tag_configure("err", foreground="#F87171")
    text_widget.tag_configure("info", foreground="#CBD5E1")


def append_console_line(text_widget: tk.Text, msg: str) -> None:
    """Inserta una linea en el log con color automatico segun prefijo/estado."""
    up = msg.upper()
    if any(k in up for k in ("ERROR", "ERR,", "ABORT", "STALL", "DESCONECTADO", "TIMEOUT")):
        tag = "err"
    elif any(k in up for k in ("AVISO", "BLOCKED", "PAUSED", "CAYO")):
        tag = "warn"
    elif any(k in up for k in ("DONE", "ARRIVED", "PATH_OK", "ARENA_OK", "CLEAR_MAP_OK", "[OK]")):
        tag = "ok"
    elif msg.startswith(">>"):
        tag = "tx"
    else:
        tag = "info"
    text_widget.insert(tk.END, msg + "\n", tag)
    text_widget.see(tk.END)


def style_matplotlib_axes(ax) -> None:
    """Estiliza ejes Matplotlib para pantalla y exportacion limpia a 300 DPI."""
    ax.set_facecolor("#FFFFFF")
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.spines["left"].set_color(PALETTE["border"])
    ax.spines["bottom"].set_color(PALETTE["border"])
    ax.tick_params(colors=PALETTE["muted"], labelsize=8.5)
    ax.grid(True, linestyle=":", color="#CBD5E1", alpha=0.8)


class SliderField(ttk.Frame):
    """Campo compuesto con etiqueta, barra deslizante, caja numerica sincronizada y unidad."""

    def __init__(
        self,
        master,
        label: str,
        from_: float,
        to: float,
        resolution: float = 1.0,
        unit: str = "",
        variable: Optional[TkNumVar] = None,
        on_release: Optional[Callable[[float], None]] = None,
        on_change: Optional[Callable[[float], None]] = None,
        length: int = 200,
        label_width: int = 22,
        decimals: Optional[int] = None,
    ):
        super().__init__(master, style="Card.TFrame")
        self.from_ = float(from_)
        self.to = float(to)
        self.resolution = float(resolution) if resolution > 0 else 1.0
        self.unit = unit
        self.on_release = on_release
        self.on_change = on_change
        self.is_int = isinstance(variable, tk.IntVar) or (decimals == 0)
        if decimals is None:
            txt = f"{self.resolution:g}"
            decimals = len(txt.split(".")[1]) if "." in txt else 0
        self.decimals = 0 if self.is_int else decimals

        self.var: TkNumVar = variable if variable is not None else tk.DoubleVar(value=self.from_)
        init_val = self._safe_get()
        self._last_committed = init_val
        self._scale_var = tk.DoubleVar(value=self._clamp_only(init_val))
        self._entry_var = tk.StringVar(value=self._fmt(init_val))
        self._syncing = False

        ttk.Label(self, text=label, width=label_width, anchor="w", style="Card.TLabel").grid(row=0, column=0, sticky="w")
        self.scale = ttk.Scale(
            self,
            from_=self.from_,
            to=self.to,
            orient=tk.HORIZONTAL,
            length=length,
            variable=self._scale_var,
            style="Card.Horizontal.TScale",
            command=self._on_scale_move,
        )
        self.scale.grid(row=0, column=1, sticky="ew", padx=(4, 4))
        self.entry = ttk.Entry(self, textvariable=self._entry_var, width=7, justify="right")
        self.entry.grid(row=0, column=2, sticky="e")
        ttk.Label(
            self, text=unit, width=max(4, len(unit) + 1), anchor="w", style="CardMuted.TLabel"
        ).grid(row=0, column=3, sticky="w", padx=(3, 0))
        self.columnconfigure(1, weight=1)

        self.scale.bind("<ButtonRelease-1>", lambda _e: self._commit_scale_release())
        self.scale.bind("<KeyRelease-Left>", lambda _e: self._commit_scale_release())
        self.scale.bind("<KeyRelease-Right>", lambda _e: self._commit_scale_release())
        self.entry.bind("<Return>", self._on_entry_commit)
        self.entry.bind("<KP_Enter>", self._on_entry_commit)
        self.entry.bind("<FocusOut>", self._on_entry_commit)
        self.var.trace_add("write", self._on_var_write)

    # ------------------------------------------------------------- helpers
    def _safe_get(self) -> float:
        try:
            return float(self.var.get())
        except (tk.TclError, ValueError):
            return self.from_

    def _clamp_only(self, v: float) -> float:
        return max(self.from_, min(self.to, v))

    def _snap(self, v: float) -> float:
        v = self._clamp_only(v)
        steps = round((v - self.from_) / self.resolution)
        v = self.from_ + steps * self.resolution
        v = self._clamp_only(v)
        return float(int(round(v))) if self.is_int else round(v, 6)

    def _fmt(self, v: float) -> str:
        return f"{int(round(v))}" if self.is_int else f"{v:.{self.decimals}f}"

    def _push(self, v: float) -> None:
        self._syncing = True
        try:
            self.var.set(int(round(v)) if self.is_int else v)
            self._scale_var.set(self._clamp_only(v))
            self._entry_var.set(self._fmt(v))
        finally:
            self._syncing = False

    # ------------------------------------------------------------ eventos
    def _on_scale_move(self, _raw: str) -> None:
        if self._syncing:
            return
        v = self._snap(self._scale_var.get())
        self._push(v)
        if self.on_change:
            self.on_change(v)

    def _commit_scale_release(self) -> None:
        v = self._snap(self._safe_get())
        self._last_committed = v
        self._fire_release()

    def _on_entry_commit(self, _event=None) -> None:
        txt = self._entry_var.get().strip().replace(",", ".")
        try:
            v = self._snap(float(txt))
        except ValueError:
            self._entry_var.set(self._fmt(self._safe_get()))
            return
        changed = abs(v - self._last_committed) > 1e-9
        self._push(v)
        if changed:
            self._last_committed = v
            if self.on_change:
                self.on_change(v)
            self._fire_release()

    def _on_var_write(self, *_args) -> None:
        if self._syncing:
            return
        raw = self._safe_get()
        self._syncing = True
        try:
            self._scale_var.set(self._clamp_only(raw))
            self._entry_var.set(self._fmt(raw))
            self._last_committed = raw
        finally:
            self._syncing = False

    def _fire_release(self) -> None:
        if self.on_release:
            self.on_release(self.get())

    # -------------------------------------------------------------- API
    def get(self) -> float:
        """Devuelve el valor actual ajustado al paso (resolution) y rango permitido."""
        return self._snap(self._safe_get())

    def set(self, v: float) -> None:
        """Asigna un valor nuevo sincronizando variable Tk, deslizador y caja de texto."""
        snapped = self._snap(float(v))
        self._push(snapped)
        self._last_committed = snapped

    def set_state(self, enabled: bool) -> None:
        """Habilita o deshabilita el control completo (escala y campo de entrada)."""
        st = "!disabled" if enabled else "disabled"
        self.scale.state([st])
        self.entry.state([st])


class ScrollableFrame(ttk.Frame):
    """Contenedor vertical con barra de desplazamiento adaptable al contenido."""

    def __init__(self, master, width: Optional[int] = None, bg: Optional[str] = None):
        super().__init__(master)
        bg_col = bg or PALETTE["bg"]
        self.canvas = tk.Canvas(self, bg=bg_col, highlightthickness=0, borderwidth=0)
        if width is not None:
            self.canvas.configure(width=width)
        self.scrollbar = ttk.Scrollbar(self, orient=tk.VERTICAL, command=self.canvas.yview)
        self.inner = ttk.Frame(self.canvas)

        self._window_id = self.canvas.create_window((0, 0), window=self.inner, anchor="nw")
        self.canvas.configure(yscrollcommand=self.scrollbar.set)

        self.canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.scrollbar.pack(side=tk.RIGHT, fill=tk.Y)

        self.inner.bind("<Configure>", self._on_inner_configure)
        self.canvas.bind("<Configure>", self._on_canvas_configure)
        self.canvas.bind("<Enter>", self._bind_wheel)
        self.canvas.bind("<Leave>", self._unbind_wheel)
        self.inner.bind("<Enter>", self._bind_wheel)
        self.inner.bind("<Leave>", self._unbind_wheel)

    def _on_inner_configure(self, _event=None) -> None:
        self.canvas.configure(scrollregion=self.canvas.bbox("all"))

    def _on_canvas_configure(self, event) -> None:
        self.canvas.itemconfigure(self._window_id, width=event.width)

    def _on_mousewheel(self, event) -> None:
        """Desplaza el canvas verticalmente de forma compatible con Windows y Linux."""
        if event.num == 4:
            self.canvas.yview_scroll(-1, "units")
        elif event.num == 5:
            self.canvas.yview_scroll(1, "units")
        elif event.delta:
            step = -1 if event.delta > 0 else 1
            self.canvas.yview_scroll(step, "units")

    def _bind_wheel(self, _event=None) -> None:
        if platform.system() == "Linux":
            self.canvas.bind_all("<Button-4>", self._on_mousewheel)
            self.canvas.bind_all("<Button-5>", self._on_mousewheel)
        else:
            self.canvas.bind_all("<MouseWheel>", self._on_mousewheel)

    def _unbind_wheel(self, _event=None) -> None:
        if platform.system() == "Linux":
            self.canvas.unbind_all("<Button-4>")
            self.canvas.unbind_all("<Button-5>")
        else:
            self.canvas.unbind_all("<MouseWheel>")
