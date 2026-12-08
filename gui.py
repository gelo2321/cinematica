from datetime import datetime
import tkinter as tk
import customtkinter as ctk
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
import numpy as np

from kinematics import Robot6DOF
from serial_comm import SerialManager

ctk.set_appearance_mode("dark")
ctk.set_default_color_theme("blue")


class RobotApp(ctk.CTk):
    def __init__(self):
        super().__init__()

        self.title("Control Cinemático 6-DOF | Python + Arduino Mega")
        self.geometry("1420x820")
        self.minsize(1200, 720)

        self.robot = Robot6DOF()
        self.serial_mgr = SerialManager(on_log_callback=self._thread_safe_log)

        # Estado articular actual (en grados, centrado en 0°)
        self.current_q = [0.0, 20.0, -30.0, 0.0, 25.0, 0.0]
        self.send_timer = None

        self._build_top_bar()
        self._build_main_layout()
        self._refresh_ports()
        self._update_robot_state(send_serial=False)

    # ------------------------------------------------------------------
    # BARRA SUPERIOR: PUERTO COM Y CONFIRMACIÓN DE CONEXIÓN
    # ------------------------------------------------------------------
    def _build_top_bar(self):
        top = ctk.CTkFrame(self, height=56, corner_radius=8)
        top.pack(fill="x", padx=12, pady=(12, 6))

        ctk.CTkLabel(
            top, text="ROBOT 6-DOF STUDIO", font=ctk.CTkFont(size=16, weight="bold")
        ).pack(side="left", padx=16)

        # Controles de conexión a la derecha
        self.status_badge = ctk.CTkLabel(
            top,
            text="● DESCONECTADO",
            text_color="#FF5555",
            font=ctk.CTkFont(size=13, weight="bold"),
        )
        self.status_badge.pack(side="right", padx=16)

        self.btn_connect = ctk.CTkButton(
            top, text="Conectar", width=110, command=self._toggle_connection
        )
        self.btn_connect.pack(side="right", padx=6, pady=10)

        self.btn_refresh = ctk.CTkButton(
            top, text="↻", width=36, fg_color="#333333", command=self._refresh_ports
        )
        self.btn_refresh.pack(side="right", padx=4)

        self.port_combo = ctk.CTkComboBox(top, values=["Sin puertos"], width=140)
        self.port_combo.pack(side="right", padx=6)

        ctk.CTkLabel(top, text="Puerto COM:").pack(side="right", padx=(10, 4))

    # ------------------------------------------------------------------
    # DISTRIBUCIÓN PRINCIPAL DE 3 COLUMNAS
    # ------------------------------------------------------------------
    def _build_main_layout(self):
        container = ctk.CTkFrame(self, fg_color="transparent")
        container.pack(fill="both", expand=True, padx=12, pady=(6, 12))

        container.grid_columnconfigure(0, weight=3, minsize=380)  # Control FK/IK
        container.grid_columnconfigure(1, weight=5, minsize=480)  # Visor 3D
        container.grid_columnconfigure(2, weight=3, minsize=340)  # Monitor Serial
        container.grid_rowconfigure(0, weight=1)

        self._build_left_control_panel(container)
        self._build_center_3d_panel(container)
        self._build_right_serial_panel(container)

    # ------------------------------------------------------------------
    # COLUMNA IZQUIERDA: PESTAÑAS FK / IK / DH + TELEMETRÍA
    # ------------------------------------------------------------------
    def _build_left_control_panel(self, parent):
        left = ctk.CTkFrame(parent, corner_radius=8)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 6))

        self.tabview = ctk.CTkTabview(left)
        self.tabview.pack(fill="both", expand=True, padx=10, pady=(6, 6))

        tab_fk = self.tabview.add("Directa (FK)")
        tab_ik = self.tabview.add("Inversa (IK)")
        tab_dh = self.tabview.add("Parámetros DH")

        # --- PESTAÑA 1: CINEMÁTICA DIRECTA ---
        self.sliders = []
        self.angle_labels = []

        for i, link in enumerate(self.robot.dh_table):
            row_frame = ctk.CTkFrame(tab_fk, fg_color="transparent")
            row_frame.pack(fill="x", pady=6)

            header = ctk.CTkFrame(row_frame, fg_color="transparent")
            header.pack(fill="x")

            ctk.CTkLabel(
                header,
                text=f"θ{i+1} - {link['joint']}",
                font=ctk.CTkFont(size=12, weight="bold"),
            ).pack(side="left")

            val_lbl = ctk.CTkLabel(header, text="0.0°", text_color="#4CC9F0")
            val_lbl.pack(side="right")
            self.angle_labels.append(val_lbl)

            slider = ctk.CTkSlider(
                row_frame,
                from_=link["min"],
                to=link["max"],
                number_of_steps=180,
                command=lambda val, idx=i: self._on_slider_change(idx, val),
            )
            slider.set(self.current_q[i])
            slider.pack(fill="x", pady=(2, 0))
            self.sliders.append(slider)

        ctk.CTkButton(
            tab_fk,
            text="Posición Home (0°)",
            fg_color="#3A3A3A",
            command=self._go_home,
        ).pack(fill="x", pady=(14, 4))

        # --- PESTAÑA 2: CINEMÁTICA INVERSA ---
        self.ik_entries = {}
        ik_fields = [
            ("x", "Posición X (mm):", "150.0"),
            ("y", "Posición Y (mm):", "0.0"),
            ("z", "Posición Z (mm):", "180.0"),
            ("roll", "Roll (°):", "0.0"),
            ("pitch", "Pitch (°):", "90.0"),
            ("yaw", "Yaw (°):", "0.0"),
        ]

        for key, label_text, default_val in ik_fields:
            f = ctk.CTkFrame(tab_ik, fg_color="transparent")
            f.pack(fill="x", pady=5)
            ctk.CTkLabel(f, text=label_text, width=140, anchor="w").pack(side="left")
            entry = ctk.CTkEntry(f)
            entry.insert(0, default_val)
            entry.pack(side="right", expand=True, fill="x")
            self.ik_entries[key] = entry

        ctk.CTkButton(
            tab_ik,
            text="Calcular IK y Mover Robot",
            command=self._solve_ik,
        ).pack(fill="x", pady=(14, 6))

        self.ik_status_lbl = ctk.CTkLabel(
            tab_ik, text="Listo para calcular.", text_color="#AAAAAA", wraplength=320
        )
        self.ik_status_lbl.pack(pady=4)

        # --- PESTAÑA 3: TABLA DE PARÁMETROS DH ---
        dh_text = ctk.CTkTextbox(tab_dh, font=ctk.CTkFont(family="Consolas", size=12))
        dh_text.pack(fill="both", expand=True, pady=4)
        dh_text.insert("end", "Eje | d (mm) | a (mm) | alpha (°)\n")
        dh_text.insert("end", "-" * 38 + "\n")
        for i, row in enumerate(self.robot.dh_table):
            line = f"J{i+1}  | {row['d']:6.1f} | {row['a']:6.1f} | {np.rad2deg(row['alpha']):8.1f}\n"
            dh_text.insert("end", line)
        dh_text.configure(state="disabled")

        # --- TARJETA INFERIOR: TELEMETRÍA SIEMPRE VISIBLE ---
        telemetry = ctk.CTkFrame(left, fg_color="#1A1A1A", corner_radius=8)
        telemetry.pack(fill="x", padx=10, pady=(0, 10))

        ctk.CTkLabel(
            telemetry,
            text="PARÁMETROS EN TIEMPO REAL",
            font=ctk.CTkFont(size=12, weight="bold"),
            text_color="#4CC9F0",
        ).pack(anchor="w", padx=10, pady=(8, 2))

        self.telemetry_lbl = ctk.CTkLabel(
            telemetry,
            text="",
            justify="left",
            font=ctk.CTkFont(family="Consolas", size=12),
        )
        self.telemetry_lbl.pack(anchor="w", padx=10, pady=(0, 8))

    # ------------------------------------------------------------------
    # COLUMNA CENTRAL: MODELO 3D DEL ROBOT
    # ------------------------------------------------------------------
    def _build_center_3d_panel(self, parent):
        center = ctk.CTkFrame(parent, corner_radius=8)
        center.grid(row=0, column=1, sticky="nsew", padx=6)

        ctk.CTkLabel(
            center,
            text="SIMULACIÓN 3D EN TIEMPO REAL",
            font=ctk.CTkFont(size=13, weight="bold"),
        ).pack(pady=(8, 0))

        self.fig = Figure(figsize=(5, 5), dpi=100, facecolor="#242424")
        self.ax = self.fig.add_subplot(111, projection="3d")
        self.ax.set_facecolor("#1E1E1E")

        self.canvas = FigureCanvasTkAgg(self.fig, master=center)
        self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=8, pady=8)

    # ------------------------------------------------------------------
    # COLUMNA DERECHA: MONITOR SERIAL
    # ------------------------------------------------------------------
    def _build_right_serial_panel(self, parent):
        right = ctk.CTkFrame(parent, corner_radius=8)
        right.grid(row=0, column=2, sticky="nsew", padx=(6, 0))

        header = ctk.CTkFrame(right, fg_color="transparent")
        header.pack(fill="x", padx=10, pady=(8, 4))

        ctk.CTkLabel(
            header,
            text="MONITOR SERIAL (ARDUINO MEGA)",
            font=ctk.CTkFont(size=13, weight="bold"),
        ).pack(side="left")

        ctk.CTkButton(
            header,
            text="Limpiar",
            width=65,
            height=26,
            fg_color="#3A3A3A",
            command=self._clear_monitor,
        ).pack(side="right")

        self.serial_box = ctk.CTkTextbox(
            right, font=ctk.CTkFont(family="Consolas", size=12), wrap="word"
        )
        self.serial_box.pack(fill="both", expand=True, padx=10, pady=4)
        self.serial_box.configure(state="disabled")

        # Barra de envío manual
        send_bar = ctk.CTkFrame(right, fg_color="transparent")
        send_bar.pack(fill="x", padx=10, pady=(4, 10))

        self.cmd_entry = ctk.CTkEntry(
            send_bar, placeholder_text="Comando manual (ej: <90,90,90,90,90,90>)"
        )
        self.cmd_entry.pack(side="left", fill="x", expand=True, padx=(0, 6))
        self.cmd_entry.bind("<Return>", lambda _: self._send_manual_cmd())

        ctk.CTkButton(
            send_bar, text="Enviar", width=75, command=self._send_manual_cmd
        ).pack(side="right")

    # ------------------------------------------------------------------
    # LÓGICA DE CONTROL Y ACTUALIZACIÓN
    # ------------------------------------------------------------------
    def _on_slider_change(self, index, value):
        self.current_q[index] = round(float(value), 1)
        self._update_robot_state(send_serial=True)

    def _go_home(self):
        self.current_q = [0.0] * 6
        for i, slider in enumerate(self.sliders):
            slider.set(0.0)
        self._update_robot_state(send_serial=True)

    def _solve_ik(self):
        try:
            vals = {k: float(e.get()) for k, e in self.ik_entries.items()}
        except ValueError:
            self.ik_status_lbl.configure(
                text="Error: ingresa solo valores numéricos.", text_color="#FF5555"
            )
            return

        ok, q_sol, msg = self.robot.inverse_kinematics(
            vals["x"], vals["y"], vals["z"],
            vals["roll"], vals["pitch"], vals["yaw"],
            self.current_q,
        )

        color = "#50FA7B" if ok else "#FF5555"
        self.ik_status_lbl.configure(text=msg, text_color=color)

        if ok:
            self.current_q = q_sol
            for i, slider in enumerate(self.sliders):
                slider.set(q_sol[i])
            self._update_robot_state(send_serial=True)

    def _update_robot_state(self, send_serial=True):
        points, pose = self.robot.forward_kinematics(self.current_q)
        servo_angles = self.robot.to_servo_angles(self.current_q)

        # Actualizar etiquetas de los sliders
        for i, lbl in enumerate(self.angle_labels):
            lbl.configure(text=f"{self.current_q[i]:.1f}° (Servo: {servo_angles[i]}°)")

        # Actualizar tarjeta de telemetría
        info = (
            f"Efector XYZ : X={pose['x']:6.1f}  Y={pose['y']:6.1f}  Z={pose['z']:6.1f} mm\n"
            f"Orientación : R={pose['roll']:6.1f}° P={pose['pitch']:6.1f}° Y={pose['yaw']:6.1f}°\n"
            f"Trama Servo : <{','.join(map(str, servo_angles))}>"
        )
        self.telemetry_lbl.configure(text=info)

        # Sincronizar campos de IK con la posición actual si estamos en modo FK
        if self.tabview.get() == "Directa (FK)":
            for key in ["x", "y", "z", "roll", "pitch", "yaw"]:
                self.ik_entries[key].delete(0, "end")
                self.ik_entries[key].insert(0, f"{pose[key]:.1f}")

        self._draw_robot_3d(points)

        # Limitar frecuencia de envío serial a 20 Hz (cada 50 ms) para no saturar Arduino
        if send_serial and self.serial_mgr.is_connected:
            if self.send_timer is not None:
                self.after_cancel(self.send_timer)
            self.send_timer = self.after(
                50, lambda: self.serial_mgr.send_angles(servo_angles)
            )

    def _draw_robot_3d(self, points):
        elev, azim = self.ax.elev, self.ax.azim
        self.ax.cla()
        self.ax.set_facecolor("#1E1E1E")

        xs, ys, zs = points[:, 0], points[:, 1], points[:, 2]

        # Dibujar eslabones y articulaciones
        self.ax.plot(xs, ys, zs, color="#00B4D8", linewidth=4, zorder=3)
        self.ax.scatter(xs[:-1], ys[:-1], zs[:-1], color="#FFB703", s=55, zorder=4)
        self.ax.scatter(xs[-1], ys[-1], zs[-1], color="#FF5555", s=80, label="Efector", zorder=5)

        # Base de referencia
        self.ax.scatter([0], [0], [0], color="#FFFFFF", s=90, marker="^")

        limit = 320
        self.ax.set_xlim([-limit, limit])
        self.ax.set_ylim([-limit, limit])
        self.ax.set_zlim([0, limit * 1.3])
        self.ax.set_xlabel("X (mm)", color="white")
        self.ax.set_ylabel("Y (mm)", color="white")
        self.ax.set_zlabel("Z (mm)", color="white")
        self.ax.tick_params(colors="#CCCCCC", labelsize=8)
        self.ax.view_init(elev=elev, azim=azim)

        self.canvas.draw_idle()

    # ------------------------------------------------------------------
    # GESTIÓN SERIAL Y MONITOR
    # ------------------------------------------------------------------
    def _refresh_ports(self):
        ports = self.serial_mgr.get_available_ports()
        if ports:
            self.port_combo.configure(values=ports)
            self.port_combo.set(ports[0])
        else:
            self.port_combo.configure(values=["Sin puertos"])
            self.port_combo.set("Sin puertos")

    def _toggle_connection(self):
        if self.serial_mgr.is_connected:
            self.serial_mgr.disconnect()
            self.btn_connect.configure(text="Conectar", fg_color="#1F6AA5")
            self.status_badge.configure(text="● DESCONECTADO", text_color="#FF5555")
        else:
            port = self.port_combo.get()
            if not port or port == "Sin puertos":
                self._append_log("ERR", "Selecciona un puerto COM válido.")
                return

            ok, _ = self.serial_mgr.connect(port, baudrate=115200)
            if ok:
                self.btn_connect.configure(text="Desconectar", fg_color="#B23A48")
                self.status_badge.configure(text=f"● CONECTADO ({port})", text_color="#50FA7B")

    def _send_manual_cmd(self):
        text = self.cmd_entry.get().strip()
        if not text:
            return
        if not self.serial_mgr.is_connected:
            self._append_log("ERR", "No hay conexión activa con Arduino.")
            return
        self.serial_mgr.send_raw(text)
        self.cmd_entry.delete(0, "end")

    def _thread_safe_log(self, direction, message):
        self.after(0, lambda: self._append_log(direction, message))

    def _append_log(self, direction, message):
        timestamp = datetime.now().strftime("%H:%M:%S")
        self.serial_box.configure(state="normal")
        self.serial_box.insert("end", f"[{timestamp}] [{direction}] {message}\n")
        self.serial_box.see("end")
        self.serial_box.configure(state="disabled")

    def _clear_monitor(self):
        self.serial_box.configure(state="normal")
        self.serial_box.delete("1.0", "end")
        self.serial_box.configure(state="disabled")

    def on_closing(self):
        self.serial_mgr.disconnect()
        self.destroy()