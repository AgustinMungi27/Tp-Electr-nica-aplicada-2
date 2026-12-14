#!/usr/bin/env python3
"""Interfaz PC para el tacometro FreeRTOS de Blue Pill (version corregida).

La comunicacion fisica es USB CDC por el conector micro-USB de la placa.
NO se usa el USART/UART de la STM32 ni un conversor USB-UART externo.
"""

import queue
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    raise SystemExit("Falta pyserial. Instale con: pip install pyserial")

VID = 0xCAFE
PID = 0x4001
MAX_LOG_LINES = 300


class TachoApp:
    def __init__(self, root):
        self.root = root
        self.root.title("Tacometro Blue Pill - USB (Corregido)")
        self.root.geometry("760x600")
        self.ser = None
        self.reader = None
        self.stop_evt = threading.Event()
        self.rx = queue.Queue()

        self.port_var = tk.StringVar(value="Buscando Blue Pill USB...")
        self.mode_var = tk.StringVar(value="MODO: LIVE")
        self.pa0_var = tk.StringVar(value="PA0: --")
        self.rpm_var = tk.StringVar(value="--")
        self.status_var = tk.StringVar(value="Desconectado")
        self.ppr_var = tk.StringVar(value="1")
        self.cal_var = tk.StringVar(value="")

        top = ttk.Frame(root, padding=10)
        top.pack(fill="x")
        ttk.Label(top, text="Conexion:").pack(side="left")
        ttk.Label(top, textvariable=self.port_var).pack(side="left", padx=8)
        ttk.Button(top, text="Reconectar", command=self.connect).pack(side="right")

        rpm_box = ttk.LabelFrame(root, text="Medicion", padding=12)
        rpm_box.pack(fill="x", padx=10, pady=6)
        ttk.Label(rpm_box, textvariable=self.mode_var, font=("Segoe UI", 10, "bold")).pack()
        ttk.Label(rpm_box, textvariable=self.rpm_var, font=("Segoe UI", 30, "bold")).pack()
        ttk.Label(rpm_box, textvariable=self.status_var).pack(pady=4)

        controls = ttk.LabelFrame(root, text="Funciones del tacometro", padding=10)
        controls.pack(fill="x", padx=10, pady=6)
        for col in range(4):
            controls.columnconfigure(col, weight=1)

        ttk.Button(controls, text="LIVE", command=lambda: self.send("1")).grid(row=0, column=0, sticky="ew", padx=4, pady=4)
        ttk.Button(controls, text="HOLD", command=lambda: self.send("2")).grid(row=0, column=1, sticky="ew", padx=4, pady=4)
        ttk.Button(controls, text="MAX", command=lambda: self.send("3")).grid(row=0, column=2, sticky="ew", padx=4, pady=4)
        ttk.Button(controls, text="MIN", command=lambda: self.send("4")).grid(row=0, column=3, sticky="ew", padx=4, pady=4)
        ttk.Button(controls, text="RPM / RPS", command=lambda: self.send("5")).grid(row=1, column=0, sticky="ew", padx=4, pady=4)
        ttk.Button(controls, text="Reset MAX/MIN", command=lambda: self.send("8")).grid(row=1, column=1, sticky="ew", padx=4, pady=4)
        ttk.Button(controls, text="Reset CAL", command=lambda: self.send("9")).grid(row=1, column=2, sticky="ew", padx=4, pady=4)
        ttk.Button(controls, text="Estado / PA0", command=lambda: self.send("S")).grid(row=1, column=3, sticky="ew", padx=4, pady=4)
        ttk.Button(controls, text="Cambiar modo PA0 (PD/Flot/PU)", command=lambda: self.send("P")).grid(row=2, column=0, columnspan=2, sticky="ew", padx=4, pady=4)
        ttk.Label(controls, textvariable=self.pa0_var).grid(row=2, column=2, columnspan=2, sticky="w", padx=8, pady=4)

        settings = ttk.LabelFrame(root, text="Configuracion y calibracion", padding=10)
        settings.pack(fill="x", padx=10, pady=6)
        ttk.Label(settings, text="Marcas / alabes por vuelta:").grid(row=0, column=0, sticky="w")
        ttk.Entry(settings, textvariable=self.ppr_var, width=12).grid(row=0, column=1, padx=6)
        ttk.Button(settings, text="Guardar", command=self.set_ppr).grid(row=0, column=2, padx=6)

        ttk.Label(settings, text="RPM del tacometro patron:").grid(row=1, column=0, sticky="w", pady=8)
        ttk.Entry(settings, textvariable=self.cal_var, width=12).grid(row=1, column=1, padx=6)
        ttk.Button(settings, text="Calibrar", command=self.calibrate).grid(row=1, column=2, padx=6)

        terminal_box = ttk.LabelFrame(root, text="Datos USB recibidos", padding=8)
        terminal_box.pack(fill="both", expand=True, padx=10, pady=6)

        term_bar = ttk.Frame(terminal_box)
        term_bar.pack(fill="x", pady=(0, 4))
        ttk.Button(term_bar, text="Limpiar log", command=self.clear_log).pack(side="right")

        self.text = tk.Text(terminal_box, height=12, wrap="word")
        self.text.pack(fill="both", expand=True)

        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.after(40, self.process_rx)
        self.connect()

    def clear_log(self):
        self.text.delete("1.0", "end")

    def find_device(self):
        for p in list_ports.comports():
            if p.vid == VID and p.pid == PID:
                return p.device
        return None

    def connect(self):
        self.disconnect()
        port = self.find_device()
        if not port:
            self.port_var.set("Blue Pill USB no encontrada")
            self.status_var.set("Conecte el micro-USB y pulse Reconectar")
            return
        try:
            self.ser = serial.Serial(port, 115200, timeout=0.05, write_timeout=1)
            self.ser.reset_input_buffer()
            self.port_var.set(f"{port}  [USB CDC VID={VID:04X} PID={PID:04X}]")
            self.status_var.set("Conectado por micro-USB")
            self.stop_evt.clear()
            self.reader = threading.Thread(target=self.read_loop, daemon=True)
            self.reader.start()
            time.sleep(0.1)
            self.send("S")
        except Exception as exc:
            self.port_var.set("Error de conexion")
            self.status_var.set(str(exc))
            self.ser = None

    def disconnect(self):
        self.stop_evt.set()
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def read_loop(self):
        buf = b""
        while not self.stop_evt.is_set() and self.ser is not None:
            try:
                # Lee lo disponible de inmediato sin esperar a llenar 128 bytes.
                waiting = self.ser.in_waiting
                data = self.ser.read(waiting if waiting > 0 else 1)
                if data:
                    buf += data
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        self.rx.put(line.decode("utf-8", errors="replace").rstrip("\r"))
            except Exception as exc:
                self.rx.put(f"[USB desconectado: {exc}]")
                break

    def process_rx(self):
        updated = False
        try:
            while True:
                line = self.rx.get_nowait()
                updated = True
                if line.startswith(("LIVE:", "HOLD:", "MAX :", "MIN :")):
                    prefix, value = line.split(":", 1)
                    self.mode_var.set(f"MODO: {prefix.strip()}")
                    self.rpm_var.set(value.strip())
                elif line.startswith("RPM corregida"):
                    self.rpm_var.set(line.split(":", 1)[1].strip())
                elif line.startswith("Pulsos/vuelta"):
                    val = line.split(":", 1)[1].strip()
                    if val.isdigit():
                        self.ppr_var.set(val)
                elif line.startswith("PA0 modo"):
                    self.pa0_var.set("PA0: " + line.split(":", 1)[1].strip())

                self.text.insert("end", line + "\n")
        except queue.Empty:
            pass

        if updated:
            # Limita el historial para mantener la UI rapida siempre.
            line_count = int(self.text.index("end-1c").split(".")[0])
            if line_count > MAX_LOG_LINES:
                self.text.delete("1.0", f"{line_count - MAX_LOG_LINES}.0")
            self.text.see("end")

        self.root.after(40, self.process_rx)

    def send(self, command):
        if self.ser is None or not self.ser.is_open:
            messagebox.showwarning("USB", "La Blue Pill no esta conectada por USB.")
            return
        try:
            self.ser.write((command + "\r\n").encode("ascii"))
        except Exception as exc:
            messagebox.showerror("USB", str(exc))

    def set_ppr(self):
        try:
            ppr = int(self.ppr_var.get())
            if not 1 <= ppr <= 255:
                raise ValueError
        except ValueError:
            messagebox.showerror("Valor invalido", "Use un numero entre 1 y 255.")
            return
        self.send("6")
        self.root.after(150, lambda: self.send(str(ppr)))

    def calibrate(self):
        try:
            rpm = float(self.cal_var.get().replace(",", "."))
            if rpm <= 0:
                raise ValueError
        except ValueError:
            messagebox.showerror("Valor invalido", "Ingrese las RPM del tacometro patron.")
            return
        self.send("7")
        self.root.after(180, lambda: self.send(f"{rpm:.1f}"))

    def close(self):
        self.disconnect()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    TachoApp(root)
    root.mainloop()
