import threading
import time
import serial
import serial.tools.list_ports


class SerialManager:
    def __init__(self, on_log_callback=None):
        self.ser = None
        self.running = False
        self.read_thread = None
        self.on_log = on_log_callback

    @staticmethod
    def get_available_ports():
        ports = serial.tools.list_ports.comports()
        return [port.device for port in ports]

    @property
    def is_connected(self):
        return self.ser is not None and self.ser.is_open

    def connect(self, port, baudrate=115200):
        if self.is_connected:
            self.disconnect()

        try:
            self.ser = serial.Serial(port=port, baudrate=baudrate, timeout=0.1)
            time.sleep(2.0)  # Esperar reinicio automático del Arduino Mega al abrir puerto
            self.running = True
            self.read_thread = threading.Thread(target=self._read_loop, daemon=True)
            self.read_thread.start()
            self._emit_log("SYS", f"Conectado a {port} ({baudrate} baudios)")
            return True, f"Conectado a {port}"
        except serial.SerialException as e:
            self.ser = None
            self._emit_log("ERR", f"Fallo al conectar: {e}")
            return False, str(e)

    def disconnect(self):
        self.running = False
        if self.ser and self.ser.is_open:
            port_name = self.ser.port
            self.ser.close()
            self._emit_log("SYS", f"Desconectado de {port_name}")
        self.ser = None

    def send_angles(self, servo_angles):
        """Envía trama con formato <a1,a2,a3,a4,a5,a6>"""
        payload = f"<{','.join(map(str, servo_angles))}>"
        self.send_raw(payload)

    def send_raw(self, text):
        if not self.is_connected:
            return
        try:
            clean_msg = text.strip()
            self.ser.write((clean_msg + "\n").encode("utf-8"))
            self._emit_log("TX", clean_msg)
        except serial.SerialException as e:
            self._emit_log("ERR", f"Error de envío: {e}")
            self.disconnect()

    def _read_loop(self):
        while self.running and self.is_connected:
            try:
                if self.ser.in_waiting > 0:
                    line = self.ser.readline().decode("utf-8", errors="replace").strip()
                    if line:
                        self._emit_log("RX", line)
                else:
                    time.sleep(0.02)
            except serial.SerialException:
                break

    def _emit_log(self, direction, message):
        if self.on_log:
            self.on_log(direction, message)