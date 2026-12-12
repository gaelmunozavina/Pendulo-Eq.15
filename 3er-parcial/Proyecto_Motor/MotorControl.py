import re
import threading
import time

try:
    import serial
except ImportError:
    serial = None


class MotorControl:
    """
    Controlador del motor mediante comunicación serial con ESP32 por USB.
    """

    def __init__(self, kt_nm_por_a=0.05):

        self.conexion = None
        self.hilo = None
        self.activo = False

        self.on_data = None
        self.on_message = None
        self.on_status = None
        self.on_telemetry = None  # (voltaje, corriente, torque, torque_objetivo, kt)

        self.lock = threading.Lock()

        # Estado del motor
        self.rpm_objetivo = 0.0
        self.rpm_real = 0.0
        self.potencia = 0.0

        self.posicion = 0.0
        self.posicion_objetivo = 0.0

        # Telemetría del sensor ACS712 / torque / modo péndulo
        self.voltaje = 0.0
        self.corriente = 0.0
        self.torque = 0.0
        self.torque_objetivo = 0.0
        self.torque_pendulo = 0.0
        self.kt = float(kt_nm_por_a)

        self.modo_motor = "velocidad"

    # ======================================================
    # CALLBACKS
    # ======================================================

    def mensaje(self, texto):

        if self.on_message:
            self.on_message(str(texto))

    def enviar_datos(self, objetivo, real, cero, sup, inf):

        if self.on_data:

            self.on_data([
                float(objetivo),
                float(real),
                float(cero),
                float(sup),
                float(inf)
            ])

    def notificar_telemetria(self):

        if self.on_telemetry:

            with self.lock:
                v = float(self.voltaje)
                i = float(self.corriente)
                t = float(self.torque)
                t_obj = float(self.torque_objetivo)
                kt = float(self.kt)

            self.on_telemetry(v, i, t, t_obj, kt)

    def actualizar_estado(self):

        if self.on_status:

            with self.lock:
                estado = {
                    "rpm_objetivo": self.rpm_objetivo,
                    "rpm_real": self.rpm_real,
                    "potencia": self.potencia,
                    "posicion": self.posicion,
                    "posicion_objetivo": self.posicion_objetivo,
                    "voltaje": self.voltaje,
                    "corriente": self.corriente,
                    "torque": self.torque,
                    "torque_objetivo": self.torque_objetivo,
                    "torque_pendulo": self.torque_pendulo,
                    "kt": self.kt,
                    "modo": self.modo_motor,
                    "conectado": self.esta_conectado()
                }

            self.on_status(estado)

    # ======================================================
    # CONEXION SERIAL
    # ======================================================

    def conectar_serial(self, puerto, baudios=115200):

        if serial is None:

            self.mensaje(
                "Error: instala pyserial para utilizar el puerto serial."
            )

            return False

        self.desconectar()

        try:

            self.conexion = serial.Serial(
                puerto,
                baudios,
                timeout=0.1
            )

            time.sleep(2)
            self.conexion.reset_input_buffer()

            self.activo = True

            self.hilo = threading.Thread(
                target=self._bucle_serial,
                daemon=True
            )

            self.hilo.start()

            self.mensaje(f"ESP32 conectado en {puerto}.")
            self.actualizar_estado()

            return True

        except Exception as error:

            self.conexion = None
            self.mensaje(f"Error de conexión: {error}")

            return False

    # ======================================================
    # ENVIO DE COMANDOS Y CALIBRACION / TORQUE / PENDULO
    # ======================================================

    def enviar_comando(self, comando, texto_monitor=None):

        comando = str(comando).strip()

        if not comando:
            return False

        try:

            if self.conexion and self.conexion.is_open:

                self.conexion.write(
                    (comando + "\n").encode("utf-8")
                )

                mostrado = (
                    str(texto_monitor).strip()
                    if texto_monitor is not None
                    else comando
                )
                self.mensaje(f"TX: {mostrado}")

                try:
                    val_num = float(comando.replace(",", "."))
                    if abs(val_num) <= 100.0 and comando.upper() not in ("P", "V"):
                        with self.lock:
                            self.potencia = float(-val_num)
                            self.torque_objetivo = 0.0
                            self.modo_motor = "velocidad"
                        self.actualizar_estado()
                except ValueError:
                    pass

                return True

        except Exception as error:

            self.mensaje(f"Error serial: {error}")
            return False

        self.mensaje("No hay conexión activa.")

        return False

    def calibrar_offset(self):
        with self.lock:
            self.torque_objetivo = 0.0
            if self.modo_motor == "torque":
                self.modo_motor = "velocidad"
        self.actualizar_estado()
        return self.enviar_comando("CAL", texto_monitor="CAL (offset 0 A)")

    def establecer_kt(self, nuevo_kt):
        try:
            kt_val = float(nuevo_kt)
        except (TypeError, ValueError):
            self.mensaje("Valor de Kt inválido.")
            return False

        if abs(kt_val) <= 1e-6:
            self.mensaje("Kt debe ser distinto de cero.")
            return False

        with self.lock:
            self.kt = kt_val
            self.torque = self.corriente * self.kt

        self.actualizar_estado()
        self.notificar_telemetria()
        return self.enviar_comando(f"KT:{kt_val:.5f}")

    def establecer_torque_objetivo(self, torque_nm):
        try:
            t_val = float(torque_nm)
        except (TypeError, ValueError):
            self.mensaje("Torque objetivo inválido.")
            return False

        with self.lock:
            self.torque_objetivo = t_val
            self.modo_motor = "torque"

        self.actualizar_estado()
        self.notificar_telemetria()
        return self.enviar_comando(f"T:{t_val:.4f}")

    def detener_torque(self):
        with self.lock:
            self.torque_objetivo = 0.0
            self.potencia = 0.0
            self.modo_motor = "velocidad"
        self.actualizar_estado()
        self.notificar_telemetria()
        return self.enviar_comando("STOP")

    def iniciar_modo_pendulo(self):
        with self.lock:
            self.torque_objetivo = 0.0
            self.modo_motor = "pendulo"
        self.actualizar_estado()
        return self.enviar_comando("PENDULO", texto_monitor="PENDULO (180° -> balanceo -> 0°)")

    # ======================================================
    # LECTURA SERIAL DEL ESP32
    # ======================================================

    def _bucle_serial(self):

        while self.activo:

            try:

                if self.conexion and self.conexion.in_waiting:

                    linea = (
                        self.conexion.readline()
                        .decode("utf-8", errors="ignore")
                        .strip()
                    )

                    if linea:
                        self._procesar_linea_serial(linea)

                else:

                    time.sleep(0.01)

            except Exception as error:

                self.mensaje(
                    f"Error de lectura serial: {error}"
                )

                break

    def _procesar_linea_serial(self, linea):

        partes = linea.split(",")

        if len(partes) == 5:

            try:

                valores = [
                    float(x.strip())
                    for x in partes
                ]

                self.enviar_datos(*valores)

                with self.lock:
                    self.rpm_objetivo = valores[0]
                    self.rpm_real = valores[1]
                    self.modo_motor = "graficas"

                self.actualizar_estado()

            except ValueError:

                self.mensaje(linea)

        else:

            if not linea.startswith(("POS:", "VOLT:", "CURR:", "TORQ:", "TOBJ:", "PEND_TAU:")):
                self.mensaje("RX: " + linea)

            self._interpretar_mensaje_estado(linea)

    def _interpretar_mensaje_estado(self, linea):

        actualizado = False
        telemetria_actualizada = False
        limpia = linea.strip()

        with self.lock:
            # Línea compacta desde firmware: VOLT:2.590 CURR:0.011 TORQ:0.0005 TOBJ:0.0200
            if "VOLT:" in limpia and "CURR:" in limpia and "TORQ:" in limpia:
                pares = {}
                for token in limpia.split():
                    if ":" in token:
                        clave, valor = token.split(":", 1)
                        try:
                            pares[clave.upper()] = float(valor.replace(",", "."))
                        except ValueError:
                            pass

                if {"VOLT", "CURR", "TORQ"}.issubset(pares.keys()):
                    self.voltaje = pares["VOLT"]
                    self.corriente = pares["CURR"]
                    self.torque = pares["TORQ"]
                    if "TOBJ" in pares:
                        self.torque_objetivo = pares["TOBJ"]
                        if abs(self.torque_objetivo) > 1e-6:
                            self.modo_motor = "torque"
                    actualizado = True
                    telemetria_actualizada = True

            match_volt = re.search(r"^VOLT:([+-]?\d+(?:\.\d+)?)$", limpia)
            if match_volt:
                self.voltaje = float(match_volt.group(1))
                actualizado = True
                telemetria_actualizada = True

            match_curr = re.search(r"^CURR:([+-]?\d+(?:\.\d+)?)$", limpia)
            if match_curr:
                self.corriente = float(match_curr.group(1))
                self.torque = self.corriente * self.kt
                actualizado = True
                telemetria_actualizada = True

            match_torq = re.search(r"^TORQ:([+-]?\d+(?:\.\d+)?)$", limpia)
            if match_torq:
                self.torque = float(match_torq.group(1))
                actualizado = True
                telemetria_actualizada = True

            match_tobj = re.search(r"^TOBJ:([+-]?\d+(?:\.\d+)?)$", limpia)
            if match_tobj:
                self.torque_objetivo = float(match_tobj.group(1))
                if abs(self.torque_objetivo) > 1e-6:
                    self.modo_motor = "torque"
                actualizado = True
                telemetria_actualizada = True

            match_pend_tau = re.search(r"^PEND_TAU:([+-]?\d+(?:\.\d+)?)$", limpia)
            if match_pend_tau:
                self.torque_pendulo = float(match_pend_tau.group(1))
                actualizado = True

            if "[PENDULO]" in limpia:
                self.modo_motor = "pendulo"
                actualizado = True

            if "Completado en 0.0 deg" in limpia:
                self.posicion = 0.0
                self.modo_motor = "posicion"
                actualizado = True

            match_kt = re.search(r"Kt actualizado a\s*([+-]?\d+(?:\.\d+)?)", limpia)
            if match_kt:
                self.kt = float(match_kt.group(1))
                self.torque = self.corriente * self.kt
                actualizado = True
                telemetria_actualizada = True

            if "Torque objetivo fijado en" in limpia:
                self.modo_motor = "torque"
                actualizado = True
                telemetria_actualizada = True
            elif "control de torque desactivado" in limpia:
                self.torque_objetivo = 0.0
                self.potencia = 0.0
                if self.modo_motor == "torque":
                    self.modo_motor = "velocidad"
                actualizado = True
                telemetria_actualizada = True
            elif "Modo Graficas activado" in limpia:
                self.modo_motor = "graficas"
                actualizado = True
            elif "Saliendo del Modo Posicion -> Modo Velocidad" in limpia:
                self.modo_motor = "velocidad"
                self.rpm_objetivo = 0.0
                self.rpm_real = 0.0
                actualizado = True
            elif "Saliendo del Modo Graficas -> Modo Posicion" in limpia:
                self.modo_motor = "posicion"
                self.rpm_objetivo = 0.0
                self.rpm_real = 0.0
                self.potencia = 0.0
                actualizado = True
            elif "MODO_POSICION" in limpia or "Sistema listo para movimientos angulares" in limpia:
                self.modo_motor = "posicion"
                actualizado = True
            elif "CERO ABSOLUTO ESTABLECIDO" in limpia:
                self.modo_motor = "posicion"
                self.posicion = 0.0
                self.posicion_objetivo = 0.0
                self.potencia = 0.0
                actualizado = True

            match_pot = re.search(
                r"Velocidad/Potencia establecida a:\s*([+-]?\d+(?:\.\d+)?)%",
                limpia
            )
            if match_pot:
                self.potencia = float(match_pot.group(1))
                self.torque_objetivo = 0.0
                self.modo_motor = "velocidad"
                actualizado = True
                telemetria_actualizada = True

            if "Motor detenido" in limpia or "PARO DE EMERGENCIA" in limpia:
                self.potencia = 0.0
                self.torque_objetivo = 0.0
                self.rpm_objetivo = 0.0
                self.rpm_real = 0.0
                if self.modo_motor in ("torque", "pendulo"):
                    self.modo_motor = "velocidad"
                actualizado = True
                telemetria_actualizada = True

            match_pos_final = re.search(
                r"Posicion final con memoria:\s*([+-]?\d+(?:\.\d+)?)\s*grados",
                limpia
            )
            if match_pos_final:
                self.posicion = float(match_pos_final.group(1))
                self.potencia = 0.0
                self.modo_motor = "posicion"
                actualizado = True

            match_pos_live = re.search(
                r"^POS:([+-]?\d+(?:\.\d+)?)$",
                limpia
            )
            if match_pos_live:
                self.posicion = float(match_pos_live.group(1))
                self.modo_motor = "posicion"
                actualizado = True

        if actualizado:
            self.actualizar_estado()
        if telemetria_actualizada:
            self.notificar_telemetria()

    # ======================================================
    # DESCONEXION
    # ======================================================

    def desconectar(self):

        self.activo = False

        hilo_actual = self.hilo

        if hilo_actual and hilo_actual.is_alive():

            if hilo_actual != threading.current_thread():

                hilo_actual.join(timeout=1.0)

        self.hilo = None

        if self.conexion:

            try:
                self.conexion.close()

            except Exception:
                pass

            self.conexion = None

        with self.lock:

            self.rpm_objetivo = 0.0
            self.rpm_real = 0.0
            self.potencia = 0.0
            self.posicion = 0.0
            self.posicion_objetivo = 0.0
            self.voltaje = 0.0
            self.corriente = 0.0
            self.torque = 0.0
            self.torque_objetivo = 0.0
            self.torque_pendulo = 0.0

        self.mensaje("Controlador desconectado.")
        self.notificar_telemetria()

    # ======================================================
    # ESTADO
    # ======================================================

    def esta_conectado(self):

        return (
            self.conexion is not None
            and self.conexion.is_open
        )
