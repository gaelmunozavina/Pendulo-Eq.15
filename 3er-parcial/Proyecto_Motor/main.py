import sys
import time
from collections import deque

import serial.tools.list_ports
import pyqtgraph as pg

from PySide6.QtCore import Qt, QTimer, QObject, Signal
from PySide6.QtWidgets import (
    QApplication,
    QMainWindow,
    QWidget,
    QLabel,
    QPushButton,
    QComboBox,
    QSlider,
    QSpinBox,
    QDoubleSpinBox,
    QVBoxLayout,
    QHBoxLayout,
    QGridLayout,
    QGroupBox,
    QTextEdit,
    QMessageBox,
    QScrollArea,
    QSplitter,
    QSizePolicy,
)

from MotorControl import MotorControl


BAUDIOS = 115200
MAX_PUNTOS = 1200


# ==========================================================
# COMUNICACION ENTRE HILOS E INTERFAZ
# ==========================================================

class Puente(QObject):

    nuevos_datos = Signal(object)
    nuevo_mensaje = Signal(str)
    nuevo_estado = Signal(object)
    nueva_telemetria = Signal(float, float, float, float, float)


# ==========================================================
# VENTANA PRINCIPAL
# ==========================================================

class VentanaPrincipal(QMainWindow):

    def __init__(self):

        super().__init__()

        self.setWindowTitle("Control de Motor - ESP32")
        self.resize(1450, 900)
        self.setMinimumSize(650, 500)

        self.controlador = MotorControl()

        self.puente = Puente()
        self.puente.nuevos_datos.connect(self.recibir_datos)
        self.puente.nuevo_mensaje.connect(self.registrar)
        self.puente.nuevo_estado.connect(
            self.actualizar_estado_motor
        )
        self.puente.nueva_telemetria.connect(
            self.recibir_telemetria
        )

        self.controlador.on_data = self.puente.nuevos_datos.emit
        self.controlador.on_message = self.puente.nuevo_mensaje.emit
        self.controlador.on_status = self.puente.nuevo_estado.emit
        self.controlador.on_telemetry = self.puente.nueva_telemetria.emit

        self.tiempo_inicio = time.time()
        self.en_modo_graficas = False
        self.en_modo_posicion = True
        self.vista_graficas_idx = 0

        # Buffer gráfica de velocidad / perfiles
        self.datos_tiempo = deque(maxlen=MAX_PUNTOS)
        self.datos_objetivo = deque(maxlen=MAX_PUNTOS)
        self.datos_reales = deque(maxlen=MAX_PUNTOS)
        self.datos_cero = deque(maxlen=MAX_PUNTOS)
        self.datos_tope_sup = deque(maxlen=MAX_PUNTOS)
        self.datos_tope_inf = deque(maxlen=MAX_PUNTOS)

        # Buffer gráfica en tiempo real de corriente y torque
        self.tel_tiempo = deque(maxlen=MAX_PUNTOS)
        self.tel_corriente = deque(maxlen=MAX_PUNTOS)
        self.tel_torque_real = deque(maxlen=MAX_PUNTOS)
        self.tel_torque_obj = deque(maxlen=MAX_PUNTOS)
        self.tel_torque_esperado = deque(maxlen=MAX_PUNTOS)
        self.tel_torque_obtenido = deque(maxlen=MAX_PUNTOS)

        self.crear_interfaz()
        self.aplicar_estilos()
        self.actualizar_puertos()

        self.temporizador = QTimer()
        self.temporizador.timeout.connect(
            self.actualizar_graficas
        )
        self.temporizador.start(100)

    # ======================================================
    # INTERFAZ
    # ======================================================

    def crear_interfaz(self):

        central = QWidget()
        self.setCentralWidget(central)

        principal = QVBoxLayout(central)
        principal.setContentsMargins(10, 8, 10, 8)
        principal.setSpacing(8)

        # --------------------------------------------------
        # ENCABEZADO
        # --------------------------------------------------

        encabezado = QHBoxLayout()

        titulo = QLabel("CONTROL DE MOTOR")
        titulo.setObjectName("titulo")

        self.estado = QLabel("DESCONECTADO")
        self.estado.setObjectName("estado_desconectado")

        encabezado.addWidget(titulo)
        encabezado.addStretch()
        encabezado.addWidget(self.estado)

        principal.addLayout(encabezado)

        # --------------------------------------------------
        # CONEXION
        # --------------------------------------------------

        grupo_conexion = QGroupBox("CONEXIÓN DEL SISTEMA")
        conexion_layout = QHBoxLayout()

        self.combo_puertos = QComboBox()
        self.combo_puertos.setMinimumWidth(120)

        self.boton_actualizar = QPushButton(
            "Actualizar puertos"
        )
        self.boton_actualizar.clicked.connect(
            self.actualizar_puertos
        )

        self.boton_conectar = QPushButton("Conectar")
        self.boton_conectar.clicked.connect(self.conectar)

        self.boton_desconectar = QPushButton("Desconectar")
        self.boton_desconectar.clicked.connect(
            self.desconectar
        )
        self.boton_desconectar.setEnabled(False)

        conexion_layout.addWidget(QLabel("Puerto COM:"))
        conexion_layout.addWidget(self.combo_puertos, 2)
        conexion_layout.addWidget(self.boton_actualizar)
        conexion_layout.addWidget(self.boton_conectar)
        conexion_layout.addWidget(self.boton_desconectar)

        grupo_conexion.setLayout(conexion_layout)
        principal.addWidget(grupo_conexion)

        # --------------------------------------------------
        # PANEL IZQUIERDO: CONTROLES
        # --------------------------------------------------

        panel_controles = QWidget()
        panel_controles.setMinimumWidth(260)

        controles_layout = QVBoxLayout(panel_controles)
        controles_layout.setContentsMargins(4, 4, 4, 4)
        controles_layout.setSpacing(10)

        # CONTROL DE VELOCIDAD

        grupo_velocidad = QGroupBox("CONTROL DE VELOCIDAD")
        velocidad_layout = QVBoxLayout()

        velocidad_layout.addWidget(
            QLabel("Potencia del motor (%)")
        )

        self.valor_potencia = QLabel("0 %")
        self.valor_potencia.setAlignment(
            Qt.AlignmentFlag.AlignCenter
        )
        self.valor_potencia.setObjectName("valor_grande")

        self.slider_potencia = QSlider(
            Qt.Orientation.Horizontal
        )
        self.slider_potencia.setRange(-100, 100)
        self.slider_potencia.setValue(0)

        self.slider_potencia.valueChanged.connect(
            self.actualizar_valor_potencia
        )

        velocidad_layout.addWidget(self.valor_potencia)
        velocidad_layout.addWidget(self.slider_potencia)

        botones_velocidad = QHBoxLayout()

        self.boton_aplicar = QPushButton("Aplicar potencia")
        self.boton_aplicar.clicked.connect(
            self.aplicar_potencia
        )

        self.boton_parar = QPushButton("DETENER")
        self.boton_parar.setObjectName("boton_parar")
        self.boton_parar.clicked.connect(self.detener_motor)

        botones_velocidad.addWidget(self.boton_aplicar)
        botones_velocidad.addWidget(self.boton_parar)

        velocidad_layout.addLayout(botones_velocidad)
        grupo_velocidad.setLayout(velocidad_layout)

        controles_layout.addWidget(grupo_velocidad)

        # CONTROL DE POSICION

        grupo_posicion = QGroupBox("CONTROL DE POSICIÓN")
        posicion_layout = QVBoxLayout()

        posicion_layout.addWidget(
            QLabel("Ángulo objetivo (grados)")
        )

        self.angulo = QSpinBox()
        self.angulo.setRange(-3600, 3600)
        self.angulo.setValue(90)
        self.angulo.setSuffix(" °")
        self.angulo.setMinimumHeight(34)

        self.boton_posicion = QPushButton("Ir a posición")
        self.boton_posicion.clicked.connect(
            self.ir_a_posicion
        )

        self.boton_homing = QPushButton(
            "Buscar cero (Homing)"
        )
        self.boton_homing.clicked.connect(self.homing)

        self.boton_pendulo = QPushButton(
            "Modo péndulo (180° → 0°)"
        )
        self.boton_pendulo.clicked.connect(
            self.ejecutar_modo_pendulo
        )

        posicion_layout.addWidget(self.angulo)
        posicion_layout.addWidget(self.boton_posicion)
        posicion_layout.addWidget(self.boton_homing)
        posicion_layout.addWidget(self.boton_pendulo)

        grupo_posicion.setLayout(posicion_layout)
        controles_layout.addWidget(grupo_posicion)

        # CALIBRACION Y CONTROL DE TORQUE (PI)

        grupo_torque = QGroupBox("CALIBRACIÓN Y TORQUE (PI)")
        torque_layout = QVBoxLayout()
        torque_layout.setSpacing(6)

        torque_layout.addWidget(QLabel("Constante Kt (N·m/A)"))
        self.spin_kt = QDoubleSpinBox()
        self.spin_kt.setDecimals(5)
        self.spin_kt.setRange(0.00010, 5.00000)
        self.spin_kt.setSingleStep(0.00500)
        self.spin_kt.setValue(self.controlador.kt)
        self.spin_kt.setSuffix(" N·m/A")
        self.spin_kt.setMinimumHeight(34)
        self.spin_kt.setSizePolicy(
            QSizePolicy.Policy.Expanding,
            QSizePolicy.Policy.Fixed
        )

        self.boton_aplicar_kt = QPushButton("Aplicar Kt")
        self.boton_aplicar_kt.clicked.connect(self.aplicar_kt)

        torque_layout.addWidget(self.spin_kt)
        torque_layout.addWidget(self.boton_aplicar_kt)

        lbl_torque_obj = QLabel("Torque objetivo (N·m)")
        lbl_torque_obj.setMinimumHeight(20)
        torque_layout.addWidget(lbl_torque_obj)

        self.spin_torque = QDoubleSpinBox()
        self.spin_torque.setDecimals(4)
        self.spin_torque.setRange(-2.0000, 2.0000)
        self.spin_torque.setSingleStep(0.0050)
        self.spin_torque.setValue(0.0200)
        self.spin_torque.setSuffix(" N·m")
        self.spin_torque.setMinimumHeight(34)
        self.spin_torque.setSizePolicy(
            QSizePolicy.Policy.Expanding,
            QSizePolicy.Policy.Fixed
        )
        torque_layout.addWidget(self.spin_torque)

        botones_torque = QHBoxLayout()
        self.boton_aplicar_torque = QPushButton("Aplicar torque")
        self.boton_aplicar_torque.clicked.connect(self.aplicar_torque)

        self.boton_detener_torque = QPushButton("Parar torque")
        self.boton_detener_torque.clicked.connect(self.detener_torque)

        botones_torque.addWidget(self.boton_aplicar_torque)
        botones_torque.addWidget(self.boton_detener_torque)

        torque_layout.addLayout(botones_torque)

        self.boton_calibrar_offset = QPushButton(
            "Calibrar offset (0 A)"
        )
        self.boton_calibrar_offset.clicked.connect(
            self.calibrar_offset
        )
        torque_layout.addWidget(self.boton_calibrar_offset)

        grupo_torque.setLayout(torque_layout)
        controles_layout.addWidget(grupo_torque)

        # PERFILES

        grupo_perfiles = QGroupBox("PERFILES DINÁMICOS")
        perfiles_layout = QVBoxLayout()

        self.combo_perfiles = QComboBox()
        self.combo_perfiles.setMinimumHeight(34)

        self.combo_perfiles.addItem("Trapecio (T)", "T")
        self.combo_perfiles.addItem("Senoide (S)", "S")
        self.combo_perfiles.addItem("Ruido blanco (R)", "R")
        self.combo_perfiles.addItem("Rampa lineal (L)", "L")
        self.combo_perfiles.addItem("Onda cuadrada (C)", "C")
        self.combo_perfiles.addItem("Exponencial (E)", "E")
        self.combo_perfiles.addItem("Diente de sierra (D)", "D")
        self.combo_perfiles.addItem("Campana de Gauss (B)", "B")

        self.boton_perfil = QPushButton("Ejecutar perfil")
        self.boton_perfil.clicked.connect(
            self.ejecutar_perfil
        )

        perfiles_layout.addWidget(self.combo_perfiles)
        perfiles_layout.addWidget(self.boton_perfil)

        grupo_perfiles.setLayout(perfiles_layout)
        controles_layout.addWidget(grupo_perfiles)

        # PARO DE EMERGENCIA

        self.boton_emergencia = QPushButton(
            "PARO DE EMERGENCIA"
        )
        self.boton_emergencia.setObjectName(
            "boton_emergencia"
        )
        self.boton_emergencia.clicked.connect(
            self.paro_emergencia
        )

        controles_layout.addWidget(self.boton_emergencia)
        controles_layout.addStretch()

        # CONTENEDOR CON DESPLAZAMIENTO

        self.scroll_controles = QScrollArea()
        self.scroll_controles.setWidgetResizable(True)
        self.scroll_controles.setWidget(panel_controles)
        self.scroll_controles.setFrameShape(
            QScrollArea.Shape.NoFrame
        )
        self.scroll_controles.setMinimumWidth(280)

        # --------------------------------------------------
        # PANEL DERECHO: GRAFICAS Y MONITOR
        # --------------------------------------------------

        panel_derecho = QWidget()
        derecho_layout = QVBoxLayout(panel_derecho)
        derecho_layout.setContentsMargins(4, 4, 4, 4)
        derecho_layout.setSpacing(6)

        barra_graficas = QHBoxLayout()
        self.boton_vista_graficas = QPushButton("Vista: Ambas gráficas")
        self.boton_vista_graficas.clicked.connect(
            self.ciclar_vista_graficas
        )

        self.boton_limpiar_graficas = QPushButton("Limpiar gráficas")
        self.boton_limpiar_graficas.clicked.connect(
            self.limpiar_graficas
        )

        barra_graficas.addStretch()
        barra_graficas.addWidget(self.boton_vista_graficas)
        barra_graficas.addWidget(self.boton_limpiar_graficas)
        derecho_layout.addLayout(barra_graficas)

        # Gráfica 1: Respuesta en RPM / Perfiles dinámicos
        grupo_grafica = QGroupBox(
            "RESPUESTA DEL MOTOR EN TIEMPO REAL (RPM)"
        )
        grafica_layout = QVBoxLayout()
        grafica_layout.setContentsMargins(6, 8, 6, 6)

        self.grafica = pg.PlotWidget()
        self.grafica.setBackground("#151a23")
        self.grafica.showGrid(
            x=True,
            y=True,
            alpha=0.25
        )
        self.grafica.setLabel(
            "left",
            "Velocidad",
            units="RPM"
        )
        self.grafica.setLabel(
            "bottom",
            "Tiempo",
            units="s"
        )
        self.grafica.enableAutoRange(axis="y", enable=True)
        self.grafica.setMouseEnabled(x=True, y=True)
        leyenda_rpm = self.grafica.addLegend(offset=(10, 5))
        leyenda_rpm.setBrush(pg.mkBrush(21, 26, 35, 200))

        self.curva_objetivo = self.grafica.plot(
            pen=pg.mkPen("#00bfff", width=2.2),
            name="RPM objetivo"
        )
        self.curva_real = self.grafica.plot(
            pen=pg.mkPen("#00ff88", width=2.2),
            name="RPM reales"
        )
        self.curva_cero = self.grafica.plot(
            pen=pg.mkPen(
                "#ffffff",
                width=1,
                style=Qt.PenStyle.DotLine
            ),
            name="Cero"
        )
        self.curva_sup = self.grafica.plot(
            pen=pg.mkPen(
                "#ff5555",
                width=1,
                style=Qt.PenStyle.DashLine
            ),
            name="Límite superior"
        )
        self.curva_inf = self.grafica.plot(
            pen=pg.mkPen(
                "#ffaa00",
                width=1,
                style=Qt.PenStyle.DashLine
            ),
            name="Límite inferior"
        )

        grafica_layout.addWidget(self.grafica)
        grupo_grafica.setLayout(grafica_layout)

        # Gráfica 2: Corriente [A] y Torque [N·m] en tiempo real
        grupo_grafica_torque = QGroupBox(
            "CORRIENTE Y TORQUE EN TIEMPO REAL"
        )
        grafica_torque_layout = QVBoxLayout()
        grafica_torque_layout.setContentsMargins(6, 8, 6, 6)

        self.grafica_torque = pg.PlotWidget()
        self.grafica_torque.setBackground("#151a23")
        self.grafica_torque.showGrid(
            x=True,
            y=True,
            alpha=0.25
        )
        self.grafica_torque.setLabel(
            "left",
            "Torque",
            units="N·m"
        )
        self.grafica_torque.setLabel(
            "bottom",
            "Tiempo",
            units="s"
        )
        self.grafica_torque.showAxis("right")
        self.grafica_torque.getAxis("right").setLabel(
            "Corriente",
            units="A"
        )
        self.grafica_torque.enableAutoRange(axis="y", enable=True)
        self.grafica_torque.setMouseEnabled(x=True, y=True)
        leyenda_tq = self.grafica_torque.addLegend(offset=(10, 5))
        leyenda_tq.setBrush(pg.mkBrush(21, 26, 35, 200))

        self.view_corriente = pg.ViewBox()
        self.view_corriente.enableAutoRange(axis=pg.ViewBox.YAxis, enable=True)
        self.grafica_torque.scene().addItem(self.view_corriente)
        self.grafica_torque.getAxis("right").linkToView(self.view_corriente)
        self.view_corriente.setXLink(self.grafica_torque)

        self.curva_torque_real = self.grafica_torque.plot(
            pen=pg.mkPen("#00ff88", width=2),
            name="Torque real (N·m)"
        )
        self.curva_torque_obj = self.grafica_torque.plot(
            pen=pg.mkPen("#00bfff", width=2, style=Qt.PenStyle.DashLine),
            name="Torque objetivo (N·m)"
        )
        self.curva_torque_esperado = self.grafica_torque.plot(
            pen=pg.mkPen("#ff66cc", width=2, style=Qt.PenStyle.DashLine),
            name="Torque esperado (N·m)"
        )
        self.curva_torque_obtenido = self.grafica_torque.plot(
            pen=pg.mkPen("#33ffcc", width=2.2),
            name="Torque obtenido (N·m)"
        )
        self.curva_corriente = pg.PlotCurveItem(
            pen=pg.mkPen("#ffaa00", width=2.2),
            name="Corriente (A)"
        )
        self.view_corriente.addItem(self.curva_corriente)
        leyenda_tq.addItem(self.curva_corriente, "Corriente (A)")

        self.grafica_torque.getViewBox().sigResized.connect(
            self._sincronizar_eje_corriente
        )

        grafica_torque_layout.addWidget(self.grafica_torque)
        grupo_grafica_torque.setLayout(grafica_torque_layout)

        splitter_graficas = QSplitter(Qt.Orientation.Vertical)
        splitter_graficas.addWidget(grupo_grafica)
        splitter_graficas.addWidget(grupo_grafica_torque)
        splitter_graficas.setSizes([280, 320])

        derecho_layout.addWidget(splitter_graficas, 5)

        # MONITOR

        grupo_monitor = QGroupBox("MONITOR DEL SISTEMA")
        monitor_layout = QVBoxLayout()

        self.monitor = QTextEdit()
        self.monitor.setReadOnly(True)
        self.monitor.setMinimumHeight(85)
        self.monitor.setMaximumHeight(150)

        monitor_layout.addWidget(self.monitor)
        grupo_monitor.setLayout(monitor_layout)

        derecho_layout.addWidget(grupo_monitor, 1)

        # --------------------------------------------------
        # DIVISOR REDIMENSIONABLE
        # --------------------------------------------------

        self.divisor = QSplitter(
            Qt.Orientation.Horizontal
        )

        self.divisor.addWidget(self.scroll_controles)
        self.divisor.addWidget(panel_derecho)

        self.divisor.setStretchFactor(0, 1)
        self.divisor.setStretchFactor(1, 3)

        self.divisor.setSizes([410, 1080])

        principal.addWidget(self.divisor, 1)

        # --------------------------------------------------
        # INDICADORES INFERIORES
        # --------------------------------------------------

        grupo_estado = QGroupBox("ESTADO DEL MOTOR")
        estado_layout = QGridLayout()

        self.indicador_modo = QLabel("Modo: --")
        self.indicador_objetivo = QLabel("RPM objetivo: 0.0")
        self.indicador_real = QLabel("RPM reales: 0.0")
        self.indicador_potencia = QLabel("Potencia: 0.0 %")
        self.indicador_posicion = QLabel("Posición: 0.0 °")
        self.indicador_voltaje = QLabel("Voltaje: 0.000 V")
        self.indicador_corriente = QLabel("Corriente: 0.000 A")
        self.indicador_torque = QLabel("Torque: 0.0000 N·m")
        self.indicador_torque_obj = QLabel("Torque obj.: 0.0000 N·m")
        self.indicador_torque_pendulo = QLabel("Torque péndulo: 0.0000 N·m")

        self.indicadores = [
            self.indicador_modo,
            self.indicador_objetivo,
            self.indicador_real,
            self.indicador_potencia,
            self.indicador_posicion,
            self.indicador_voltaje,
            self.indicador_corriente,
            self.indicador_torque,
            self.indicador_torque_obj,
            self.indicador_torque_pendulo,
        ]

        for indicador in self.indicadores:
            indicador.setObjectName("indicador")
            indicador.setWordWrap(True)
            indicador.setMinimumWidth(100)
            indicador.setSizePolicy(
                QSizePolicy.Policy.Expanding,
                QSizePolicy.Policy.Preferred
            )

        estado_layout.addWidget(self.indicador_modo, 0, 0)
        estado_layout.addWidget(self.indicador_objetivo, 0, 1)
        estado_layout.addWidget(self.indicador_real, 0, 2)
        estado_layout.addWidget(self.indicador_potencia, 0, 3)
        estado_layout.addWidget(self.indicador_posicion, 0, 4)
        estado_layout.addWidget(self.indicador_voltaje, 1, 0)
        estado_layout.addWidget(self.indicador_corriente, 1, 1)
        estado_layout.addWidget(self.indicador_torque, 1, 2)
        estado_layout.addWidget(self.indicador_torque_obj, 1, 3)
        estado_layout.addWidget(self.indicador_torque_pendulo, 1, 4)

        grupo_estado.setLayout(estado_layout)
        principal.addWidget(grupo_estado)

    def _sincronizar_eje_corriente(self):
        if not hasattr(self, "view_corriente"):
            return
        vb_principal = self.grafica_torque.getViewBox()
        self.view_corriente.setGeometry(
            vb_principal.sceneBoundingRect()
        )
        self.view_corriente.linkedViewChanged(
            vb_principal,
            self.view_corriente.XAxis
        )

    def ciclar_vista_graficas(self):
        self.vista_graficas_idx = (self.vista_graficas_idx + 1) % 3
        grupo_rpm = self.grafica.parentWidget()
        grupo_tq = self.grafica_torque.parentWidget()

        if self.vista_graficas_idx == 0:
            grupo_rpm.setVisible(True)
            grupo_tq.setVisible(True)
            self.boton_vista_graficas.setText("Vista: Ambas gráficas")
        elif self.vista_graficas_idx == 1:
            grupo_rpm.setVisible(True)
            grupo_tq.setVisible(False)
            self.boton_vista_graficas.setText("Vista: Solo RPM")
        else:
            grupo_rpm.setVisible(False)
            grupo_tq.setVisible(True)
            self.boton_vista_graficas.setText("Vista: Solo Torque/Corriente")

        QTimer.singleShot(30, self._sincronizar_eje_corriente)

    def limpiar_graficas(self):
        self.datos_tiempo.clear()
        self.datos_objetivo.clear()
        self.datos_reales.clear()
        self.datos_cero.clear()
        self.datos_tope_sup.clear()
        self.datos_tope_inf.clear()

        self.tel_tiempo.clear()
        self.tel_corriente.clear()
        self.tel_torque_real.clear()
        self.tel_torque_obj.clear()
        self.tel_torque_esperado.clear()
        self.tel_torque_obtenido.clear()

        self.curva_objetivo.setData([], [])
        self.curva_real.setData([], [])
        self.curva_cero.setData([], [])
        self.curva_sup.setData([], [])
        self.curva_inf.setData([], [])

        self.curva_torque_real.setData([], [])
        self.curva_torque_obj.setData([], [])
        self.curva_torque_esperado.setData([], [])
        self.curva_torque_obtenido.setData([], [])
        self.curva_corriente.setData([], [])

    # ======================================================
    # AJUSTE AUTOMATICO SEGUN TAMAÑO DE PANTALLA
    # ======================================================

    def resizeEvent(self, evento):

        super().resizeEvent(evento)

        ancho = self.width()

        if ancho < 1000:

            self.divisor.setOrientation(
                Qt.Orientation.Vertical
            )

            self.divisor.setSizes([380, 600])

        else:

            self.divisor.setOrientation(
                Qt.Orientation.Horizontal
            )

            if ancho < 1250:
                self.divisor.setSizes([340, ancho - 370])
            else:
                self.divisor.setSizes([410, ancho - 440])

        self._sincronizar_eje_corriente()

    # ======================================================
    # ESTILOS
    # ======================================================

    def aplicar_estilos(self):

        self.setStyleSheet("""
            QMainWindow {
                background-color: #10141c;
            }

            QWidget {
                color: #e6eaf0;
                font-size: 13px;
            }

            QLabel#titulo {
                font-size: 25px;
                font-weight: bold;
                color: #00bfff;
                padding: 8px;
            }

            QLabel#valor_grande {
                font-size: 28px;
                font-weight: bold;
                color: #00ff88;
                padding: 8px;
            }

            QLabel#estado_desconectado {
                color: #ff5555;
                font-weight: bold;
                padding: 8px;
            }

            QLabel#indicador {
                color: #00d5ff;
                font-weight: bold;
                padding: 7px;
            }

            QGroupBox {
                border: 1px solid #394354;
                border-radius: 8px;
                margin-top: 12px;
                padding: 10px;
                font-weight: bold;
                color: #00bfff;
            }

            QGroupBox::title {
                subcontrol-origin: margin;
                left: 12px;
                padding: 0 5px;
            }

            QPushButton {
                background-color: #263449;
                border: 1px solid #40536c;
                border-radius: 6px;
                padding: 9px;
                color: white;
                font-weight: bold;
            }

            QPushButton:hover {
                background-color: #345273;
            }

            QPushButton:disabled {
                background-color: #202630;
                color: #737d8c;
            }

            QPushButton#boton_parar {
                background-color: #a83232;
            }

            QPushButton#boton_emergencia {
                background-color: #e02020;
                color: white;
                font-size: 15px;
                padding: 14px;
            }

            QComboBox, QSpinBox, QDoubleSpinBox {
                background-color: #202938;
                border: 1px solid #40536c;
                border-radius: 5px;
                padding: 7px;
                min-height: 20px;
            }

            QSlider::groove:horizontal {
                background: #394354;
                height: 7px;
                border-radius: 3px;
            }

            QSlider::handle:horizontal {
                background: #00bfff;
                width: 18px;
                margin: -6px 0;
                border-radius: 9px;
            }

            QTextEdit {
                background-color: #151a23;
                border: 1px solid #394354;
                border-radius: 5px;
                color: #00ff88;
                font-family: Consolas;
            }

            QScrollArea {
                border: none;
                background-color: transparent;
            }

            QScrollBar:vertical {
                background: #151a23;
                width: 10px;
                margin: 0;
            }

            QScrollBar::handle:vertical {
                background: #40536c;
                border-radius: 4px;
                min-height: 25px;
            }

            QScrollBar::add-line:vertical,
            QScrollBar::sub-line:vertical {
                height: 0;
            }
        """)

    # ======================================================
    # PUERTOS SERIALES
    # ======================================================

    def actualizar_puertos(self):

        self.combo_puertos.clear()

        puertos = serial.tools.list_ports.comports()

        for puerto in puertos:

            self.combo_puertos.addItem(
                f"{puerto.device} - {puerto.description}",
                puerto.device
            )

    # ======================================================
    # CONEXION
    # ======================================================

    def conectar(self):

        seleccion = self.combo_puertos.currentData()

        if seleccion:

            conectado = self.controlador.conectar_serial(
                seleccion,
                BAUDIOS
            )

            if not conectado:

                QMessageBox.critical(
                    self,
                    "Error de conexión",
                    "No fue posible conectar con el ESP32."
                )

                return

            self.en_modo_graficas = False
            self.en_modo_posicion = True
            self.tiempo_inicio = time.time()
            self.limpiar_graficas()

            self.estado.setText(
                f"ESP32 CONECTADO: {seleccion}"
            )

            self.estado.setStyleSheet(
                "color: #00ff88; font-weight: bold;"
            )

        else:

            QMessageBox.warning(
                self,
                "Conexión",
                "Selecciona un puerto COM disponible."
            )
            return

        self.boton_conectar.setEnabled(False)
        self.boton_desconectar.setEnabled(True)
        self.combo_puertos.setEnabled(False)

    def desconectar(self):

        self.controlador.desconectar()
        self.en_modo_graficas = False
        self.en_modo_posicion = True

        self.estado.setText("DESCONECTADO")
        self.estado.setStyleSheet(
            "color: #ff5555; font-weight: bold;"
        )

        self.boton_conectar.setEnabled(True)
        self.boton_desconectar.setEnabled(False)
        self.combo_puertos.setEnabled(True)

        self.estado_motor_limpio()

    def estado_motor_limpio(self):

        self.indicador_modo.setText("Modo: --")
        self.indicador_objetivo.setText("RPM objetivo: 0.0")
        self.indicador_real.setText("RPM reales: 0.0")
        self.indicador_potencia.setText("Potencia: 0.0 %")
        self.indicador_posicion.setText("Posición: 0.0 °")
        self.indicador_voltaje.setText("Voltaje: 0.000 V")
        self.indicador_corriente.setText("Corriente: 0.000 A")
        self.indicador_torque.setText("Torque: 0.0000 N·m")
        self.indicador_torque_obj.setText("Torque obj.: 0.0000 N·m")
        self.indicador_torque_pendulo.setText("Torque péndulo: 0.0000 N·m")

    def closeEvent(self, evento):

        self.controlador.desconectar()
        evento.accept()

    # ======================================================
    # PREPARAR MODO VELOCIDAD EN EL ESP32
    # ======================================================

    def preparar_modo_velocidad(self, comando_final, texto_monitor=None):

        self.en_modo_graficas = False

        if self.en_modo_posicion:
            self.en_modo_posicion = False
            if not self.controlador.enviar_comando("Q"):
                return
            QTimer.singleShot(
                150,
                lambda: self.controlador.enviar_comando(
                    comando_final,
                    texto_monitor=texto_monitor
                )
            )
        else:
            self.controlador.enviar_comando(
                comando_final,
                texto_monitor=texto_monitor
            )

    # ======================================================
    # CONTROL DE VELOCIDAD
    # ======================================================

    def actualizar_valor_potencia(self, valor):

        self.valor_potencia.setText(f"{valor} %")

    def aplicar_potencia(self):

        potencia = self.slider_potencia.value()
        potencia_esp32 = -potencia

        self.preparar_modo_velocidad(
            str(potencia_esp32),
            texto_monitor=str(abs(potencia))
        )

    def detener_motor(self):

        self.slider_potencia.setValue(0)
        self.preparar_modo_velocidad("P")

    # ======================================================
    # CONTROL DE POSICION Y MODO PENDULO
    # ======================================================

    def ir_a_posicion(self):

        angulo = self.angulo.value()

        if self.en_modo_graficas:
            self.en_modo_graficas = False
            self.en_modo_posicion = True
            if self.controlador.enviar_comando("Q"):
                QTimer.singleShot(
                    250,
                    lambda: self.controlador.enviar_comando(str(angulo))
                )
        elif not self.en_modo_posicion:
            self.en_modo_posicion = True
            if self.controlador.enviar_comando("G"):
                QTimer.singleShot(
                    250,
                    lambda: self.controlador.enviar_comando(str(angulo))
                )
        else:
            self.controlador.enviar_comando(str(angulo))

    def homing(self):

        self.en_modo_graficas = False
        self.en_modo_posicion = True

        if self.controlador.enviar_comando("G"):

            QTimer.singleShot(
                400,
                lambda: self.controlador.enviar_comando("C")
            )

    def ejecutar_modo_pendulo(self):

        self.en_modo_graficas = False
        self.en_modo_posicion = True
        self.controlador.iniciar_modo_pendulo()

    # ======================================================
    # CALIBRACION Y CONTROL DE TORQUE (PI)
    # ======================================================

    def calibrar_offset(self):
        self.controlador.calibrar_offset()

    def aplicar_kt(self):
        self.controlador.establecer_kt(self.spin_kt.value())

    def aplicar_torque(self):
        t_val = self.spin_torque.value()
        self.en_modo_graficas = False
        if self.en_modo_posicion:
            self.en_modo_posicion = False
            if self.controlador.enviar_comando("Q"):
                QTimer.singleShot(
                    150,
                    lambda: self.controlador.establecer_torque_objetivo(t_val)
                )
        else:
            self.controlador.establecer_torque_objetivo(t_val)

    def detener_torque(self):
        self.spin_torque.setValue(0.0)
        self.controlador.detener_torque()

    # ======================================================
    # PERFILES
    # ======================================================

    def ejecutar_perfil(self):

        perfil = self.combo_perfiles.currentData()

        if not self.en_modo_graficas:
            if self.controlador.enviar_comando("L"):
                self.en_modo_graficas = True
                self.en_modo_posicion = False
                QTimer.singleShot(
                    400,
                    lambda: self.controlador.enviar_comando(perfil)
                )
        else:
            self.controlador.enviar_comando(perfil)

    # ======================================================
    # PARO DE EMERGENCIA
    # ======================================================

    def paro_emergencia(self):

        self.slider_potencia.setValue(0)
        self.spin_torque.setValue(0.0)
        self.controlador.enviar_comando("X")

        self.registrar(
            "PARO DE EMERGENCIA SOLICITADO."
        )

    # ======================================================
    # RECEPCION DE DATOS
    # ======================================================

    def recibir_datos(self, valores):

        if len(valores) != 5:
            return

        tiempo = time.time() - self.tiempo_inicio

        self.datos_tiempo.append(tiempo)
        self.datos_objetivo.append(valores[0])
        self.datos_reales.append(valores[1])
        self.datos_cero.append(valores[2])
        self.datos_tope_sup.append(valores[3])
        self.datos_tope_inf.append(valores[4])

    def recibir_telemetria(self, _voltaje, corriente, torque, torque_obj, _kt):

        tiempo = time.time() - self.tiempo_inicio
        self.tel_tiempo.append(tiempo)
        self.tel_corriente.append(corriente)
        self.tel_torque_real.append(torque)
        self.tel_torque_obj.append(torque_obj)
        self.tel_torque_esperado.append(torque_obj)
        self.tel_torque_obtenido.append(torque)

    # ======================================================
    # ACTUALIZACION DE GRAFICAS
    # ======================================================

    def actualizar_graficas(self):

        if self.datos_tiempo:
            tiempo_rpm = list(self.datos_tiempo)

            self.curva_objetivo.setData(
                tiempo_rpm,
                list(self.datos_objetivo)
            )
            self.curva_real.setData(
                tiempo_rpm,
                list(self.datos_reales)
            )
            self.curva_cero.setData(
                tiempo_rpm,
                list(self.datos_cero)
            )
            self.curva_sup.setData(
                tiempo_rpm,
                list(self.datos_tope_sup)
            )
            self.curva_inf.setData(
                tiempo_rpm,
                list(self.datos_tope_inf)
            )
            self.grafica.setXRange(
                max(0.0, tiempo_rpm[-1] - 25.0),
                max(25.0, tiempo_rpm[-1]),
                padding=0.02
            )

        if self.tel_tiempo:
            tiempo_tel = list(self.tel_tiempo)

            self.curva_torque_real.setData(
                tiempo_tel,
                list(self.tel_torque_real)
            )
            self.curva_torque_obj.setData(
                tiempo_tel,
                list(self.tel_torque_obj)
            )
            self.curva_torque_esperado.setData(
                tiempo_tel,
                list(self.tel_torque_esperado)
            )
            self.curva_torque_obtenido.setData(
                tiempo_tel,
                list(self.tel_torque_obtenido)
            )
            self.curva_corriente.setData(
                tiempo_tel,
                list(self.tel_corriente)
            )
            self._sincronizar_eje_corriente()
            self.grafica_torque.setXRange(
                max(0.0, tiempo_tel[-1] - 25.0),
                max(25.0, tiempo_tel[-1]),
                padding=0.02
            )

    # ======================================================
    # ESTADO DEL MOTOR
    # ======================================================

    def actualizar_estado_motor(self, datos):

        rpm_objetivo = datos.get("rpm_objetivo", 0)
        rpm_real = datos.get("rpm_real", 0)
        potencia = datos.get("potencia", 0)
        posicion = datos.get("posicion", 0)
        voltaje = datos.get("voltaje", 0)
        corriente = datos.get("corriente", 0)
        torque = datos.get("torque", 0)
        torque_obj = datos.get("torque_objetivo", 0)
        torque_pendulo = datos.get("torque_pendulo", 0.0)
        modo = datos.get("modo", "desconocido")

        self.indicador_modo.setText(
            f"Modo: {modo.upper()}"
        )

        self.indicador_objetivo.setText(
            f"RPM objetivo: {rpm_objetivo:.1f}"
        )

        self.indicador_real.setText(
            f"RPM reales: {rpm_real:.1f}"
        )

        self.indicador_potencia.setText(
            f"Potencia: {potencia:.1f} %"
        )

        self.indicador_posicion.setText(
            f"Posición: {posicion:.1f} °"
        )

        self.indicador_voltaje.setText(
            f"Voltaje: {voltaje:.3f} V"
        )

        self.indicador_corriente.setText(
            f"Corriente: {corriente:.3f} A"
        )

        self.indicador_torque.setText(
            f"Torque: {torque:.4f} N·m"
        )

        self.indicador_torque_obj.setText(
            f"Torque obj.: {torque_obj:.4f} N·m"
        )

        self.indicador_torque_pendulo.setText(
            f"Torque péndulo: {torque_pendulo:.4f} N·m"
        )

    # ======================================================
    # MONITOR
    # ======================================================

    def registrar(self, mensaje):

        hora = time.strftime("%H:%M:%S")

        self.monitor.append(
            f"[{hora}] {mensaje}"
        )


# ==========================================================
# INICIO DE LA APLICACION
# ==========================================================

if __name__ == "__main__":

    aplicacion = QApplication(sys.argv)

    pg.setConfigOptions(antialias=True)

    ventana = VentanaPrincipal()
    ventana.show()

    sys.exit(aplicacion.exec())
