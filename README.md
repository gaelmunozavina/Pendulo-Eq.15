# Sistema de Control de Motor con ESP32

Proyecto dividido en el firmware para **ESP32** (MicroPython) y una interfaz de escritorio en **Python (PySide6 + pyqtgraph)** para el control de velocidad, control angular multivuelta con homing por sensor infrarrojo y ejecución/visualización de perfiles dinámicos.

---

## Estructura del proyecto

* `Sistema_Control_Motor/`
  * `.vscode/` (`extensions.json`, `settings.json`)
  * `Firmware_ESP32/`
    * `main.py`: Firmware en MicroPython para lectura de encoder en cuadratura (doble flanco), sensor IR, ADC de voltaje, control de posición, control PI de velocidad y perfiles dinámicos.
    * `.micropico`
  * `Proyecto_Motor/`
    * `main.py`: Interfaz gráfica en PySide6 con gráficos en tiempo real (`pyqtgraph`), controles de velocidad/posición/perfiles, monitor serial e indicadores de estado.
    * `MotorControl.py`: Gestión de conexión serial (`pyserial`), hilo de lectura en segundo plano, envío de comandos y callbacks hacia la interfaz.
    * `GraficasPerfiles.py`: Definición y cálculo de perfiles de velocidad (`T`, `S`, `R`, `L`, `C`, `E`, `D`, `B`) y límites de referencia.
    * `Control_PID.code-workspace`
  * `Proyecto_Motor.code-workspace`
  * `.micropico`
```[cite: 1, 2]

---

## Hardware y pines (`Firmware_ESP32/main.py`)

* **Control de motor (PWM y dirección):**
  * `PIN_ENA = 4` (`PWM` a `20000 Hz`)
  * `PIN_IN1 = 16`
  * `PIN_IN2 = 17`
* **Encoder:**
  * `PIN_ENC_A = 33`
  * `PIN_ENC_B = 25`
  * Resolución configurada: `PULSOS_VUELTA_POS = 778.0`
* **Sensores:**
  * `PIN_SENSOR = 18` (sensor infrarrojo con `PULL_UP` para rutina de *homing* / cero absoluto)
  * `PIN_VOLTAJE = 32` (`ADC` con atenuación `ATTN_11DB`)

---

## Modos y comandos seriales (115200 baudios)

El firmware inicia buscando el cero absoluto mediante el sensor IR (`buscar_y_fijar_cero()`) y entra en `MODO_POSICION` si tiene éxito (o `MODO_VELOCIDAD` en caso contrario).

* **Comandos globales:**
  * `X`: Paro de emergencia (detiene el motor).
  * `E`: Prueba manual de encoder (fuera de `MODO_GRAFICAS`).
* **`MODO_POSICION`:**
  * `<número>` (ej. `90`, `180`, `360`, `-90`): Mueve el motor a la posición angular indicada con control multivuelta, detección de atasco y autocorrección de polaridad del encoder.
  * `C`, `CERO` o `G`: Ejecuta nuevamente la búsqueda de cero (*homing*).
  * `L`: Cambia a `MODO_GRAFICAS`.
  * `Q` o `SALIR`: Cambia a `MODO_VELOCIDAD`.
* **`MODO_VELOCIDAD`:**
  * `<número>` o `V<número>`: Establece potencia/velocidad (limitada entre `-100.0` y `100.0`).
  * `P` o `V`: Detiene el motor (potencia `0.0%`).
  * `G`, `C` o `CERO`: Ejecuta *homing* y pasa a `MODO_POSICION`.
  * `L`: Cambia a `MODO_GRAFICAS`.
* **`MODO_GRAFICAS`:**
  * Ejecuta el perfil correspondiente al enviar su clave (`T`, `S`, `R`, `L`, `C`, `E`, `D`, `B`) y transmite líneas CSV con el formato:
    `RPM_Objetivo,RPM_Reales,Cero,TopeSup,TopeInf`
  * `Q` o `SALIR`: Regresa a `MODO_POSICION`.

---

## Perfiles dinámicos disponibles

* `T`: Trapecio
* `S`: Senoide
* `R`: Ruido blanco
* `L`: Rampa lineal
* `C`: Onda cuadrada
* `E`: Exponencial
* `D`: Diente de sierra
* `B`: Campana de Gauss

---

## Requisitos (interfaz PC)

* Python 3.x
* `PySide6`
* `pyqtgraph`
* `pyserial`
