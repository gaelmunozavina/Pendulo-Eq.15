# Péndulo — Sistema de Control de Motor DC con ESP32
Eq. 15
Daniela Carbajal Sotomayor 23310304
Jesus Gael Muñoz Aviña 23110193

Sistema de control para un motor DC con encoder en cuadratura, basado en un ESP32 (MicroPython) y una interfaz de escritorio en Python (PySide6 + pyqtgraph).

## Características

- **Control de velocidad** en lazo abierto (potencia de −100 % a +100 %).
- **Control de posición angular multivuelta** (±3600°) con *homing* mediante sensor infrarrojo (cero absoluto).
- **Perfiles dinámicos de velocidad** (8 tipos) con control **PI + prealimentación**, graficados en tiempo real (RPM objetivo vs. reales).
- **Seguridad:** paro de emergencia, detección de atasco, autocorrección de polaridad y *timeouts*.

---

## Contenido

- [Estructura del repositorio](#estructura-del-repositorio)
- [Hardware y conexiones](#hardware-y-conexiones)
- [Instalación y puesta en marcha](#instalación-y-puesta-en-marcha)
- [Uso de la interfaz](#uso-de-la-interfaz)
- [Protocolo serial](#protocolo-serial-115200-baudios)
- [Perfiles dinámicos](#perfiles-dinámicos)
- [Explicación del control](#explicación-del-control)
- [Calibración: constante de torque (Kt)](#calibración-constante-de-torque-kt)
- [Seguridad y manejo de fallos](#seguridad-y-manejo-de-fallos)
- [Solución de problemas](#solución-de-problemas)
- [Estado del proyecto y notas](#estado-del-proyecto-y-notas)
- [Autores y licencia](#autores-y-licencia)

---

## Estructura del repositorio

```
Pendulo-Eq.15/
├── 2do-parcial/
│   ├── Firmware_ESP32/
│   │   └── main.py                  # Firmware MicroPython (ESP32)
│   ├── Proyecto_Motor/
│   │   ├── main.py                  # Interfaz gráfica (PySide6 + pyqtgraph)
│   │   ├── MotorControl.py          # Comunicación serial y hilo de lectura
│   │   ├── GraficasPerfiles.py      # Definición de perfiles (lado PC, sin uso actual)
│   │   └── Control_PID.code-workspace
│   ├── Proyecto_Motor.code-workspace
│   └── .micropico
├── 3er-parcial/
│   └── Proyecto_Motor.code-workspace
└── README.md
```

| Archivo | Descripción |
|---|---|
| `Firmware_ESP32/main.py` | Encoder por interrupción (doble flanco), sensor IR, ADC de voltaje, *homing*, control de posición, PI de velocidad y generación de perfiles. |
| `Proyecto_Motor/main.py` | Ventana principal: conexión, controles de velocidad/posición/perfiles, gráfica en tiempo real, monitor serial e indicadores de estado. |
| `Proyecto_Motor/MotorControl.py` | Clase `MotorControl`: abre el puerto serial, lee en un hilo, envía comandos y notifica a la interfaz mediante *callbacks*. |
| `Proyecto_Motor/GraficasPerfiles.py` | Clase `GraficasPerfiles` con la definición matemática de los 8 perfiles y sus límites de referencia. |

---

## Hardware y conexiones

### Lista de materiales

| Componente | Modelo / especificación |
|---|---|
| Microcontrolador | ESP32 |
| Driver del motor | Puente H (L298N o similar) |
| Motor | DC con encoder en cuadratura <!-- completar modelo y voltaje --> |
| Sensor de cero | Sensor infrarrojo (salida digital) |
| Lectura de voltaje | Divisor resistivo <!-- completar valores --> |

### Pines

| Función | Pin ESP32 | Detalle |
|---|---|---|
| Enable del puente H (PWM) | `GPIO 4` | PWM a 20 kHz |
| Dirección IN1 | `GPIO 16` | Salida digital |
| Dirección IN2 | `GPIO 17` | Salida digital |
| Encoder canal A | `GPIO 33` | Interrupción en ambos flancos, `PULL_UP` |
| Encoder canal B | `GPIO 25` | `PULL_UP` |
| Sensor infrarrojo (homing) | `GPIO 18` | `PULL_UP`, detecta en nivel bajo |
| Lectura de voltaje | `GPIO 32` | ADC con atenuación `ATTN_11DB` (≈ 0–3.1 V) |

### Diagrama de bloques

```
                      ┌──────────────────────────────┐
   USB (serial)       │            ESP32             │
 PC ◄────────────────►│                              │
 (interfaz PySide6)   │  GPIO 4  (PWM 20 kHz) ───────┼──► ENA ┐
                      │  GPIO 16 ────────────────────┼──► IN1 ├─ Puente H ──► Motor DC
                      │  GPIO 17 ────────────────────┼──► IN2 ┘  (L298N o similar)   │
                      │                              │                               │ (eje)
                      │  GPIO 33 ◄── Canal A ────────┼───┐                           │
                      │  GPIO 25 ◄── Canal B ────────┼───┼── Encoder en cuadratura ◄─┤
                      │                              │   │                           │
                      │  GPIO 18 ◄── Salida IR ──────┼───┼── Sensor infrarrojo ◄─────┘ (marca de cero)
                      │  GPIO 32 ◄── Divisor de V ───┼───┘   (lectura de voltaje)
                      │  GND ────────────────────────┼──── GND común
                      └──────────────────────────────┘
        Fuente del motor ──► Alimentación del puente H (+V motor y GND)
```

| Señal | Destino | Observaciones |
|---|---|---|
| ENA | Enable del puente H | Duty de 0 a 65535. |
| IN1 / IN2 | Dirección | `1/0` un sentido, `0/1` el contrario, `0/0` motor libre. |
| Encoder A / B | Canales del encoder | A genera la interrupción; B define el sentido. |
| Sensor IR | Salida digital | "Detectado" = nivel bajo (0). |
| Voltaje | Divisor resistivo | **No conectar la fuente del motor directo al pin.** |
| GND | Tierra común | Compartida entre ESP32, puente H, encoder y sensor. |

> ⚠️ **Importante:** los pines del ESP32 trabajan a 3.3 V. Alimenta el encoder y el sensor IR de forma compatible (o usa adaptación de nivel) y verifica el divisor de voltaje antes de conectar la fuente del motor.

### Parámetros del sistema

| Parámetro | Valor | Dónde |
|---|---|---|
| Resolución del encoder | `PULSOS_VUELTA_POS = 778` pulsos/vuelta (doble flanco) | Firmware |
| Tolerancia de posición | ±1.5° | Firmware |
| PWM mínimo útil (zona muerta) | 44 % | Firmware |
| Kp / Ki (velocidad) | 0.35 / 0.45 | Firmware |
| Límite integral (anti-windup) | ±35 % | Firmware |
| Prealimentación | 65 % a 150 RPM | Firmware |

---

## Instalación y puesta en marcha

### 1. Firmware (ESP32)

1. Instala MicroPython en la ESP32.
2. Carga `2do-parcial/Firmware_ESP32/main.py` en la placa (MicroPico, Thonny o `mpremote`).
3. Al encender o reiniciar, el firmware ejecuta el *homing* y entra en `MODO_POSICION`.

```bash
mpremote connect <PUERTO> cp 2do-parcial/Firmware_ESP32/main.py :main.py
```

### 2. Interfaz en PC

Requisitos: **Python 3.x**.

```bash
git clone https://github.com/gaelmunozavina/Pendulo-Eq.15.git
cd Pendulo-Eq.15/2do-parcial/Proyecto_Motor
pip install PySide6 pyqtgraph pyserial
python main.py
```



## Uso de la interfaz

1. **Conexión:** selecciona el puerto COM, pulsa *Actualizar* si no aparece y luego *Conectar*.
2. **Control de velocidad:** ajusta el *slider* (−100 % a 100 %) y pulsa *Aplicar potencia*. *DETENER* manda la potencia a 0.
3. **Control de posición:** define el ángulo objetivo (−3600° a 3600°) y pulsa *Ir a posición*. *Buscar cero (Homing)* repite la búsqueda de la marca de referencia.
4. **Perfiles dinámicos:** elige un perfil y pulsa *Ejecutar perfil*. La interfaz envía `L` para entrar al modo gráficas y después la clave del perfil.
5. **Paro de emergencia:** envía `X` y detiene el motor en cualquier modo.
6. **Monitoreo:** gráfica en tiempo real (RPM objetivo vs. reales), monitor serial (`TX:` / `RX:`) y panel de estado (modo, RPM, potencia, posición).

---

## Protocolo serial (115200 baudios)

Los comandos son texto terminado en salto de línea; el firmware los convierte a mayúsculas.

**Globales**

| Comando | Acción |
|---|---|
| `X` | Paro de emergencia. |
| `E` | Prueba manual del encoder (4 s, fuera de `MODO_GRAFICAS`). |

**`MODO_POSICION`**

| Comando | Acción |
|---|---|
| `<número>` (ej. `90`, `-90`, `720`) | Mueve al ángulo absoluto indicado (multivuelta). Acepta nuevo objetivo en movimiento. |
| `C`, `CERO` o `G` | Repite el *homing*. |
| `L` | Cambia a `MODO_GRAFICAS`. |
| `Q` o `SALIR` | Cambia a `MODO_VELOCIDAD`. |

**`MODO_VELOCIDAD`**

| Comando | Acción |
|---|---|
| `<número>` o `V<número>` | Establece la potencia (−100…100). |
| `P` o `V` | Detiene el motor. |
| `G`, `C` o `CERO` | *Homing* y paso a `MODO_POSICION`. |
| `L` | Cambia a `MODO_GRAFICAS`. |

**`MODO_GRAFICAS`**

| Comando | Acción |
|---|---|
| `T`, `S`, `R`, `L`, `C`, `E`, `D`, `B` | Ejecuta el perfil correspondiente. |
| `X`, `Q` o `P` (durante un perfil) | Interrumpe el perfil. |
| `Q` o `SALIR` | Regresa a `MODO_POSICION`. |

Durante un perfil, el firmware transmite líneas CSV (una cada ~40 ms):

```
RPM_Objetivo,RPM_Reales,Cero,TopeSup,TopeInf
```

`MotorControl.py` detecta las líneas de 5 valores numéricos como datos de gráfica; cualquier otra línea se muestra como mensaje en el monitor.

---

## Perfiles dinámicos

| Clave | Perfil | Descripción |
|---|---|---|
| `T` | Trapecio | 0 → 120 RPM (rampa 1 s), meseta 1.5 s, bajada 1 s, pausa 0.8 s. 5 repeticiones. |
| `S` | Senoide | 120·sen(2πt/2.5), 5 periodos. |
| `R` | Ruido blanco | Valores aleatorios entre −120 y 120 RPM cada 350 ms (< 20 RPM se anulan). 5 bloques de 2 s. |
| `L` | Rampa lineal | 0 → 135 RPM en 4.5 s, pausa 1 s. 3 repeticiones. |
| `C` | Onda cuadrada | +110 / 0 / −110 / 0 RPM. 5 ciclos. |
| `E` | Exponencial | Crecimiento exponencial hasta 135 RPM en 3.5 s, pausa 0.8 s. 3 repeticiones. |
| `D` | Diente de sierra | 0 → 120 RPM en 1.8 s, pausa 0.5 s. 5 repeticiones. |
| `B` | Campana de Gauss | Pulso gaussiano de 120 RPM de pico y 2.2 s. 5 repeticiones. |

Topes de referencia graficados: `+150 / −150 RPM` (`+150 / 0` para `L` y `E`).

---

## Explicación del control

### 1. Velocidad: PI con prealimentación (`MODO_GRAFICAS`)

Se ejecuta cada ~30–40 ms mientras corre un perfil.

```
                         ┌─ Prealimentación: (rpm_obj / 150) · 65 % ──────────┐
                         │                                                    ▼
rpm_obj ──►(+)─ error ──►├─ Proporcional:   Kp · error   (Kp = 0.35) ────────►(Σ)──► Saturación ──► PWM ──► Motor
          (−)            │                                                          (±100 %)                  │
          ▲              └─ Integral:       Ki · ∫error dt (Ki = 0.45, límite ±35 %)                          │
          │                                                                                                   │
          └──────── rpm_filtrada ◄── Filtro ◄── Δpulsos / 778 · 60 / Δt ◄──────────── Encoder ◄───────────────┘
```

**Ley de control:**
```math
u = \underbrace{\frac{r}{150}\cdot 65}_{\text{prealimentación}} + K_p\,e + \underbrace{\mathrm{sat}_{\pm 35}\!\left(\int K_i\,e\,dt\right)}_{\text{integral con anti-windup}}, \qquad e = r - \omega_{filtrada}
```
- **Medición:** RPM a partir de la diferencia de pulsos (778 pulsos/vuelta), filtradas con `rpm = 0.45·rpm_anterior + 0.55·rpm_instantánea`.
- **Prealimentación:** aporta la potencia aproximada para la velocidad pedida; el PI solo corrige el error residual.
- **Integral:** elimina el error en estado estacionario (fricción, carga, variaciones de voltaje), limitada a ±35 %.
- **Zona muerta:** `mover_motor()` mapea 0–100 % al rango 44–100 % de PWM para que el motor arranque con comandos pequeños.
- **Parada:** si la referencia es < 1 RPM, se anula el integrador y se apaga el motor.

### 2. Posición: lazo cerrado por tramos (`MODO_POSICION`)

La posición se calcula como `grados = pulsos / 778 · 360` (con memoria, admite varias vueltas). El error `e = objetivo − posición` define la potencia:

| \|e\| | Potencia |
|---|---|
| > 75° | 42 % (rápida) |
| 28° a 75° | 36 % (media) |
| ≤ 28° | 32 % (lenta) |

Al llegar a ±1.5° se aplica un **frenado activo** (~16 ms de potencia inversa) y se detiene. Si el encoder no genera pulsos por más de 200 ms, la potencia sube a un mínimo de 52 % para vencer la fricción estática.

### 3. Referencia de cero: *homing* (`buscar_y_fijar_cero`)

1. Gira lento (≈ 38 %) hasta salir de la zona del sensor IR, si estaba sobre ella.
2. Continúa hasta detectar la marca (`GPIO 18` en nivel bajo, con doble lectura antirrebote).
3. Frena, reinicia el contador del encoder y aplica un ajuste fino opcional (`OFFSET_CERO_GRADOS`).
4. Fija la posición de referencia en **0.0°**.

### Flujo general

```
Encendido ──► Homing ──► MODO_POSICION ◄──► MODO_VELOCIDAD
                              │                    │
                              └──────► MODO_GRAFICAS (perfil con PI) ──► CSV por serial ──► Gráfica en PC
```

---

## Calibración: constante de torque (Kt)

### Modelo del motor DC

$$
V = R\,i + L\frac{di}{dt} + K_e\,\omega \qquad\qquad J\frac{d\omega}{dt} = K_t\,i - b\,\omega - \tau_c
$$

En el SI, **Kt = Ke** (N·m/A = V·s/rad), por lo que Kt puede obtenerse midiendo voltaje y velocidad.

### Datos necesarios

| Dato | Cómo se obtiene |
|---|---|
| Velocidad ω (rad/s) | Del encoder: `rpm = (Δpulsos / 778) · 60 / Δt`; `ω = rpm · 2π / 60`. |
| Voltaje V | Multímetro en las terminales del motor, o ADC del `GPIO 32` con divisor calibrado. |
| Corriente en vacío I₀ | Multímetro en serie con la alimentación. |
| Resistencia de armadura R | Multímetro en las terminales (rotor bloqueado o varias posiciones del eje). |

> El firmware solo mide velocidad y voltaje, **no corriente**; I₀ debe medirse externamente.

### Métodos

**1. Prueba en vacío (un punto)**

$$
K_t = K_e = \frac{V - I_0 R}{\omega}
$$

**2. Rotor bloqueado** (con voltaje bajo para no dañar el motor)

$$
I_{stall} = \frac{V}{R} \qquad\qquad K_t = \frac{\tau_{stall}}{I_{stall}}
$$

El par τ_stall se mide con brazo de palanca y báscula (τ = F·d) o se toma de la hoja de datos.

**3. Regresión con varios puntos (recomendado)**

Se varía la potencia (p. ej. 20, 30, 40, 50, 60 %), se espera a que la velocidad se estabilice y se registra cada punto. Como `V − I₀R = Ke·ω`, la pendiente de la recta es la constante buscada.

### Resultados medidos

<!-- Completa con tus mediciones o mueve esta plantilla a docs/calibracion.md -->

| # | Potencia (%) | V (V) | I₀ (A) | RPM | ω (rad/s) | V − I₀R (V) | Kt (N·m/A) |
|---|---|---|---|---|---|---|---|
| 1 | | | | | | | |
| 2 | | | | | | | |
| 3 | | | | | | | |

- Resistencia medida: **R = ___ Ω**
- **Kt = ___ N·m/A** (promedio o pendiente de la regresión). Compáralo con el valor de la hoja de datos, si existe.

---

## Seguridad y manejo de fallos

- **Paro de emergencia** (`X`) disponible en todos los modos.
- **Detección de atasco:** sin pulsos del encoder durante 1.8 s con el motor en movimiento, se detiene.
- **Autocorrección de polaridad:** si el error angular crece más de 45° respecto al inicial, el firmware invierte el signo del encoder una vez; si vuelve a crecer, se detiene y avisa que se revise el cableado.
- **Timeouts:** 12 s por fase en el *homing* y 20 s en el movimiento de posición.
- **Antirrebote por software** en el encoder (mínimo 40 µs entre pulsos).

---

## Solución de problemas

| Síntoma | Posible causa / solución |
|---|---|
| El puerto COM no aparece | Revisa el cable USB (que sea de datos), el driver del chip USB-serial y pulsa *Actualizar*. |
| El motor no arranca con potencias bajas | Es la zona muerta (< 44 % de PWM); el firmware ya la compensa, revisa la alimentación del puente H. |
| El motor gira al revés o se detiene avisando de cableado | Invierte los canales A/B del encoder o IN1/IN2. |
| El *homing* no termina | Verifica el sensor IR (`GPIO 18`), su alimentación a 3.3 V y la marca de referencia. |
| La gráfica no se actualiza | Confirma que estás en `MODO_GRAFICAS` y a 115200 baudios. |

