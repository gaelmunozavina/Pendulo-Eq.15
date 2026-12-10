# Péndulo Eq. 15 — Sistema de Control de Motor con ESP32

Sistema de control para un motor DC con encoder en cuadratura, basado en un **ESP32 (MicroPython)** y una **interfaz de escritorio en Python (PySide6 + pyqtgraph)**. Permite:

- **Control de velocidad** en lazo abierto (potencia de −100 % a +100 %).
- **Control de posición angular multivuelta** con *homing* mediante sensor infrarrojo (cero absoluto).
- **Ejecución y visualización en tiempo real** de perfiles dinámicos de velocidad con control PI.

---

## Contenido

- [Estructura del repositorio](#estructura-del-repositorio)
- [Hardware y pines](#hardware-y-pines)
- [Conexiones](#conexiones)
- [Instalación y puesta en marcha](#instalación-y-puesta-en-marcha)
- [Uso de la interfaz](#uso-de-la-interfaz)
- [Protocolo serial (115200 baudios)](#protocolo-serial-115200-baudios)
- [Perfiles dinámicos](#perfiles-dinámicos)
- [Cálculo de la constante de torque (Kt)](#cálculo-de-la-constante-de-torque-kt)
- [Explicación del control](#explicación-del-control)
- [Seguridad y manejo de fallos](#seguridad-y-manejo-de-fallos)
- [Notas](#notas)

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
│   │   ├── GraficasPerfiles.py      # Definición de perfiles de velocidad (Python)
│   │   └── Control_PID.code-workspace
│   ├── Proyecto_Motor.code-workspace
│   └── .micropico                   # Identificador de proyecto (extensión MicroPico)
├── 3er-parcial/
│   └── Proyecto_Motor.code-workspace
└── README.md
```

| Archivo | Descripción |
| --- | --- |
| `Firmware_ESP32/main.py` | Lectura del encoder por interrupción (doble flanco), sensor IR, ADC de voltaje, *homing*, control de posición, control PI de velocidad y generación de perfiles. |
| `Proyecto_Motor/main.py` | Ventana principal: conexión, controles de velocidad/posición/perfiles, gráfica en tiempo real, monitor serial e indicadores de estado. |
| `Proyecto_Motor/MotorControl.py` | Clase `MotorControl`: abre el puerto serial, lee en un hilo en segundo plano, envía comandos y notifica a la interfaz mediante *callbacks*. |
| `Proyecto_Motor/GraficasPerfiles.py` | Clase `GraficasPerfiles` con la definición matemática de los 8 perfiles y sus límites de referencia. |

---

## Hardware y pines

| Función | Pin ESP32 | Detalle |
| --- | --- | --- |
| Enable del puente H (PWM) | `GPIO 4` | PWM a 20 kHz |
| Dirección IN1 | `GPIO 16` | Salida digital |
| Dirección IN2 | `GPIO 17` | Salida digital |
| Encoder canal A | `GPIO 33` | Interrupción en ambos flancos, `PULL_UP` |
| Encoder canal B | `GPIO 25` | `PULL_UP` |
| Sensor infrarrojo (homing) | `GPIO 18` | `PULL_UP`, detecta en nivel bajo |
| Lectura de voltaje | `GPIO 32` | ADC con atenuación `ATTN_11DB` |

**Parámetros relevantes:**

- Resolución del encoder: `PULSOS_VUELTA_POS = 778` pulsos por vuelta (con doble flanco).
- Tolerancia de posición: `±1.5°`.
- Mínimo PWM útil compensado por software: `44 %` (zona muerta del motor).

---

## Conexiones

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
                      │  GND ────────────────────────┼──── GND común (ESP32, puente H, sensores)
                      └──────────────────────────────┘
        Fuente del motor ──► Alimentación del puente H (+V motor y GND)
```

### Tabla de conexiones

| Señal | Origen / Destino | Pin ESP32 | Observaciones |
| --- | --- | --- | --- |
| ENA | Entrada *enable* del puente H | `GPIO 4` | PWM a 20 kHz; controla la potencia (duty de 0 a 65535). |
| IN1 | Entrada de dirección 1 | `GPIO 16` | `IN1=1, IN2=0` → giro en un sentido. |
| IN2 | Entrada de dirección 2 | `GPIO 17` | `IN1=0, IN2=1` → giro contrario; ambos en 0 → motor libre/detenido. |
| Encoder A | Canal A del encoder | `GPIO 33` | `PULL_UP`; genera la interrupción en ambos flancos. |
| Encoder B | Canal B del encoder | `GPIO 25` | `PULL_UP`; define el sentido de giro. |
| Sensor IR | Salida digital del sensor | `GPIO 18` | `PULL_UP`; se considera "detectado" en nivel bajo (0). |
| Voltaje | Divisor resistivo de la fuente | `GPIO 32` | ADC con `ATTN_11DB` (rango aprox. 0–3.1 V). **No conectar la fuente del motor directo al pin.** |
| GND | Tierra común | `GND` | Debe compartirse entre ESP32, puente H, encoder y sensor. |

> **Importante:** los pines de la ESP32 trabajan a 3.3 V. Alimenta el encoder y el sensor IR de forma compatible con 3.3 V (o usa adaptación de nivel) y verifica el divisor de voltaje antes de conectar la fuente del motor.

## Instalación y puesta en marcha

### 1. Firmware (ESP32)

1. Instala MicroPython en la ESP32.
2. Carga `2do-parcial/Firmware_ESP32/main.py` en la placa (por ejemplo con la extensión **MicroPico** / Thonny / `mpremote`).
3. Al encender o reiniciar, el firmware ejecuta automáticamente el *homing* y entra en `MODO_POSICION`.

```bash
# Ejemplo con mpremote
mpremote connect <PUERTO> cp 2do-parcial/Firmware_ESP32/main.py :main.py
```

### 2. Interfaz en PC

Requisitos: **Python 3.x** con las dependencias:

```bash
pip install PySide6 pyqtgraph pyserial
```

Ejecución:

```bash
cd 2do-parcial/Proyecto_Motor
python main.py
```

---

## Uso de la interfaz

1. **Conexión:** selecciona el puerto COM, pulsa *Actualizar* si no aparece y luego *Conectar*.
2. **Control de velocidad:** ajusta el *slider* de potencia (−100 % a 100 %) y pulsa *Aplicar potencia*. *DETENER* manda la potencia a 0.
3. **Control de posición:** define el ángulo objetivo (−3600° a 3600°, es decir, hasta 10 vueltas por cada lado) y pulsa *Ir a posición*. *Buscar cero (Homing)* repite la búsqueda de la marca de referencia.
4. **Perfiles dinámicos:** elige un perfil en la lista y pulsa *Ejecutar perfil*. La interfaz envía `L` para entrar al modo gráficas y después la clave del perfil.
5. **Paro de emergencia:** envía `X` y detiene el motor en cualquier modo.
6. **Monitoreo:** la gráfica muestra RPM objetivo vs. RPM reales en tiempo real, el monitor serial registra la comunicación (`TX:` / `RX:`) y el panel de estado indica modo, RPM, potencia y posición.

---

## Protocolo serial (115200 baudios)

Los comandos se envían como texto terminado en salto de línea y el firmware los convierte a mayúsculas.

### Comandos globales

| Comando | Acción |
| --- | --- |
| `X` | Paro de emergencia. |
| `E` | Prueba manual del encoder (4 s, fuera de `MODO_GRAFICAS`). |

### `MODO_POSICION`

| Comando | Acción |
| --- | --- |
| `<número>` (ej. `90`, `-90`, `720`) | Mueve el motor al ángulo absoluto indicado (multivuelta). Acepta un nuevo objetivo mientras se mueve. |
| `C`, `CERO` o `G` | Repite el *homing*. |
| `L` | Cambia a `MODO_GRAFICAS`. |
| `Q` o `SALIR` | Cambia a `MODO_VELOCIDAD`. |

### `MODO_VELOCIDAD`

| Comando | Acción |
| --- | --- |
| `<número>` o `V<número>` | Establece la potencia (limitada a −100…100). |
| `P` o `V` | Detiene el motor. |
| `G`, `C` o `CERO` | Ejecuta el *homing* y pasa a `MODO_POSICION`. |
| `L` | Cambia a `MODO_GRAFICAS`. |

### `MODO_GRAFICAS`

| Comando | Acción |
| --- | --- |
| `T`, `S`, `R`, `L`, `C`, `E`, `D`, `B` | Ejecuta el perfil correspondiente. |
| `X`, `Q` o `P` (durante un perfil) | Interrumpe el perfil. |
| `Q` o `SALIR` | Regresa a `MODO_POSICION`. |

Durante un perfil, el firmware transmite líneas CSV (una cada ~40 ms) con el formato:

```
RPM_Objetivo,RPM_Reales,Cero,TopeSup,TopeInf
```

`MotorControl.py` detecta las líneas de 5 valores numéricos como datos para la gráfica; cualquier otra línea se muestra como mensaje en el monitor.

---

## Perfiles dinámicos

| Clave | Perfil | Descripción (firmware) |
| --- | --- | --- |
| `T` | Trapecio | 0 → 120 RPM (rampa 1 s), meseta 1.5 s, bajada 1 s, pausa 0.8 s. 5 repeticiones. |
| `S` | Senoide | 120·sen(2πt/2.5), 5 periodos. |
| `R` | Ruido blanco | Valores aleatorios entre −120 y 120 RPM cada 350 ms (valores < 20 RPM se anulan). 5 bloques de 2 s. |
| `L` | Rampa lineal | 0 → 135 RPM en 4.5 s, pausa 1 s. 3 repeticiones. |
| `C` | Onda cuadrada | +110 / 0 / −110 / 0 RPM. 5 ciclos. |
| `E` | Exponencial | Crecimiento exponencial hasta 135 RPM en 3.5 s, pausa 0.8 s. 3 repeticiones. |
| `D` | Diente de sierra | 0 → 120 RPM en 1.8 s, pausa 0.5 s. 5 repeticiones. |
| `B` | Campana de Gauss | Pulso gaussiano de 120 RPM de pico y 2.2 s de duración. 5 repeticiones. |

Los topes de referencia graficados son `+150 / −150 RPM` (`+150 / 0` para los perfiles `L` y `E`).

---

## Cálculo de la constante de torque (Kt)

### Modelo del motor DC

$$V = R\,i + L\frac{di}{dt} + K_e\,\omega \qquad\qquad J\frac{d\omega}{dt} = K_t\,i - b\,\omega - \tau_c$$

En unidades del SI, la constante de torque y la de fuerza contraelectromotriz son numéricamente iguales: **Kt = Ke** (N·m/A = V·s/rad). Por eso Kt puede obtenerse midiendo voltaje y velocidad.

### Datos que se obtienen del sistema

| Dato | Cómo se obtiene |
| --- | --- |
| Velocidad ω (rad/s) | Del encoder: `rpm = (Δpulsos / 778) · 60 / Δt` (lo calcula el firmware) y `ω = rpm · 2π / 60`. |
| Voltaje aplicado V (V) | Con multímetro en las terminales del motor (o con el ADC del `GPIO 32` mediante divisor calibrado). |
| Corriente en vacío I₀ (A) | Con multímetro en serie con la alimentación del motor. |
| Resistencia de armadura R (Ω) | Con multímetro en las terminales del motor (rotor bloqueado o varias posiciones del eje). |

### Método 1 — Prueba en vacío (un punto)

En régimen permanente y sin carga, la corriente es pequeña (solo vence la fricción), por lo que:

$$K_t = K_e = \frac{V - I_0 R}{\omega}$$

### Método 2 — Rotor bloqueado

Con el rotor bloqueado (ω = 0) y un voltaje bajo para no dañar el motor:

$$I_{stall} = \frac{V}{R} \qquad\qquad K_t = \frac{\tau_{stall}}{I_{stall}}$$

donde el par de bloqueo τ_stall se mide con un brazo de palanca y una báscula (τ = F·d) o se toma de la hoja de datos.

### Método 3 — Regresión con varios puntos (recomendado)

Se varía la potencia del motor (por ejemplo 20, 30, 40, 50, 60 %), se espera a que la velocidad se estabilice y se registra cada punto. Como `V − I₀R = Ke·ω`, la pendiente de la recta es la constante buscada.

### Tabla de datos medidos (completar)

| # | Potencia (%) | V (V) | I₀ (A) | RPM medidas | ω (rad/s) | V − I₀·R (V) | Kt = (V − I₀R)/ω (N·m/A) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | ___ | ___ | ___ | ___ | ___ | ___ | ___ |
| 2 | ___ | ___ | ___ | ___ | ___ | ___ | ___ |
| 3 | ___ | ___ | ___ | ___ | ___ | ___ | ___ |
| 4 | ___ | ___ | ___ | ___ | ___ | ___ | ___ |
| 5 | ___ | ___ | ___ | ___ | ___ | ___ | ___ |

- Resistencia medida: **R = ___ Ω**
- **Kt promedio = ___ N·m/A**  (o pendiente de la regresión lineal = ___ N·m/A)

### Ejemplo de cálculo (sustituir con los datos propios)

1. Convertir las RPM medidas: `ω = RPM · 2π / 60 = ___ rad/s`.
2. Restar la caída en la resistencia: `V − I₀·R = ___ − (___ · ___) = ___ V`.
3. Dividir: `Kt = ___ / ___ = ___ N·m/A`.

> **Nota:** el firmware solo mide velocidad (encoder) y voltaje (ADC); no mide corriente, por lo que I₀ debe medirse con un multímetro externo. Si el motor trae hoja de datos, compara el Kt calculado con el valor nominal.

---

## Explicación del control

El sistema usa **tres estrategias**, una por modo de operación:

### 1. Control de velocidad: PI con prealimentación (`MODO_GRAFICAS`)

Se ejecuta cada ~30–40 ms mientras corre un perfil. Diagrama de bloques:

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

$$u = \underbrace{\frac{r}{150}\cdot 65}_{\text{prealimentación}} + K_p\,e + \underbrace{\mathrm{sat}_{\pm35}\!\left(\int K_i\,e\,dt\right)}_{\text{integral con anti-windup}}, \qquad e = r - \omega_{filtrada}$$

- **Medición:** las RPM se calculan con la diferencia de pulsos del encoder (778 pulsos/vuelta) y se filtran con `rpm = 0.45·rpm_anterior + 0.55·rpm_instantánea`, lo que reduce el ruido de cuantización.
- **Prealimentación:** aporta la potencia aproximada que necesita la velocidad pedida (65 % a 150 RPM), de modo que el PI solo corrige el error residual y la respuesta es más rápida.
- **Acción proporcional:** reacciona de inmediato al error actual.
- **Acción integral:** elimina el error en estado estacionario causado por fricción, carga y variaciones de voltaje. El acumulado se limita a ±35 % (*anti-windup*) para que no se sature durante cambios bruscos del perfil.
- **Zona muerta del motor:** `mover_motor()` compensa el PWM mínimo útil (44 %), mapeando la potencia de 0–100 % al rango 44–100 % del PWM, para que el motor realmente arranque con comandos pequeños.
- **Parada:** si la referencia es menor a 1 RPM, se anula el integrador y se apaga el motor.

### 2. Control de posición: lazo cerrado por tramos (`MODO_POSICION`)

- La posición absoluta se obtiene del encoder: `grados = pulsos / 778 · 360` (con memoria, por lo que admite varias vueltas).
- El error `e = objetivo − posición` determina la potencia aplicada por zonas:

| Error \|e\| | Potencia |
| --- | --- |
| > 75° | 42 % (rápida) |
| 28° a 75° | 36 % (media) |
| ≤ 28° | 32 % (lenta) |

- El signo del error define el sentido de giro y, al llegar a `±1.5°`, se aplica un **frenado activo** breve (potencia inversa durante ~16 ms) y se detiene el motor.
- Si el encoder deja de generar pulsos más de 200 ms, la potencia se sube a un mínimo de 52 % para vencer la fricción estática.

### 3. Referencia de cero: *homing* (`buscar_y_fijar_cero`)

1. Gira lentamente (≈38 % de potencia) hasta salir de la zona del sensor IR, si ya estaba sobre ella.
2. Continúa hasta detectar la marca del sensor (`GPIO 18` en nivel bajo, con doble lectura para filtrar rebotes).
3. Frena, reinicia el contador del encoder y aplica un ajuste fino opcional (`OFFSET_CERO_GRADOS`).
4. Fija la posición de referencia en **0.0°**.

### Flujo general del sistema

```
Encendido ──► Homing ──► MODO_POSICION ◄──► MODO_VELOCIDAD
                              │                    │
                              └──────► MODO_GRAFICAS (perfil con PI) ──► CSV por serial ──► Gráfica en PC
```

## Seguridad y manejo de fallos

- **Paro de emergencia** (`X`) disponible en todos los modos, incluso durante un movimiento o un perfil.
- **Detección de atasco:** si no hay pulsos del encoder durante 1.8 s mientras el motor se mueve, se detiene.
- **Autocorrección de polaridad:** si el error angular crece más de 45° respecto al inicial, el firmware invierte el signo del encoder una vez; si vuelve a crecer, se detiene y avisa que se revise el cableado.
- **Timeouts** en el *homing* (12 s por fase) y en el movimiento de posición (20 s).
- **Filtro antirrebote** por software en el encoder (40 µs mínimos entre pulsos).

---

## Notas

- Los archivos `.code-workspace` apuntan a rutas locales del equipo original; ajústalos a tu entorno si los vas a abrir en VS Code.
- `GraficasPerfiles.py` define los perfiles del lado de la PC, pero la interfaz actual (`main.py`) no lo importa: los perfiles que se grafican son los generados y ejecutados por el firmware.
- La carpeta `3er-parcial/` contiene por ahora únicamente el archivo de workspace.
