Aquí tienes tu mismo README.md tal como me lo pasaste, pero ya con todo lo nuevo integrado (Modo Péndulo PENDULO, sensor de corriente ACS712ELC-05B, control PI de torque y telemetría) para que lo copies y pegues directo en tu archivo:

Markdown
# Péndulo — Sistema de Control de Motor DC con ESP32
Eq. 15
Daniela Carbajal Sotomayor 23310304
Jesus Gael Muñoz Aviña 23110193

Sistema de control para un motor DC con encoder en cuadratura y sensor de corriente ACS712ELC-05B, basado en un ESP32 (MicroPython) y una interfaz de escritorio en Python (PySide6 + pyqtgraph).

## Características

- **Control de velocidad** en lazo abierto (potencia de −100 % a +100 %).
- **Control de posición angular multivuelta** (±3600°) con *homing* mediante sensor infrarrojo (cero absoluto).
- **Control de torque en lazo cerrado PI** con calibración de offset en reposo (`CAL`), ajuste de constante `Kt` (`KT:<valor>`) y telemetría continua de voltaje, corriente y torque.
- **Modo Péndulo (`PENDULO`):** baja el brazo/objeto a `180°`, estabiliza, oscila 3 ciclos entre `160°` y `200°` (±20°) estimando torque y corriente pico, vuelve a estabilizar en `180°` y sube hasta `0.0°`.
- **Perfiles dinámicos de velocidad** (8 tipos) con control **PI + prealimentación**, graficados en tiempo real (RPM objetivo vs. reales).
- **Seguridad:** paro de emergencia, detección de atasco, autocorrección de polaridad, corte por corriente máxima y *timeouts*.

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

Sistema_Control_Motor/
├── .vscode/
├── Firmware_ESP32/
│   ├── .vscode/
│   │   ├── extensions.json
│   │   └── settings.json
│   ├── .micropico
│   └── main.py                      # Firmware MicroPython (ESP32)
├── Proyecto_Motor/
│   ├── pycache/
│   ├── Control_PID.code-workspace
│   ├── GraficasPerfiles.py          # Definición de perfiles (lado PC)
│   ├── main.py                      # Interfaz gráfica (PySide6 + pyqtgraph)
│   └── MotorControl.py              # Comunicación serial y telemetría
├── .micropico
├── Proyecto_Motor.code-workspace
└── README.md


| Archivo | Descripción |
|---|---|
| `Firmware_ESP32/main.py` | Encoder por interrupción (doble flanco), sensor IR, ADC (`GPIO 32`) con ACS712ELC-05B, *homing*, control de posición, PI de torque, Modo Péndulo, PI de velocidad y generación de perfiles. |
| `Proyecto_Motor/main.py` | Ventana principal: conexión, controles de velocidad/posición/torque/péndulo/perfiles, gráficas en tiempo real, monitor serial e indicadores de estado. |
| `Proyecto_Motor/MotorControl.py` | Clase `MotorControl`: abre el puerto serial, lee en un hilo, envía comandos, interpreta telemetría/péndulo y notifica a la interfaz mediante *callbacks*. |
| `Proyecto_Motor/GraficasPerfiles.py` | Clase `GraficasPerfiles` con la definición matemática de los 8 perfiles y sus límites de referencia. |

---

## Hardware y conexiones

### Lista de materiales

| Componente | Modelo / especificación |
|---|---|
| Microcontrolador | ESP32 |
| Driver del motor | Puente H (L298N o similar) |
| Motor | DC con encoder en cuadratura <!-- completar modelo y voltaje --> |
| Sensor de corriente | ACS712ELC-05B (±5 A, 185 mV/A nominal) |
| Sensor de cero | Sensor infrarrojo (salida digital) |

### Pines

| Función | Pin ESP32 | Detalle |
|---|---|---|
| Enable del puente H (PWM) | `GPIO 4` | PWM a 20 kHz |
| Dirección IN1 | `GPIO 16` | Salida digital |
| Dirección IN2 | `GPIO 17` | Salida digital |
| Encoder canal A | `GPIO 33` | Interrupción en ambos flancos, `PULL_UP` |
| Encoder canal B | `GPIO 25` | `PULL_UP` |
| Sensor infrarrojo (homing) | `GPIO 18` | `PULL_UP`, detecta en nivel bajo |
| Sensor de corriente (ACS712) | `GPIO 32` | ADC con atenuación `ATTN_11DB` (offset en reposo ≈ 2.589 V, calibrable con `CAL`) |

### Diagrama de bloques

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
│  GPIO 32 ◄── Salida ACS712 ──┼───┘   (corriente / torque)
│  GND ────────────────────────┼──── GND común
└──────────────────────────────┘
Fuente del motor ──► Alimentación del puente H (+V motor y GND)


| Señal | Destino | Observaciones |
|---|---|---|
| ENA | Enable del puente H | Duty de 0 a 65535. |
| IN1 / IN2 | Dirección | `1/0` un sentido, `0/1` el contrario, `0/0` motor libre. |
| Encoder A / B | Canales del encoder | A genera la interrupción; B define el sentido. |
| Sensor IR | Salida digital | "Detectado" = nivel bajo (0). |
| Corriente (ACS712) | `GPIO 32` | Salida analógica centrada en reposo (~2.59 V); se filtra con EMA y banda muerta. |
| GND | Tierra común | Compartida entre ESP32, puente H, encoder, ACS712 y sensor IR. |

> ⚠️ **Importante:** los pines del ESP32 trabajan a 3.3 V. Alimenta el encoder, el sensor IR y el ACS712 de forma compatible con la entrada ADC del ESP32 (`ATTN_11DB`) y verifica las conexiones antes de energizar el motor.

### Parámetros del sistema

| Parámetro | Valor | Dónde |
|---|---|---|
| Resolución del encoder | `PULSOS_VUELTA_POS = 778.0` pulsos/vuelta (doble flanco) | Firmware |
| Tolerancia de posición | ±1.5° | Firmware |
| PWM mínimo útil (zona muerta) | 44 % | Firmware |
| Sensibilidad ACS712ELC-05B | `0.185` V/A (offset inicial `2.589` V, EMA `α = 0.25`) | Firmware |
| Banda muerta corriente / torque | `0.020` A / `0.0010` N·m (corte seguridad `4.50` A) | Firmware |
| Constante de torque inicial `Kt` | `0.050` N·m/A | Firmware / Controlador |
| Kp / Ki (torque PI) | `45.0` / `180.0` (integral máx. `±150.0`, período `10` ms) | Firmware |
| Kp / Ki (velocidad PI) | `0.35` / `0.45` | Firmware |
| Límite integral (anti-windup velocidad) | ±35 % | Firmware |
| Prealimentación | 65 % a 150 RPM | Firmware |
| Parámetros Modo Péndulo | Abajo `180.0°`, balanceo `±20.0°` (`160°..200°`), `3` ciclos, pausa `600` ms, `m = 0.100` kg, `L = 0.150` m | Firmware |

---

## Instalación y puesta en marcha

### 1. Firmware (ESP32)

1. Instala MicroPython en la ESP32.
2. Carga `Firmware_ESP32/main.py` en la placa (MicroPico, Thonny o `mpremote`).
3. Al encender o reiniciar, el firmware calibra el offset en reposo, ejecuta el *homing* y entra en `MODO_POSICION`.

```bash
mpremote connect <PUERTO> cp Firmware_ESP32/main.py :main.py
2. Interfaz en PC
Requisitos: Python 3.x.

Bash
cd Proyecto_Motor
pip install PySide6 pyqtgraph pyserial
python main.py
Uso de la interfaz
Conexión: selecciona el puerto COM, pulsa Actualizar puertos si no aparece y luego Conectar.

Control de velocidad: ajusta el slider (−100 % a 100 %) y pulsa Aplicar potencia. DETENER manda la potencia a 0.

Control de posición y péndulo: define el ángulo objetivo (−3600° a 3600°) y pulsa Ir a posición. Buscar cero (Homing) repite la búsqueda del cero. Modo péndulo (180° → 0°) ejecuta la rutina completa de descenso, oscilación, medición de torque y subida a 0°.

Calibración y torque (PI): ajusta Kt y pulsa Aplicar Kt, define el Torque objetivo (N·m) y pulsa Aplicar torque / Parar torque, o usa Calibrar offset (0 A) para recalibrar en reposo.

Perfiles dinámicos: elige un perfil y pulsa Ejecutar perfil. La interfaz envía L para entrar al modo gráficas y después la clave del perfil.

Paro de emergencia: envía X y detiene el motor en cualquier modo.

Monitoreo: gráficas en tiempo real (RPM y corriente/torque), monitor serial (TX: / RX:) y panel de estado (modo, RPM, potencia, posición, voltaje, corriente, torque, torque objetivo y torque del péndulo).

Protocolo serial (115200 baudios)
Los comandos son texto terminado en salto de línea; el firmware los convierte a mayúsculas.

Globales

Comando	Acción
X	Paro de emergencia.
PENDULO	Ejecuta el Modo Péndulo (180° → estabiliza → 3 ciclos 160°..200° → estabiliza → 0°).
CAL	Recalibra el offset en reposo del sensor de corriente (0 A).
STOP o S	Detiene el motor y desactiva el lazo PI de torque.
T:<Nm>	Activa el control PI de torque con el objetivo indicado en N·m.
KT:<valor>	Actualiza la constante de torque Kt en N·m/A.
E	Prueba manual del encoder (4 s, fuera de MODO_GRAFICAS).
MODO_POSICION

Comando	Acción
<número> (ej. 90, -90, 720)	Mueve al ángulo absoluto indicado (multivuelta). Acepta nuevo objetivo en movimiento.
C, CERO o G	Repite el homing.
L	Cambia a MODO_GRAFICAS.
Q o SALIR	Cambia a MODO_VELOCIDAD.
MODO_VELOCIDAD

Comando	Acción
<número> o V<número>	Establece la potencia (−100…100).
P o V	Detiene el motor.
G, C o CERO	Homing y paso a MODO_POSICION.
L	Cambia a MODO_GRAFICAS.
MODO_GRAFICAS

Comando	Acción
T, S, R, L, C, E, D, B	Ejecuta el perfil correspondiente.
X, Q o P (durante un perfil)	Interrumpe el perfil.
Q o SALIR	Regresa a MODO_POSICION.
Durante un perfil, el firmware transmite líneas CSV (una cada ~40 ms):

RPM_Objetivo,RPM_Reales,Cero,TopeSup,TopeInf
Fuera de MODO_GRAFICAS (y durante el Modo Péndulo), el firmware emite telemetría periódica y etiquetas de estado:

VOLT:<v> CURR:<i> TORQ:<tau> TOBJ:<tau_obj>
POS:<deg>
PEND_ESP:<tau_esperado>
PEND_TAU:<tau_obtenido>
Perfiles dinámicos
Clave	Perfil	Descripción
T	Trapecio	0 → 120 RPM (rampa 1 s), meseta 1.5 s, bajada 1 s, pausa 0.8 s. 5 repeticiones.
S	Senoide	120·sen(2πt/2.5), 5 periodos.
R	Ruido blanco	Valores aleatorios entre −120 y 120 RPM cada 350 ms (< 20 RPM se anulan). 5 bloques de 2 s.
L	Rampa lineal	0 → 135 RPM en 4.5 s, pausa 1 s. 3 repeticiones.
C	Onda cuadrada	+110 / 0 / −110 / 0 RPM. 5 ciclos.
E	Exponencial	Crecimiento exponencial hasta 135 RPM en 3.5 s, pausa 0.8 s. 3 repeticiones.
D	Diente de sierra	0 → 120 RPM en 1.8 s, pausa 0.5 s. 5 repeticiones.
B	Campana de Gauss	Pulso gaussiano de 120 RPM de pico y 2.2 s. 5 repeticiones.
Topes de referencia graficados: +150 / −150 RPM (+150 / 0 para L y E).

Explicación del control
1. Velocidad: PI con prealimentación (MODO_GRAFICAS)
Se ejecuta cada ~30–40 ms mientras corre un perfil.

                         ┌─ Prealimentación: (rpm_obj / 150) · 65 % ──────────┐
                         │                                                    ▼
rpm_obj ──►(+)─ error ──►├─ Proporcional:   Kp · error   (Kp = 0.35) ────────►(Σ)──► Saturación ──► PWM ──► Motor
          (−)            │                                                          (±100 %)                  │
          ▲              └─ Integral:       Ki · ∫error dt (Ki = 0.45, límite ±35 %)                          │
          │                                                                                                   │
          └──────── rpm_filtrada ◄── Filtro ◄── Δpulsos / 778 · 60 / Δt ◄──────────── Encoder ◄───────────────┘
Ley de control:

Fragmento de código
u = \underbrace{\frac{r}{150}\cdot 65}_{\text{prealimentación}} + K_p\,e + \underbrace{\mathrm{sat}_{\pm 35}\!\left(\int K_i\,e\,dt\right)}_{\text{integral con anti-windup}}, \qquad e = r - \omega_{filtrada}
Medición: RPM a partir de la diferencia de pulsos (778 pulsos/vuelta), filtradas con rpm = 0.45·rpm_anterior + 0.55·rpm_instantánea.

Prealimentación: aporta la potencia aproximada para la velocidad pedida; el PI solo corrige el error residual.

Integral: elimina el error en estado estacionario (fricción, carga, variaciones de voltaje), limitada a ±35 %.

Zona muerta: mover_motor() mapea 0–100 % al rango 44–100 % de PWM para que el motor arranque con comandos pequeños.

Parada: si la referencia es < 1 RPM, se anula el integrador y se apaga el motor.

2. Posición: lazo cerrado por tramos (MODO_POSICION)
La posición se calcula como grados = pulsos / 778 · 360 (con memoria, admite varias vueltas). El error e = objetivo − posición define la potencia:

|e|	Potencia
> 75°	42 % (rápida)
28° a 75°	36 % (media)
≤ 28°	32 % (lenta)
Al llegar a ±1.5° se aplica un frenado activo (~16 ms de potencia inversa) y se detiene. Si el encoder no genera pulsos por más de 200 ms, la potencia sube a un mínimo de 52 % para vencer la fricción estática.

3. Torque en lazo cerrado PI (T:<Nm>)
El lazo PI de corriente se ejecuta cada 10 ms tomando la corriente filtrada i_medida del ACS712 y comparándola contra i_obj = tau_obj / Kt (Kp = 45.0, Ki = 180.0, saturación integral ±150.0), con corte automático si |i_medida| > 4.50 A.

4. Modo Péndulo (PENDULO)
Descenso y estabilización: lleva el mecanismo a 180.0° (parte inferior) y estabiliza durante 600 ms reportando el torque gravitacional esperado 
𝜏
esp
=
𝑚
𝑔
𝐿
sin
⁡
(
𝜃
−
180
∘
)
τ 
esp
​
 =mgLsin(θ−180 
∘
 ).

Oscilación y medición: ejecuta 3 ciclos de oscilación entre 160.0° y 200.0° (±20°), registrando la corriente pico y las muestras de torque para calcular el torque estimado (PEND_TAU:), y vuelve a estabilizar 600 ms en 180.0°.

Subida a referencia superior: eleva el mecanismo hasta 0.0° y deja el sistema en MODO_POSICION.

5. Referencia de cero: homing (buscar_y_fijar_cero)
Gira lento (≈ 38 %) hasta salir de la zona del sensor IR, si estaba sobre ella.

Continúa hasta detectar la marca (GPIO 18 en nivel bajo, con doble lectura antirrebote).

Frena, reinicia el contador del encoder y aplica un ajuste fino opcional (OFFSET_CERO_GRADOS).

Fija la posición de referencia en 0.0°.

Flujo general
Encendido ──► Calibración 0 A + Homing ──► MODO_POSICION ◄──► MODO_VELOCIDAD
                  │                            │  ▲                  │
                  ▼                            │  │                  ▼
            Control PI Torque ◄──────────────┘  └─── PENDULO ──► MODO_GRAFICAS (perfil con PI)
Calibración: constante de torque (Kt)
Modelo del motor DC
𝑉
=
𝑅
𝑖
+
𝐿
𝑑
𝑖
𝑑
𝑡
+
𝐾
𝑒
𝜔
𝐽
𝑑
𝜔
𝑑
𝑡
=
𝐾
𝑡
𝑖
−
𝑏
𝜔
−
𝜏
𝑐
V=Ri+L 
dt
di
​
 +K 
e
​
 ωJ 
dt
dω
​
 =K 
t
​
 i−bω−τ 
c
​
 
En el SI, Kt = Ke (N·m/A = V·s/rad), y en operación con ACS712 se relaciona el torque estimado con la corriente filtrada mediante 
𝜏
=
𝐾
𝑡
𝑖
τ=K 
t
​
 i.

Datos necesarios
Dato	Cómo se obtiene
Velocidad ω (rad/s)	Del encoder: rpm = (Δpulsos / 778) · 60 / Δt; ω = rpm · 2π / 60.
Corriente i (A)	Del ACS712ELC-05B en GPIO 32 (i = (V_pin − V_offset) / 0.185) o multímetro en serie.
Voltaje V	Multímetro en las terminales o fuente de alimentación.
Resistencia de armadura R	Multímetro en las terminales (rotor bloqueado o varias posiciones del eje).
Métodos
1. Prueba en vacío (un punto)

𝐾
𝑡
=
𝐾
𝑒
=
𝑉
−
𝐼
0
𝑅
𝜔
K 
t
​
 =K 
e
​
 = 
ω
V−I 
0
​
 R
​
 
2. Rotor bloqueado (con voltaje bajo para no dañar el motor)

𝐼
𝑠
𝑡
𝑎
𝑙
𝑙
=
𝑉
𝑅
𝐾
𝑡
=
𝜏
𝑠
𝑡
𝑎
𝑙
𝑙
𝐼
𝑠
𝑡
𝑎
𝑙
𝑙
I 
stall
​
 = 
R
V
​
 K 
t
​
 = 
I 
stall
​
 
τ 
stall
​
 
​
 
El par τ_stall se mide con brazo de palanca y báscula (τ = F·d) o se toma de la hoja de datos.

3. Regresión con varios puntos (recomendado)

Se varía la potencia (p. ej. 20, 30, 40, 50, 60 %), se espera a que la velocidad se estabilice y se registra cada punto. Como V − I₀R = Ke·ω, la pendiente de la recta es la constante buscada.

Resultados medidos
#	Potencia (%)	V (V)	I₀ (A)	RPM	ω (rad/s)	V − I₀R (V)	Kt (N·m/A)
1							
2							
3							
Resistencia medida: R = ___ Ω

Kt = ___ N·m/A (promedio o pendiente de la regresión). Compáralo con el valor de la hoja de datos, si existe.

Seguridad y manejo de fallos
Paro de emergencia (X) disponible en todos los modos (incluyendo homing, posición, perfiles y péndulo).

Corte por corriente máxima: si |I| supera 4.50 A durante el control PI de torque, se detiene el motor y se desactiva el lazo.

Detección de atasco: sin pulsos del encoder durante 1.8 s con el motor en movimiento, se detiene.

Autocorrección de polaridad: si el error angular crece más de 45° respecto al inicial, el firmware invierte el signo del encoder una vez; si vuelve a crecer, se detiene y avisa que se revise el cableado.

Timeouts: 12 s por fase en el homing, 20 s en el movimiento de posición y límites dedicados en las etapas del Modo Péndulo.

Antirrebote por software en el encoder (mínimo 40 µs entre pulsos).

Solución de problemas
Síntoma	Posible causa / solución
El puerto COM no aparece	Revisa el cable USB (que sea de datos), el driver del chip USB-serial y pulsa Actualizar puertos.
El motor no arranca con potencias bajas	Es la zona muerta (< 44 % de PWM); el firmware ya la compensa, revisa la alimentación del puente H.
El motor gira al revés o se detiene avisando de cableado	Invierte los canales A/B del encoder o IN1/IN2, o ajusta INVERTIR_SALIDA_TORQUE / INVERTIR_SIGNO_CORRIENTE.
El homing no termina	Verifica el sensor IR (GPIO 18), su alimentación a 3.3 V y la marca de referencia.
La gráfica no se actualiza	Confirma que estás en MODO_GRAFICAS (para RPM) o recibiendo telemetría a 115200 baudios.
Estado del proyecto y notas
El flujo completo de Modo Péndulo (PENDULO) está implementado y probado en hardware (180.0° → estabilización → 3 ciclos entre 160° y 200° → estabilización → 0.0°), reportando PEND_ESP: y PEND_TAU: en la interfaz.

Pendiente de ajuste fino del equilibrio/sesgo del sensor cuando se requiera mayor precisión angular en 0.0°.

Autores y licencia
Autores: Daniela Carbajal Sotomayor (23310304) y Jesus Gael Muñoz Aviña (23110193) — Eq. 15.

Licencia: uso académico / proyecto de control.
