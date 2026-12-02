# Proyecto Grupal 2 — Sistema de Control de Frenado ABS (CE 1110, ITCR)

Sistema de control digital de frenado tipo **ABS didáctico** sobre **ESP32 clásica**, con motor DC **JGB37-520** + driver **XY-MOS**, actuador de freno por servomotor **MG996**, sensor óptico **IR AD33838** (`P = 32` pulsos/rev) y pipeline automatizado **Python + MATLAB** que cubre el **100% del proyecto base (Etapas 2–6)** y los **5 puntos extra opcionales (E1–E5, +15%)**, operables desde una sola terminal mediante `script_master.py`.

---

## 1. Estructura del repositorio

```text
├── README.md
├── tarea2/                                            # Código base de la Tarea 2 (lazo abierto)
└── proyecto_2/
    ├── firmware/
    │   └── freno_pid_esp32/
    │       └── freno_pid_esp32.ino                    # Firmware ESP32: estimador IR, step, PID (Ts=20 ms) y extras E1–E4
    └── matlab/
        ├── script_master.py                           # Panel maestro unificado (detección ESP32 + ejecución de todo el proyecto)
        ├── captura_serial.py                          # CLI base de captura ESP32 -> CSV validado (pyserial)
        ├── +frenado/                                  # Paquete compartido MATLAB (validación, identificación FOPDT, rampas)
        ├── caracterizacion_parametros/                # Etapa 3 + Extra E5: identificación semiautomática y validación cruzada
        │   ├── caracterizacion.py / caracterizar_planta.m
        │   ├── modelo_planta_identificado.mat
        │   ├── csv/                                   # 9 corridas reales (coast-down, u=0.50 ID, u=0.85 VAL x 3)
        │   └── graficas/                              # 4 figuras (300 dpi)
        ├── diseno-controlador-digital/                # Etapa 4: diseño SIMC en Laplace (s) y plano Z + simulación no lineal
        │   ├── diseno.py / disenar_pid.m
        │   ├── condiciones_diseno.json / diseno_pid_resultado.mat
        │   └── graficas/                              # 4 figuras (300 dpi)
        ├── ajuste-controlador/                        # Etapa 5: ajuste experimental P / PI / PID (ganador PID_v3)
        │   ├── ajuste.py / analizar_ajuste.m
        │   ├── ajuste_resultado.mat / resumen_ajuste.csv / tabla_ajuste.tex
        │   ├── csv/                                   # 18 corridas reales (6 configuraciones x 3)
        │   └── graficas/                              # 6 figuras (300 dpi)
        ├── experimentos-finales/                      # Etapa 6: comparativa final OPEN vs PID en V1 y V2
        │   ├── experimentos.py / analizar_finales.m
        │   ├── finales_resultado.mat / resumen_finales.csv / tabla_finales.tex
        │   ├── csv/                                   # 12 corridas reales (V1/V2 x OPEN/PID x 3)
        │   └── graficas/                              # 4 figuras (300 dpi)
        └── puntos_extra/                              # Puntos extra funcionales (+15% total junto a E5)
            ├── e1_antibloqueo_abs/                    # E1 (+5%): lógica antibloqueo simplificada (6 corridas, 3 figs)
            ├── e2_discretizacion_ts/                  # E2 (+3%): Euler vs Tustin y Ts 20/50 ms (9 corridas, 3 figs)
            ├── e3_gain_scheduling/                    # E3 (+3%): control por regiones de velocidad (6 corridas, 3 figs)
            └── e4_rechazo_perturbaciones/             # E4 (+2%): rechazo de perturbaciones físicas (9 corridas, 3 figs)
```

> **Nota sobre el Punto Extra E5 (+2%, Identificación semiautomática):** está implementado directamente en `proyecto_2/matlab/caracterizacion_parametros/` (`caracterizacion.py` + `caracterizar_planta.m`) y es accesible también mediante el alias `e5` en `script_master.py`.

---

## 2. Hardware, pines y calibración (ESP32 clásica)

| Subsistema | Componente | Pin ESP32 | Detalle clave |
| :--- | :--- | :--- | :--- |
| **Motor DC + Driver** | JGB37-520 ($12\;\text{V}$, $600\;\text{RPM}$) + XY-MOS + diodo 1N4006 | `GPIO25` | PWM $20\;\text{kHz}$, 8 bits (`0..255`), fuente externa $12\;\text{V}$ |
| **Freno (actuador)** | Servomotor MG996 ($180^\circ$) con zapata de fricción | `GPIO26` | PWM $50\;\text{Hz}$, 14 bits; `RELEASE = 47°`, `CONTACT = 52°`, `MAX_SAFE = 64°` |
| **Sensor de velocidad** | Sensor óptico reflectivo IR `AD33838` | `GPIO27` | Alimentado a `3V3`; disco $\varnothing 130\;\text{mm}$ ($P = 32$ pulsos/rev) |
| **Botón de inicio** | Pulsador de arranque manual (opcional) | `GPIO32` | `INPUT_PULLDOWN` (activo en `HIGH`) |
| **Botón de parada** | Pulsador de parada de emergencia (opcional) | `GPIO33` | `INPUT_PULLDOWN` (corta `PWM = 0` y libera freno) |
| **Referencia** | Tierra común (`GND`) | `GND` | Unión común ESP32, XY-MOS, servo MG996, sensor IR y fuente auxiliar |

> **Nota sobre puerto auxiliar:** si se conecta un Arduino ATmega por USB únicamente para alimentación auxiliar del banco, `script_master.py` lo detecta, lo etiqueta como `[Arduino / ATmega — omitido]` y selecciona automáticamente el puerto real de la ESP32.

---

## 3. Requisitos previos

1. **Python 3.10+** con `pyserial` instalado:
   ```powershell
   python -m pip install pyserial
   ```
2. **MATLAB** con **Control System Toolbox** disponible en el `PATH` (`matlab -batch ...`).
3. **Firmware cargado en la ESP32:** compilar y subir `proyecto_2/firmware/freno_pid_esp32/freno_pid_esp32.ino` desde Arduino IDE (`ESP32 Dev Module`).
4. **Cerrar el Monitor Serial de Arduino IDE** antes de ejecutar cualquier captura desde Python para que el puerto COM no quede bloqueado.

---

## 4. Cómo ejecutar todo desde una sola terminal (`script_master.py`)

Todos los módulos del proyecto se ejecutan desde **un único directorio**:

```powershell
cd proyecto_2/matlab
```

### 4.1. Paso 1 — Localizar y verificar la ESP32 (en cualquier PC)

```powershell
# Lista los puertos COM, omite el Arduino ATmega y confirma qué puerto responde al firmware ESP32:
python -B script_master.py puerto

# Verifica en vivo los parámetros activos del firmware (pines, servo, sensor, PID y extras):
python -B script_master.py test
```

Si quieres forzar un puerto específico (por ejemplo, en otra computadora), agrega `--port COMx` a cualquier comando (ej. `--port COM5`). Si no pasas `--port`, `script_master.py` detecta la ESP32 automáticamente.

### 4.2. Paso 2 — Modo Menú Interactivo (recomendado para la defensa de 15 min)

Ejecuta sin argumentos:

```powershell
python -B script_master.py
```

Se abrirá un panel interactivo persistente (`master>`) donde puedes:
* Ver en todo momento el **puerto activo**, el número de repeticiones **`N`** (inicia en `N = 1` para demostraciones rápidas) y el **modo de operación**.
* Cambiar parámetros con una tecla sin salir de la terminal:
  * `p` — Detectar o fijar manualmente el puerto COM de la ESP32.
  * `t` — Probar la comunicación en vivo (`info`).
  * `n` — Cambiar el número de repeticiones `N` (ej. `1` en defensa rápida o `3` para promedios completos).
  * `m` — Alternar entre **`HARDWARE + MATLAB`**, **`SOLO MATLAB`** (recalcula sin placa) y **`VER GRAFICAS (0 s)`** (abre instantáneamente las figuras PNG ya generadas).
  * `b` — Crear copia de seguridad manual de todos los resultados finales en `.backup_defensa/`.
  * `r` — Restaurar los resultados originales respaldados al terminar la defensa.
  * `q` — Salir.
* Escribir directamente cualquier módulo (`p3`, `p4`, `p5`, `p6`, `e1`, `e2`, `e3`, `e4`, `e5`), incluso con repeticiones y filtros en la misma línea (ej. `p6 1 --solo V2` o `ver e1`).

### 4.3. Paso 3 — Comandos directos por CLI (referencia completa)

Sintaxis general desde `proyecto_2/matlab>`:

```powershell
python -B script_master.py <comando> [N] [--port COMx] [opciones_del_modulo...]
```

| Comando | Alias | Etapa / Punto | Corridas por `N` | Descripción |
| :--- | :--- | :--- | :---: | :--- |
| `puerto` | `ports`, `esp32` | Utilidad | — | Lista COMs, ignora Arduino ATmega y localiza el puerto exacto de la ESP32 |
| `test` | `info`, `ping` | Utilidad | — | Consulta `info` en vivo en la ESP32 y muestra el estado del firmware |
| `ver <mod>` | `graficas`, `show` | Utilidad | — | Abre en 0 s las gráficas PNG existentes de `<mod>` (`p3`..`p6`, `e1`..`e4` o `todo`) |
| `backup` | — | Protección | — | Respalda los resultados finales actuales de todos los módulos en `.backup_defensa/` |
| `restaurar` | `restore` | Protección | — | Restaura `csv/`, `graficas/`, `.mat`, `.csv`, `.tex` desde `.backup_defensa/` |
| `p3` | `e5`, `caract`, `m1` | **Etapa 3 + E5** | `3*N` | Captura `coast-down`, `u=0.50` (ID) y `u=0.85` (VAL), ajusta modelo y valida |
| `p4` | `diseno`, `m2` | **Etapa 4** | Solo MATLAB | Calcula PID SIMC, polos/ceros en Laplace ($s$) y plano $Z$, y simulación no lineal |
| `p5` | `ajuste` | **Etapa 5** | `3*N` | Captura `P`, `PI`, `PID` (o variante con `--solo`) y genera comparativa + ganador |
| `p6` | `final`, `finales` | **Etapa 6** | `4*N` | Compara `OPEN` vs `PID` en dos velocidades (`V1` y `V2`) con métricas y tablas |
| `e1` | `abs` | **Extra E1 (+5%)** | `2*N` | `ABS_OFF` vs `ABS_ON` con umbrales calibrados (`r_ref=55`, `on=35`, `off=20`) |
| `e2` | `disc`, `ts` | **Extra E2 (+3%)** | `3*N` | Compara `20ms_EULER`, `20ms_TUSTIN` y `50ms_EULER` (plano $Z$ + hardware) |
| `e3` | `gs` | **Extra E3 (+3%)** | `2*N` | `GS_OFF` vs `GS_ON` (Gain Scheduling en baja velocidad $\omega \le 18\;\text{rad/s}$) |
| `e4` | `pert` | **Extra E4 (+2%)** | `3*N` | `PID_NORMAL` vs `PID_PERT` vs `OPEN_PERT` (pulso físico `+0.45` en `[250..550] ms`) |

### 4.4. Ejemplos listos para copiar y pegar

```powershell
# --- Verificación rápida antes de iniciar la defensa ---
python -B script_master.py puerto
python -B script_master.py test
python -B script_master.py backup

# --- Demostraciones rápidas en vivo (N = 1 repetición) ---
python -B script_master.py p3 1                     # Etapa 3 + E5 (3 corridas + MATLAB)
python -B script_master.py p4                       # Etapa 4 (solo MATLAB, ~10 s)
python -B script_master.py p5 1 --solo PID_v3       # Etapa 5: prueba rápida del controlador ganador
python -B script_master.py p6 1 --solo V2           # Etapa 6: OPEN vs PID en V2 (2 corridas)
python -B script_master.py e1 1                     # Extra E1: ABS OFF vs ON (2 corridas)
python -B script_master.py e2 1                     # Extra E2: Euler/Tustin y 20/50 ms (3 corridas)
python -B script_master.py e3 1                     # Extra E3: Gain Scheduling OFF vs ON (2 corridas)
python -B script_master.py e4 1                     # Extra E4: Perturbaciones PID vs OPEN (3 corridas)

# --- Corridas completas de 3 repeticiones (ej. forzando puerto COM5) ---
python -B script_master.py p6 3 --port COM5
python -B script_master.py e1 3 --port COM5

# --- Recalcular métricas y gráficas en MATLAB sin conectar la ESP32 ---
python -B script_master.py p6 --solo-matlab
python -B script_master.py e4 --solo-matlab

# --- Abrir gráficas ya generadas al instante (0 s) ---
python -B script_master.py ver p6
python -B script_master.py ver todo

# --- Restaurar todos los CSV/gráficas originales de 3 repeticiones al finalizar ---
python -B script_master.py restaurar
```

### 4.5. Protección automática de los resultados de 3 repeticiones

Antes de sobrescribir cualquier módulo durante una captura en vivo, `script_master.py` crea automáticamente (una sola vez por módulo) un respaldo en `proyecto_2/matlab/.backup_defensa/<modulo>/` (ignorado por Git). Así puedes ejecutar demos en vivo con `N = 1` sin perder tus corridas finales de 3 repeticiones, y restaurar todo con `python -B script_master.py restaurar`. Si prefieres omitir el respaldo en una corrida puntual, agrega `--sin-backup`.

> Cada subcarpeta (`caracterizacion_parametros/`, `diseno-controlador-digital/`, `ajuste-controlador/`, `experimentos-finales/` y `puntos_extra/e1..e4/`) también puede ejecutarse directamente de forma independiente si se desea.

---

## 5. Resumen de resultados experimentales verificados (hardware real)

| Módulo | Configuración / Métrica principal | Resultado experimental (N = 3 reps) |
| :--- | :--- | :--- |
| **Etapa 3 + E5** | Modelo local FOPDT con promediado de ensamble | $a = 0$, $c_0 = 19{,}83\;\text{rad/s}^2$, $K_b/J = 35{,}59$, $L = 0{,}248\;\text{s}$; $R^2_{\text{ID}} = 0{,}9889$, $R^2_{\text{VAL}} = 0{,}9255$ |
| **Etapa 4** | Diseño inicial SIMC ($T_s = 20\;\text{ms}$) | $K_p = 0{,}03540$, $K_i = 0{,}01275$, $K_d = 0{,}00132$, $T_f = 0{,}06\;\text{s}$; $r_{\text{ref}} = 34{,}778\;\text{rad/s}^2$, $u_{\text{open}} = 0{,}42$ |
| **Etapa 5** | Controlador ganador `PID_v3` | $K_p = 0{,}03540$, $K_i = 0{,}02500$, $K_d = 0{,}00060$, $T_f = 0{,}10\;\text{s}$; `RMSE = 3.70 ± 0.38 rad/s`, $\max\|z\| = 0{,}9855 < 1$ |
| **Etapa 6** | `OPEN` vs `PID` en `V1` (`PWM=190`) y `V2` (`PWM=255`) | `V1`: `RMSE` baja `3.88 -> 2.90 rad/s` (−25%); `V2`: `3.88 ± 2.09 -> 3.81 ± 0.77 rad/s` (−63% dispersión) |
| **Extra E1** | Antibloqueo simplificado (`r_ref=55`, `on=35/off=20`) | $\alpha_{\text{filt,max}}$ baja `123.4 ± 42.5 -> 106.3 ± 19.9 rad/s²` (−14% pico, −53% $\sigma$) |
| **Extra E2** | `20ms_EULER` vs `20ms_TUSTIN` vs `50ms_EULER` | `RMSE`: `3.72 ± 0.50` vs `4.74 ± 0.66` vs `6.05 ± 0.48 rad/s` (todos estables, $\max\|z\| < 1$) |
| **Extra E3** | Gain Scheduling ($\omega_{\text{th}} = 18\;\text{rad/s}$) | `TV_u` en baja velocidad baja `0.63 -> 0.41` (−35% *chattering*); $\sigma(t_f)$ baja `0.13 -> 0.05 s` (−65%) |
| **Extra E4** | Perturbación física (`[250..550] ms`, `du = +0.45`) | `PID_PERT` recupera `RMSE_post = 2.80` (vs `2.79` normal) y vence a `OPEN_PERT` (`RMSE` `3.96` vs `5.01 rad/s`) |

---

## 6. Protocolo serial y contratos CSV (ESP32 ↔ PC)

* **Comandos ESP32 (`115200` baudios, terminador `\n`):**
  * `step <pwm_ini> <u_freno> <spinup_ms> <pre_ms> <dur_ms>` — ensayo a lazo abierto (CSV de 9 columnas).
  * `runpid <pwm_ini> <spinup_ms> <pre_ms> <dur_ms>` — ensayo a lazo cerrado con PID en `rad/s` (CSV de 15 columnas).
  * `pid <kp> <ki> <kd> <tf>` y `ref <rate_rad_s2> <w_stop_rad_s>` — configuración en caliente de ganancias y rampa.
  * `cfg p <n> | mp <us> | win <ms>` — configuración del sensor óptico IR en caliente.
  * `abs off | on <a_on> <a_off> <factor>` — activa/configura la lógica antibloqueo simplificada (E1).
  * `ts <10..200>` y `disc euler | tustin` — cambia periodo de muestreo y discretización del PID (E2).
  * `gs off | on <w_th> <kp_low> <ki_low> <kd_low>` — activa/configura Gain Scheduling en baja velocidad (E3).
  * `pert off | on <t1_ms> <t2_ms> <du>` — inyecta perturbación física reproducible acotada en el servo (E4).
  * `info` — imprime parámetros activos; `x` — parada de emergencia inmediata (`motor_pwm = 0`, freno liberado).
* **Contratos de columnas CSV:**
  * **`step` (9 cols):** `t_ms,phase,motor_pwm,u_brake,servo_deg,rpm_raw,rpm_filt,rad_s,pulses`
  * **`runpid` (15 cols):** `t_ms,phase,ctrl_mode,motor_pwm,w_ref,w_meas,w_raw,error,u_brake,p_term,i_term,d_term,servo_deg,pulses,flags`
  * **`flags` (máscara de bits):** bit `0` (`1`) `u = 0`; bit `1` (`2`) `u = 1`; bit `2` (`4`) ABS activo; bit `3` (`8`) Gain Scheduling activo; bit `4` (`16`) *anti-windup* por *clamping*.
