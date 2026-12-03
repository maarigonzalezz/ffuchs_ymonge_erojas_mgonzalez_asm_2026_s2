"""Control maestro centralizado para la defensa en vivo — Proyecto Grupal 2 (ABS).

Ejecutar desde: proyecto_2/matlab>
  python -B script_master.py                    # Menu interactivo en una sola terminal
  python -B script_master.py puerto             # Detecta e imprime el puerto COM de la ESP32
  python -B script_master.py test               # Verifica comunicacion en vivo (comando 'info')
  python -B script_master.py p3 1               # Etapa 3 + Extra E5 (1 trio en vivo)
  python -B script_master.py p4                 # Etapa 4 (diseno Laplace s / plano Z)
  python -B script_master.py p5 1 --solo PID_v3 # Etapa 5 (ajuste experimental)
  python -B script_master.py p6 1 --solo V2     # Etapa 6 (OPEN vs PID en V2, rapido)
  python -B script_master.py e1 1               # Extra E1 (antibloqueo simplificado)
  python -B script_master.py e2 1               # Extra E2 (Euler vs Tustin y Ts 20/50 ms)
  python -B script_master.py e3 1               # Extra E3 (Gain Scheduling)
  python -B script_master.py e4 1               # Extra E4 (Rechazo de perturbaciones)
  python -B script_master.py ver p6             # Abre graficas existentes de Etapa 6 en 0 s
  python -B script_master.py backup             # Respalda resultados actuales de todos los modulos
  python -B script_master.py restaurar          # Restaura el respaldo original tras la defensa

Opciones globales utiles:
  --port COM3         Forzar puerto serial (por defecto detecta automaticamente la ESP32)
  --solo-matlab       No captura hardware; recalcula metricas y graficas en MATLAB
  --no-open           No abre las imagenes al terminar
  --sin-backup        Omitir respaldo automatico previo a una corrida en vivo
  --sin-probe         En 'puerto', listar solo por metadatos USB sin consultar 'info'
"""
from __future__ import annotations

from dataclasses import dataclass
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import time


MATLAB_DIR = Path(__file__).resolve().parent
BACKUP_ROOT = MATLAB_DIR / ".backup_defensa"

# VIDs/PIDs conocidos para distinguir ESP32 del Arduino ATmega de alimentacion
ESP32_VIDS = {0x10C4, 0x303A, 0x0403}  # Silicon Labs CP210x, Espressif, FTDI
ARDUINO_VIDS = {0x2341, 0x2A03}        # Arduino SA / dog hunter
WCH_VID = 0x1A86                       # CH340 / CH9102 (puede ser ESP32 o clon Arduino)
ESP32_WCH_PIDS = {0x55D4, 0x55D3}      # CH9102 / CH343 (muy comunes en ESP32)


@dataclass(frozen=True)
class ModuloSpec:
    clave: str
    aliases: tuple[str, ...]
    titulo: str
    subruta_script: str
    subruta_dir: str
    usa_hardware: bool
    acepta_n: bool
    corridas_por_n: int
    args_defecto: tuple[str, ...] = ()
    args_siempre: tuple[str, ...] = ()
    figuras_clave: tuple[str, ...] = ()


MODULOS: tuple[ModuloSpec, ...] = (
    ModuloSpec(
        clave="p3",
        aliases=("e5", "caract", "m1", "etapa3"),
        titulo="Etapa 3 + Extra E5 — Caracterizacion automatizada de la planta",
        subruta_script="caracterizacion_parametros/caracterizacion.py",
        subruta_dir="caracterizacion_parametros",
        usa_hardware=True,
        acepta_n=True,
        corridas_por_n=3,
        args_defecto=(),
        # Mantiene p3 estrictamente en Etapa 3 (p4 se ejecuta por separado en su turno)
        args_siempre=("--sin-pid",),
        figuras_clave=(
            "fig2_respuesta_escalon_identificacion.png",
            "fig4_polos_y_muestreo.png",
            "fig1_ensayos_lazo_abierto.png",
        ),
    ),
    ModuloSpec(
        clave="p4",
        aliases=("diseno", "m2", "etapa4"),
        titulo="Etapa 4 — Diseno PID digital (Laplace s y plano Z)",
        subruta_script="diseno-controlador-digital/diseno.py",
        subruta_dir="diseno-controlador-digital",
        usa_hardware=False,
        acepta_n=False,
        corridas_por_n=0,
        args_defecto=(),
        figuras_clave=(
            "fig1_polos_ceros_laplace_s.png",
            "fig2_polos_ceros_plano_z.png",
            "fig4_simulacion_pid_lazo_cerrado.png",
        ),
    ),
    ModuloSpec(
        clave="p5",
        aliases=("ajuste", "etapa5"),
        titulo="Etapa 5 — Ajuste experimental P / PI / PID",
        subruta_script="ajuste-controlador/ajuste.py",
        subruta_dir="ajuste-controlador",
        usa_hardware=True,
        acepta_n=True,
        corridas_por_n=3,
        args_defecto=(),
        figuras_clave=(
            "fig1_comparacion_ajuste.png",
            "fig2_metricas_ajuste.png",
            "fig5_ganador_limpio.png",
            "fig6_laplace_ganador.png",
        ),
    ),
    ModuloSpec(
        clave="p6",
        aliases=("final", "finales", "etapa6"),
        titulo="Etapa 6 — Experimentos finales OPEN vs PID (V1 y V2)",
        subruta_script="experimentos-finales/experimentos.py",
        subruta_dir="experimentos-finales",
        usa_hardware=True,
        acepta_n=True,
        corridas_por_n=4,
        args_defecto=(),
        figuras_clave=(
            "fig3_metricas_open_vs_pid.png",
            "fig1_comparacion_v1_baja.png",
            "fig2_comparacion_v2_alta.png",
        ),
    ),
    ModuloSpec(
        clave="e1",
        aliases=("abs",),
        titulo="Extra E1 — Logica antibloqueo simplificada (ABS)",
        subruta_script="puntos_extra/e1_antibloqueo_abs/abs_exp.py",
        subruta_dir="puntos_extra/e1_antibloqueo_abs",
        usa_hardware=True,
        acepta_n=True,
        corridas_por_n=2,
        # Parametros calibrados ganadores de E1 (se omiten si el usuario los sobreescribe)
        args_defecto=("--r-ref", "55.0", "--alpha-on", "35.0", "--alpha-off", "20.0"),
        figuras_clave=(
            "fig1_abs_comparacion.png",
            "fig2_abs_metricas.png",
            "fig3_abs_detalle_corridas.png",
        ),
    ),
    ModuloSpec(
        clave="e2",
        aliases=("disc", "ts"),
        titulo="Extra E2 — Discretizaciones (Euler/Tustin) y Ts (20/50 ms)",
        subruta_script="puntos_extra/e2_discretizacion_ts/disc_ts.py",
        subruta_dir="puntos_extra/e2_discretizacion_ts",
        usa_hardware=True,
        acepta_n=True,
        corridas_por_n=3,
        args_defecto=(),
        figuras_clave=(
            "fig1_estabilidad_plano_z_e2.png",
            "fig2_desempeno_experimental_e2.png",
            "fig3_metricas_e2.png",
        ),
    ),
    ModuloSpec(
        clave="e3",
        aliases=("gs",),
        titulo="Extra E3 — Control por regiones / Gain Scheduling",
        subruta_script="puntos_extra/e3_gain_scheduling/gs_exp.py",
        subruta_dir="puntos_extra/e3_gain_scheduling",
        usa_hardware=True,
        acepta_n=True,
        corridas_por_n=2,
        args_defecto=(),
        figuras_clave=(
            "fig1_gs_comparacion.png",
            "fig2_gs_metricas.png",
            "fig3_gs_componentes_regiones.png",
        ),
    ),
    ModuloSpec(
        clave="e4",
        aliases=("pert",),
        titulo="Extra E4 — Rechazo de perturbaciones reproducibles",
        subruta_script="puntos_extra/e4_rechazo_perturbaciones/pert_exp.py",
        subruta_dir="puntos_extra/e4_rechazo_perturbaciones",
        usa_hardware=True,
        acepta_n=True,
        corridas_por_n=3,
        args_defecto=(),
        figuras_clave=(
            "fig1_pert_comparacion.png",
            "fig2_pert_metricas.png",
            "fig3_pert_repeticiones.png",
        ),
    ),
)

INDICE_MODULOS: dict[str, ModuloSpec] = {}
for _m in MODULOS:
    INDICE_MODULOS[_m.clave] = _m
    for _al in _m.aliases:
        INDICE_MODULOS[_al] = _m


# ---------------------------------------------------------------------------
#  Deteccion y prueba de puerto serial de la ESP32
# ---------------------------------------------------------------------------

def _importar_pyserial():
    try:
        import serial  # type: ignore
        from serial.tools import list_ports  # type: ignore
        return serial, list_ports
    except ImportError as exc:
        raise RuntimeError(
            "Falta pyserial. Instalalo con: python -m pip install pyserial"
        ) from exc


def _clasificar_puerto_usb(info) -> tuple[int, str]:
    """Asigna puntaje de probabilidad de ser ESP32 y etiqueta legible."""
    desc = (info.description or "").lower()
    manuf = (info.manufacturer or "").lower()
    hwid = (info.hwid or "").lower()
    texto = f"{desc} {manuf} {hwid}"
    vid = info.vid
    pid = info.pid

    if "bluetooth" in texto or "bthenum" in texto:
        return -100, "Bluetooth (ignorar)"
    if vid in ARDUINO_VIDS or any(k in texto for k in ("arduino", "atmega", "genuino")):
        return -20, "Arduino / ATmega (alimentacion)"
    if vid == 0x10C4 or "cp210" in texto or "silicon labs" in texto:
        return 100, "ESP32 (CP210x Silicon Labs)"
    if vid == 0x303A or "espressif" in texto or "esp32" in texto:
        return 100, "ESP32 (USB nativo Espressif)"
    if vid == WCH_VID and pid in ESP32_WCH_PIDS:
        return 90, "ESP32 (CH9102/CH343)"
    if vid == 0x0403 or "ftdi" in texto:
        return 70, "Adaptador UART FTDI (posible ESP32)"
    if vid == WCH_VID or "ch340" in texto or "ch341" in texto:
        return 50, "CH340 (ESP32 o Arduino clon — verificar con probe)"
    if "usb" in texto or "uart" in texto or "serial" in texto:
        return 20, "Puerto serial USB generico"
    return 0, "Puerto COM sistema"


def _sondear_firmware_esp32(port_name: str, baud: int = 115200) -> tuple[bool, list[str], str]:
    """Abre el puerto, envia 'info' y verifica si responde nuestro firmware ESP32.

    Devuelve: (es_nuestra_esp32, lineas_respuesta, estado_error)
    """
    serial, _ = _importar_pyserial()
    try:
        ser = serial.Serial()
        ser.port = port_name
        ser.baudrate = baud
        ser.timeout = 0.15
        ser.write_timeout = 0.5
        # Evita reset innecesario en placas que respetan DTR/RTS
        ser.dtr = False
        ser.rts = False
        ser.open()
    except Exception as exc:
        msg = str(exc)
        if "Access is denied" in msg or "PermissionError" in msg or "ocupado" in msg.lower():
            return False, [], "OCUPADO (cierra Monitor Serial de Arduino IDE)"
        return False, [], f"no accesible ({msg})"

    try:
        def _leer_durante(seg: float) -> list[str]:
            out: list[str] = []
            fin = time.monotonic() + seg
            while time.monotonic() < fin:
                raw = ser.readline()
                if not raw:
                    continue
                txt = raw.decode("ascii", errors="ignore").strip()
                if txt:
                    out.append(txt)
            return out

        def _es_firma_valida(lineas: list[str]) -> bool:
            unido = "\n".join(lineas)
            marcadores = (
                "Pines: motor=GPIO",
                "planta_lazo_abierto (ESP32)",
                "Extras: ABS=",
                "Servo: RELEASE=",
            )
            return sum(1 for m in marcadores if m in unido) >= 2

        # Intento 1: consulta rapida (si la ESP32 ya estaba despierta)
        time.sleep(0.15)
        ser.reset_input_buffer()
        ser.write(b"info\n")
        ser.flush()
        lineas = _leer_durante(0.45)
        if _es_firma_valida(lineas):
            return True, lineas, ""

        # Intento 2: esperar arranque completo si el driver reinicio la ESP32
        extra_boot = _leer_durante(1.35)
        if _es_firma_valida(lineas + extra_boot):
            # Solicita 'info' limpio tras banner de arranque
            ser.reset_input_buffer()
            ser.write(b"info\n")
            ser.flush()
            info_limpio = _leer_durante(0.45)
            return True, (info_limpio if info_limpio else lineas + extra_boot), ""

        ser.reset_input_buffer()
        ser.write(b"info\n")
        ser.flush()
        lineas2 = _leer_durante(0.55)
        todas = lineas + extra_boot + lineas2
        if _es_firma_valida(todas):
            return True, lineas2 if lineas2 else todas, ""
        return False, todas, "no responde al firmware del proyecto"
    except Exception as exc:
        return False, [], f"error serial ({exc})"
    finally:
        try:
            ser.close()
        except Exception:
            pass


def detectar_esp32(
    baud: int = 115200,
    hacer_probe: bool = True,
    imprimir_tabla: bool = True,
) -> tuple[str | None, list[str]]:
    """Lista puertos seriales y localiza el puerto exacto de la ESP32 del proyecto."""
    _, list_ports = _importar_pyserial()
    puertos = list(list_ports.comports())
    if not puertos:
        if imprimir_tabla:
            print("[!] No se detecto ningun puerto COM conectado.")
        return None, []

    clasificados = []
    for p in puertos:
        puntaje, etiqueta = _clasificar_puerto_usb(p)
        clasificados.append((puntaje, etiqueta, p))
    clasificados.sort(key=lambda x: x[0], reverse=True)

    puerto_confirmado: str | None = None
    info_confirmada: list[str] = []
    candidato_usb: str | None = None
    filas_reporte: list[tuple[str, str, str, str]] = []

    for puntaje, etiqueta, p in clasificados:
        vid_pid = f"{p.vid:04X}:{p.pid:04X}" if (p.vid is not None and p.pid is not None) else "----:----"
        estado = etiqueta
        if puntaje >= 50 and candidato_usb is None:
            candidato_usb = p.device

        if hacer_probe and puntaje >= 0 and puerto_confirmado is None:
            ok, lineas, err = _sondear_firmware_esp32(p.device, baud=baud)
            if ok:
                puerto_confirmado = p.device
                info_confirmada = lineas
                estado = ">>> ESP32 DEL PROYECTO CONFIRMADA (firmware OK) <<<"
            elif err:
                estado = f"{etiqueta} [{err}]"
        elif puntaje < 0:
            estado = f"{etiqueta} [omitido]"

        filas_reporte.append((p.device, vid_pid, p.description or "-", estado))

    if imprimir_tabla:
        print("\n================================================================================")
        print("  DETECCION DE PUERTO SERIAL — ESP32 vs ARDUINO/OTROS")
        print("================================================================================")
        print(f"  {'Puerto':<8} {'VID:PID':<10} {'Descripcion':<34} {'Diagnostico'}")
        print("  " + "-" * 76)
        for dev, vp, desc, est in filas_reporte:
            desc_corta = desc if len(desc) <= 33 else desc[:30] + "..."
            print(f"  {dev:<8} {vp:<10} {desc_corta:<34} {est}")
        print("================================================================================")

        if puerto_confirmado:
            print(f"\n  [OK] ESP32 localizada y verificada en:  {puerto_confirmado}\n")
        elif candidato_usb and not hacer_probe:
            print(f"\n  [OK] ESP32 sugerida por USB en:  {candidato_usb} (sin probe)\n")
        elif candidato_usb:
            print(
                f"\n  [!] Se detecto posible ESP32 en {candidato_usb}, pero no respondio a 'info'.\n"
                "      Verifica que el Monitor Serial de Arduino IDE este CERRADO y la placa encendida.\n"
            )
        else:
            print("\n  [!] No se detecto la ESP32. Conecta el cable USB de la ESP32 y vuelve a intentar.\n")

    if puerto_confirmado:
        return puerto_confirmado, info_confirmada
    if not hacer_probe and candidato_usb:
        return candidato_usb, []
    return None, []


def probar_conexion_esp32(puerto: str | None, baud: int = 115200) -> str | None:
    """Consulta 'info' en la ESP32 y muestra el estado actual del firmware."""
    if not puerto or puerto.lower() == "auto":
        puerto, lineas = detectar_esp32(baud=baud, hacer_probe=True, imprimir_tabla=True)
        if not puerto:
            return None
    else:
        print(f"\nConsultando firmware en {puerto} ({baud} baudios)...")
        ok, lineas, err = _sondear_firmware_esp32(puerto, baud=baud)
        if not ok:
            print(f"[!] Error en {puerto}: {err}")
            return None

    print(f"--- Estado en vivo del firmware ({puerto}) ---")
    for ln in lineas:
        if ln.startswith(("Pines:", "Servo:", "Sensor:", "PID:", "Ref:", "Extras:")):
            print("  " + ln)
    print("----------------------------------------------\n")
    return puerto


# ---------------------------------------------------------------------------
#  Proteccion de resultados finales (Backup / Restaurar) y visor rapido (0 s)
# ---------------------------------------------------------------------------

def _elementos_respaldables(mod_dir: Path) -> list[Path]:
    items: list[Path] = []
    for sub in ("csv", "graficas"):
        p = mod_dir / sub
        if p.is_dir():
            items.append(p)
    for ext in ("*.mat", "*.csv", "*.tex", "*.json"):
        for f in mod_dir.glob(ext):
            if f.is_file():
                items.append(f)
    return items


def respaldar_modulo(spec: ModuloSpec, forzar: bool = False, silencioso_si_existe: bool = False) -> bool:
    """Crea una instantanea unica de los resultados de un modulo en .backup_defensa/."""
    mod_dir = MATLAB_DIR / spec.subruta_dir
    if not mod_dir.is_dir():
        return False
    destino = BACKUP_ROOT / spec.clave
    if destino.exists():
        if not forzar:
            if not silencioso_si_existe:
                print(f"  [Backup] Ya existe respaldo previo para '{spec.clave}' (se conserva intacto).")
            return False
        shutil.rmtree(destino)

    elementos = _elementos_respaldables(mod_dir)
    if not elementos:
        return False

    destino.mkdir(parents=True, exist_ok=True)
    for item in elementos:
        target = destino / item.name
        if item.is_dir():
            shutil.copytree(item, target)
        else:
            shutil.copy2(item, target)
    print(f"  [Backup OK] Resultados originales de '{spec.clave}' protegidos en .backup_defensa/{spec.clave}/")
    return True


def respaldar_todos(forzar: bool = False) -> None:
    print("\nCreando respaldo de resultados finales en .backup_defensa/ ...")
    creados = 0
    for spec in MODULOS:
        if respaldar_modulo(spec, forzar=forzar, silencioso_si_existe=False):
            creados += 1
    if creados == 0:
        print("  Todos los modulos ya estaban respaldados (usa --forzar si deseas actualizar la copia).")
    else:
        print(f"  Listo: {creados} modulo(s) respaldados. Usa 'restaurar' al terminar la defensa.\n")


def restaurar_modulo(spec: ModuloSpec) -> bool:
    origen = BACKUP_ROOT / spec.clave
    if not origen.is_dir():
        print(f"  [!] No existe respaldo guardado para '{spec.clave}'.")
        return False
    mod_dir = MATLAB_DIR / spec.subruta_dir
    mod_dir.mkdir(parents=True, exist_ok=True)

    for item in origen.iterdir():
        dest = mod_dir / item.name
        if item.is_dir():
            if dest.exists():
                shutil.rmtree(dest)
            shutil.copytree(item, dest)
        else:
            shutil.copy2(item, dest)
    print(f"  [Restaurado] '{spec.clave}' ({spec.subruta_dir}) devuelto a sus resultados originales.")
    return True


def restaurar_modulos(objetivo: str = "") -> None:
    if not BACKUP_ROOT.is_dir():
        print("\n[!] No existe la carpeta .backup_defensa/. No hay respaldos por restaurar.\n")
        return
    if objetivo and objetivo.lower() not in ("todo", "all"):
        spec = INDICE_MODULOS.get(objetivo.lower())
        if spec is None:
            print(f"[!] Modulo desconocido para restaurar: '{objetivo}'.")
            return
        restaurar_modulo(spec)
        return

    print("\nRestaurando todos los modulos respaldados desde .backup_defensa/ ...")
    count = 0
    for spec in MODULOS:
        if (BACKUP_ROOT / spec.clave).is_dir():
            if restaurar_modulo(spec):
                count += 1
    if count == 0:
        print("  No se encontraron modulos respaldados.")
    else:
        print(f"  Listo: {count} modulo(s) restaurados con sus corridas originales.\n")


def _abrir_archivo(ruta: Path) -> None:
    if not ruta.exists():
        return
    try:
        if sys.platform.startswith("win"):
            os.startfile(str(ruta))  # type: ignore[attr-defined]
        elif sys.platform == "darwin":
            subprocess.Popen(["open", str(ruta)])
        else:
            subprocess.Popen(["xdg-open", str(ruta)])
    except OSError as exc:
        print(f"  [!] No se pudo abrir {ruta.name}: {exc}")


def ver_graficas(objetivo: str) -> None:
    """Abre instantaneamente (0 s) las graficas PNG ya generadas sin correr hardware/MATLAB."""
    obj = objetivo.strip().lower()
    if obj in ("todo", "all"):
        print("\nAbriendo la grafica principal de cada modulo...")
        for spec in MODULOS:
            gdir = MATLAB_DIR / spec.subruta_dir / "graficas"
            if spec.figuras_clave:
                p = gdir / spec.figuras_clave[0]
                if p.is_file():
                    print(f"  [{spec.clave}] {p.name}")
                    _abrir_archivo(p)
        return

    spec = INDICE_MODULOS.get(obj)
    if spec is None:
        print(f"[!] Modulo desconocido: '{objetivo}'. Usa: p3, p4, p5, p6, e1, e2, e3, e4 o todo.")
        return

    gdir = MATLAB_DIR / spec.subruta_dir / "graficas"
    if not gdir.is_dir():
        print(f"[!] No existe la carpeta de graficas: {gdir}")
        return

    pngs = sorted(gdir.glob("*.png"))
    if not pngs:
        print(f"[!] No hay archivos PNG en: {gdir}")
        return

    # Prioriza figuras clave y lista todas
    ordenadas: list[Path] = []
    vistas: set[str] = set()
    for nombre in spec.figuras_clave:
        cand = gdir / nombre
        if cand.is_file():
            ordenadas.append(cand)
            vistas.add(cand.name)
    for p in pngs:
        if p.name not in vistas:
            ordenadas.append(p)

    print(f"\n[{spec.clave.upper()}] Abriendo {len(ordenadas)} grafica(s) en {gdir}:")
    for p in ordenadas:
        print(f"  - {p.name}")
        _abrir_archivo(p)


# ---------------------------------------------------------------------------
#  Ejecucion unificada de modulos
# ---------------------------------------------------------------------------

def _contiene_flag(args: list[str], flag: str) -> bool:
    for a in args:
        if a == flag or a.startswith(flag + "="):
            return True
    return False


def _extraer_flag_valor(args: list[str], flag: str) -> tuple[str | None, list[str]]:
    """Extrae --flag VALOR (o --flag=VALOR) y retorna (valor, resto_args)."""
    resto: list[str] = []
    valor: str | None = None
    i = 0
    while i < len(args):
        a = args[i]
        if a == flag and i + 1 < len(args):
            valor = args[i + 1]
            i += 2
            continue
        if a.startswith(flag + "="):
            valor = a.split("=", 1)[1]
            i += 1
            continue
        resto.append(a)
        i += 1
    return valor, resto


def _extraer_flag_bool(args: list[str], flag: str) -> tuple[bool, list[str]]:
    presente = False
    resto: list[str] = []
    for a in args:
        if a == flag:
            presente = True
        else:
            resto.append(a)
    return presente, resto


def ejecutar_modulo(
    spec: ModuloSpec,
    n_reps: int | None,
    puerto: str | None,
    extra_args: list[str],
    solo_matlab: bool = False,
    sin_backup: bool = False,
) -> int:
    script_path = MATLAB_DIR / spec.subruta_script
    if not script_path.is_file():
        print(f"[!] No se encontro el script: {script_path}")
        return 1

    # Copia args para no mutar lista externa
    extras = list(extra_args)
    if solo_matlab and not _contiene_flag(extras, "--solo-matlab") and spec.usa_hardware:
        extras.append("--solo-matlab")

    es_solo_matlab = (not spec.usa_hardware) or _contiene_flag(extras, "--solo-matlab")

    # Resuelve puerto automaticamente si la corrida usa hardware
    puerto_final = puerto
    if not es_solo_matlab:
        if not puerto_final or puerto_final.lower() == "auto":
            print("\nBuscando ESP32 automaticamente...")
            puerto_final, _ = detectar_esp32(hacer_probe=True, imprimir_tabla=True)
            if not puerto_final:
                print("[!] No se pudo detectar la ESP32. Pasa --port COMx manualmente o revisa la conexion.")
                return 2

    # Proteccion automatica (instantanea unica) antes de modificar datos/graficas de p4 o corridas en vivo
    if not sin_backup and (not es_solo_matlab or not spec.usa_hardware):
        respaldar_modulo(spec, forzar=False, silencioso_si_existe=True)

    cmd = [sys.executable, "-B", str(script_path)]

    # Repeticiones N
    if spec.acepta_n and not es_solo_matlab:
        n_val = 3 if n_reps is None else n_reps
        if n_val < 1:
            print("[!] El numero de repeticiones N debe ser >= 1.")
            return 2
        cmd.append(str(n_val))

    # Puerto serial
    if not es_solo_matlab and puerto_final and not _contiene_flag(extras, "--port"):
        cmd.extend(["--port", puerto_final])

    # Flags que siempre aplican al modulo (ej. --sin-pid en p3 para no disparar p4)
    for tok in spec.args_siempre:
        if not _contiene_flag(extras, tok):
            cmd.append(tok)

    # Defaults calibrados propios del modulo (ej. E1 con r_ref=55, alpha_on=35, alpha_off=20)
    if spec.args_defecto and not es_solo_matlab:
        i = 0
        while i < len(spec.args_defecto):
            tok = spec.args_defecto[i]
            if tok.startswith("--") and i + 1 < len(spec.args_defecto) and not spec.args_defecto[i + 1].startswith("--"):
                if not _contiene_flag(extras, tok):
                    cmd.extend([tok, spec.args_defecto[i + 1]])
                i += 2
            else:
                if not _contiene_flag(extras, tok):
                    cmd.append(tok)
                i += 1

    cmd.extend(extras)

    print("\n================================================================================")
    print(f"  [{spec.clave.upper()}] {spec.titulo}")
    print(f"  Comando: {' '.join(cmd)}")
    print("================================================================================")

    t0 = time.monotonic()
    res = subprocess.run(cmd, cwd=str(script_path.parent))
    dt = time.monotonic() - t0
    if res.returncode == 0:
        print(f"\n[OK] '{spec.clave}' finalizado en {dt:.1f} s.")
    else:
        print(f"\n[!] '{spec.clave}' termino con codigo de error {res.returncode} ({dt:.1f} s).")
    return res.returncode


# ---------------------------------------------------------------------------
#  Ayuda CLI y Menu Interactivo para Defensa (15 min)
# ---------------------------------------------------------------------------

def imprimir_ayuda() -> None:
    print(
        """
================================================================================
  SCRIPT MASTER — DEFENSA PROYECTO 2 (CONTROL DE FRENADO ABS — ESP32)
  Ejecutar desde: proyecto_2/matlab>
================================================================================
  UTILIDADES:
    puerto [--sin-probe]        Detecta e imprime el COM exacto de la ESP32
    test [--port COMx]          Consulta 'info' en vivo en la ESP32
    ver <modulo|todo>           Abre graficas ya generadas en 0 s (ej: ver p6)
    backup [--forzar]           Respalda los resultados finales en .backup_defensa/
    restaurar [modulo]          Restaura los resultados originales respaldados

  PROYECTO BASE (Etapas 3 a 6):
    p3 [N] [--port COMx]        Etapa 3 + Extra E5: Caracterizacion automatizada
    p4                          Etapa 4: Diseno PID (Laplace s y plano Z, MATLAB)
    p5 [N] [--port COMx]        Etapa 5: Ajuste experimental (P / PI / PID)
    p6 [N] [--port COMx]        Etapa 6: Experimentos finales (OPEN vs PID, V1/V2)

  PUNTOS EXTRA:
    e1 [N] [--port COMx]        Extra E1: Antibloqueo simplificado (ABS)
    e2 [N] [--port COMx]        Extra E2: Euler vs Tustin y Ts 20/50 ms
    e3 [N] [--port COMx]        Extra E3: Gain Scheduling por velocidad
    e4 [N] [--port COMx]        Extra E4: Rechazo de perturbaciones
    e5 [N] [--port COMx]        Alias de p3 (Identificacion semiautomatica)

  EJEMPLOS RAPIDOS PARA DEFENSA (15 MIN):
    python -B script_master.py                     -> Abre menu interactivo
    python -B script_master.py puerto              -> Localiza el puerto ESP32
    python -B script_master.py p6 1 --solo V2      -> Demo rapida OPEN vs PID (2 corridas)
    python -B script_master.py e1 1                -> Demo rapida ABS OFF vs ON (2 corridas)
    python -B script_master.py e4 1 --port COM4    -> Perturbaciones en COM4 (3 corridas)
    python -B script_master.py p6 --solo-matlab    -> Recalcula MATLAB sin hardware
    python -B script_master.py ver e1              -> Abre graficas de E1 al instante
    python -B script_master.py restaurar           -> Restaura corridas de 3 reps
================================================================================
""".strip()
    )


def _despachar_tokens(
    tokens: list[str],
    puerto_defecto: str | None = None,
    n_defecto: int | None = None,
    solo_matlab_defecto: bool = False,
) -> int:
    if not tokens or tokens[0].lower() in ("-h", "--help", "help", "ayuda"):
        imprimir_ayuda()
        return 0

    cmd = tokens[0].lower()
    resto = tokens[1:]

    if cmd in ("puerto", "ports", "esp32", "port"):
        sin_probe, _ = _extraer_flag_bool(resto, "--sin-probe")
        detectar_esp32(hacer_probe=not sin_probe, imprimir_tabla=True)
        return 0

    if cmd in ("test", "info", "ping"):
        puerto_arg, _ = _extraer_flag_valor(resto, "--port")
        ok = probar_conexion_esp32(puerto_arg or puerto_defecto)
        return 0 if ok else 1

    if cmd in ("ver", "graficas", "show"):
        if not resto:
            print("Uso: python -B script_master.py ver <p3|p4|p5|p6|e1|e2|e3|e4|todo>")
            return 2
        ver_graficas(resto[0])
        return 0

    if cmd == "backup":
        forzar, _ = _extraer_flag_bool(resto, "--forzar")
        respaldar_todos(forzar=forzar)
        return 0

    if cmd in ("restaurar", "restore"):
        objetivo = resto[0] if resto else ""
        restaurar_modulos(objetivo)
        return 0

    spec = INDICE_MODULOS.get(cmd)
    if spec is None:
        print(f"[!] Comando desconocido: '{cmd}'. Ejecuta 'python -B script_master.py --help'.")
        return 2

    # Extrae flags globales del master sin perder flags especificos del sub-script
    puerto_arg, resto = _extraer_flag_valor(resto, "--port")
    sin_backup, resto = _extraer_flag_bool(resto, "--sin-backup")
    solo_matlab_arg, resto = _extraer_flag_bool(resto, "--solo-matlab")
    solo_matlab = solo_matlab_arg or solo_matlab_defecto

    # Primer argumento posicional entero = numero de repeticiones N
    n_val: int | None = n_defecto
    if resto and not resto[0].startswith("-"):
        try:
            n_val = int(resto[0])
            resto = resto[1:]
        except ValueError:
            pass

    if cmd == "e5":
        print("\n[Nota] Extra E5 (Identificacion semiautomatica) esta integrado en caracterizacion_parametros/ (p3).")

    return ejecutar_modulo(
        spec=spec,
        n_reps=n_val,
        puerto=puerto_arg or puerto_defecto,
        extra_args=resto,
        solo_matlab=solo_matlab,
        sin_backup=sin_backup,
    )


def menu_interactivo() -> int:
    puerto_activo: str = "auto"
    n_activo: int = 1
    modos = ("HARDWARE + MATLAB", "SOLO MATLAB", "VER GRAFICAS (0 s)")
    modo_idx: int = 0

    while True:
        modo = modos[modo_idx]
        tiene_backup = BACKUP_ROOT.is_dir() and any(BACKUP_ROOT.iterdir())
        print("\n================================================================================")
        print("  PANEL MAESTRO — DEFENSA PROYECTO 2 (ABS ESP32)")
        print("================================================================================")
        print(f"  Puerto ESP32: [{puerto_activo.upper()}]   |   Repeticiones N: [{n_activo}]   |   Modo: [{modo}]")
        print(f"  Respaldo originales (.backup_defensa): {'ACTIVO' if tiene_backup else 'se creara automatico al capturar'}")
        print("--------------------------------------------------------------------------------")
        print("  PROYECTO BASE (Etapas 3 a 6):                 PUNTOS EXTRA:")
        print(f"   p3  Etapa 3 + E5: Caracterizacion ({3*n_activo} corr)    e1  E1: ABS ({2*n_activo} corr)")
        print(f"   p4  Etapa 4: Diseno Laplace/Z (MATLAB)       e2  E2: Disc/Ts ({3*n_activo} corr)")
        print(f"   p5  Etapa 5: Ajuste P/PI/PID ({3*n_activo} corr)         e3  E3: Gain Sched ({2*n_activo} corr)")
        print(f"   p6  Etapa 6: OPEN vs PID V1/V2 ({4*n_activo} corr)       e4  E4: Perturb. ({3*n_activo} corr)")
        print("--------------------------------------------------------------------------------")
        print("  CONTROLES:")
        print("   p = detectar/fijar puerto ESP32    t = probar 'info' en vivo    n = cambiar N")
        print("   m = cambiar modo (Vivo/MATLAB/Ver) b = backup total             r = restaurar")
        print("   Tip: puedes escribir flags directos, ej: 'p6 1 --solo V2' o 'ver p6' | q = salir")
        print("================================================================================")

        try:
            entrada = input("master> ").strip()
        except (EOFError, KeyboardInterrupt):
            print("\nSaliendo del panel maestro.")
            return 0

        if not entrada:
            continue
        low = entrada.lower()
        if low in ("q", "salir", "exit"):
            print("Listo. Exitos en la defensa!")
            return 0

        if low == "p":
            det, _ = detectar_esp32(hacer_probe=True, imprimir_tabla=True)
            sugerido = det or puerto_activo
            nuevo = input(f"Puerto a usar (Enter para '{sugerido}', o escribe COMx / auto): ").strip()
            puerto_activo = nuevo if nuevo else sugerido
            continue

        if low == "t":
            det = probar_conexion_esp32(puerto_activo)
            if det and puerto_activo == "auto":
                puerto_activo = det
            continue

        if low == "n":
            val = input(f"Nuevo numero de repeticiones N (actual={n_activo}, ej. 1 para demo o 3 completo): ").strip()
            try:
                nv = int(val)
                if nv >= 1:
                    n_activo = nv
                else:
                    print("[!] N debe ser >= 1.")
            except ValueError:
                print("[!] Ingresa un numero entero.")
            continue

        if low == "m":
            modo_idx = (modo_idx + 1) % len(modos)
            continue

        if low == "b":
            respaldar_todos(forzar=False)
            continue

        if low == "r":
            restaurar_modulos("")
            continue

        # Interpreta comando corto (y opcionalmente N y flags inline, ej: "p6 1 --solo V2")
        try:
            tokens = shlex.split(entrada)
        except ValueError as exc:
            print(f"[!] Error de sintaxis: {exc}")
            continue

        cmd = tokens[0].lower()
        if modo == "VER GRAFICAS (0 s)" and cmd in INDICE_MODULOS:
            ver_graficas(cmd)
            continue

        # Si el usuario escribio un modulo sin fijar puerto aun, guarda el puerto detectado
        if cmd in INDICE_MODULOS and modo == "HARDWARE + MATLAB" and puerto_activo == "auto":
            if INDICE_MODULOS[cmd].usa_hardware and "--solo-matlab" not in tokens:
                det, _ = detectar_esp32(hacer_probe=True, imprimir_tabla=True)
                if not det:
                    print("[!] Conecta la ESP32 o usa 'p' para fijar el puerto.")
                    continue
                puerto_activo = det

        _despachar_tokens(
            tokens,
            puerto_defecto=puerto_activo,
            n_defecto=n_activo,
            solo_matlab_defecto=(modo == "SOLO MATLAB"),
        )


def main(argv: list[str] | None = None) -> int:
    args = sys.argv[1:] if argv is None else argv
    if not args:
        return menu_interactivo()
    return _despachar_tokens(args, puerto_defecto="auto", n_defecto=None, solo_matlab_defecto=False)


if __name__ == "__main__":
    raise SystemExit(main())
