"""
Captura telemetria CSV (50 Hz) del Air Mouse modular (ESP32-C3 + MPU-6500 en el anillo 3D)
por COM7 guiando al usuario en 5 fases para analizar movimientos reales (X/Y) y deriva (drift).
"""
import sys
import time
import csv
import os
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM7"
BAUD = 115200
BASE_DIR = os.path.dirname(os.path.abspath(__file__))


def next_trial_name():
    n = 1
    while os.path.exists(os.path.join(BASE_DIR, f"prueba_anillo_{n}.csv")):
        n += 1
    return f"prueba_anillo_{n}"


TRIAL_NAME = sys.argv[2] if len(sys.argv) > 2 else next_trial_name()
OUT_CSV = os.path.join(BASE_DIR, f"{TRIAL_NAME}.csv")
LAST_FILE = os.path.join(BASE_DIR, ".last_trial")

PHASES = [
    (0.0,  3.5, "QUIETO", "1/4 - MANO QUIETA en posicion natural con el anillo puesto (prueba de DRIFT 3.5 s)..."),
    (3.5,  8.0, "MOV_X",  "2/4 - MUEVE EN X: IZQUIERDA y DERECHA (repite 2-3 veces suavemente)!"),
    (8.0, 10.0, "PAUSA",  "---   PAUSA QUIETO (2.0 s - verificando retorno a 0 px/s y drift) ---"),
    (10.0, 14.5, "MOV_Y", "3/4 - MUEVE EN Y: ARRIBA y ABAJO (repite 2-3 veces suavemente)!"),
    (14.5, 17.0, "FIN",   "4/4 - QUIETO al final (2.5 s - verificando drift final)..."),
]
TOTAL_SEC = PHASES[-1][1]


def get_phase(t):
    for t0, t1, code, msg in PHASES:
        if t0 <= t < t1:
            return code, msg
    return "FIN", ""


def main():
    print("=================================================================")
    print(f"  CAPTURA DE MOVIMIENTO Y DRIFT [{TRIAL_NAME}] - ANILLO 3D M3")
    print(f"  Puerto: {PORT} | Duracion total: {TOTAL_SEC:.1f} s | 50 Hz")
    print("=================================================================")
    print("\nColocate el anillo en el dedo indice tal como lo usas normalmente.")
    print("(Asegurate de que el LED azul ya dejo de parpadear rapido -> calibrado).")
    print("Presiona ENTER cuando estes listo (habra 3 s de cuenta regresiva)...")
    try:
        input()
    except EOFError:
        pass

    for c in (3, 2, 1):
        print(f"  Iniciando en {c}...")
        time.sleep(1.0)

    s = serial.Serial()
    s.port = PORT
    s.baudrate = BAUD
    s.timeout = 0.05
    s.dtr = False
    s.rts = False
    s.open()
    s.reset_input_buffer()

    rows = []
    last_phase = None
    t_start = time.time()
    buf = ""

    print("\n>>> GRABANDO <<<\n")
    try:
        while True:
            t_now = time.time() - t_start
            if t_now >= TOTAL_SEC:
                break

            code, msg = get_phase(t_now)
            if code != last_phase:
                print(f"[{t_now:4.1f}s] >>> {msg}")
                last_phase = code

            raw = s.read(1024)
            if raw:
                buf += raw.decode("utf-8", errors="ignore")
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    line = line.strip()
                    if not line.startswith("CSV,"):
                        continue
                    parts = line.split(",")
                    try:
                        if len(parts) == 13:
                            # CSV,ms,state,gx,gy,gz,ax,ay,az,dx,dy,i2c_us,dsp_us
                            state = parts[2]
                            gx, gy, gz = float(parts[3]), float(parts[4]), float(parts[5])
                            ax, ay, az = float(parts[6]), float(parts[7]), float(parts[8])
                            dx, dy = int(parts[9]), int(parts[10])
                            i2c_us, dsp_us = int(parts[11]), int(parts[12])
                            rows.append((round(t_now, 3), code, state, gx, gy, gz, ax, ay, az, dx, dy, i2c_us, dsp_us))
                        elif len(parts) == 10:
                            # Formato antiguo: CSV,ms,gx,gy,gz,ax,ay,az,dx,dy
                            gx, gy, gz = float(parts[2]), float(parts[3]), float(parts[4])
                            ax, ay, az = float(parts[5]), float(parts[6]), float(parts[7])
                            dx, dy = int(parts[8]), int(parts[9])
                            rows.append((round(t_now, 3), code, "ACTIVO", gx, gy, gz, ax, ay, az, dx, dy, 0, 0))
                    except ValueError:
                        pass
    finally:
        s.close()

    with open(OUT_CSV, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "phase", "state", "gx", "gy", "gz", "ax", "ay", "az", "dx", "dy", "i2c_us", "dsp_us"])
        w.writerows(rows)

    with open(LAST_FILE, "w", encoding="utf-8") as f:
        f.write(TRIAL_NAME)

    print(f"\n[OK] Captura {TRIAL_NAME} finalizada: {len(rows)} muestras guardadas en:")
    print(f"     {OUT_CSV}")
    if len(rows) < 20:
        print("[ATENCION] Se capturaron muy pocas muestras. Verifica que APP_ENABLE_CSV_LOG=1 este flasheado y BLE/calibracion lista.")


if __name__ == "__main__":
    main()
