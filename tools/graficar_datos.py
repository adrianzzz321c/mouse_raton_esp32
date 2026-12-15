"""
Analiza capturas del Air Mouse (anillo 3D M3) y genera:
  - tools/<trial>.png  (3 paneles alta resolucion: Giroscopio, Acelerometro, Cursor acumulado + Drift)
  - tools/<trial>.html (grafica interactiva para navegador)
  - Resumen cuantitativo completo: drift real en QUIETO/PAUSA/FIN, temblor RMS,
    ejes dominantes, angulo anatomico optimo (desacoplamiento 2D) y latencia I2C+DSP.
"""
import csv
import math
import os
import sys
import json
import numpy as np
from PIL import Image, ImageDraw, ImageFont

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
LAST_FILE = os.path.join(BASE_DIR, ".last_trial")


def resolve_trial():
    if len(sys.argv) > 1:
        return sys.argv[1]
    if os.path.exists(LAST_FILE):
        with open(LAST_FILE, "r", encoding="utf-8") as f:
            name = f.read().strip()
            if name:
                return name
    return "prueba_anillo_1"


TRIAL_NAME = resolve_trial()
IN_CSV = os.path.join(BASE_DIR, f"{TRIAL_NAME}.csv")
OUT_PNG = os.path.join(BASE_DIR, f"{TRIAL_NAME}.png")
OUT_HTML = os.path.join(BASE_DIR, f"{TRIAL_NAME}.html")


def load_data():
    t, phase, state = [], [], []
    gx, gy, gz = [], [], []
    ax, ay, az = [], [], []
    dx, dy = [], []
    i2c_us, dsp_us = [], []
    with open(IN_CSV, "r", encoding="utf-8") as f:
        r = csv.DictReader(f)
        for row in r:
            t.append(float(row["t_s"]))
            phase.append(row["phase"])
            state.append(row.get("state", "ACTIVO"))
            gx.append(float(row["gx"]))
            gy.append(float(row["gy"]))
            gz.append(float(row["gz"]))
            ax.append(float(row["ax"]))
            ay.append(float(row["ay"]))
            az.append(float(row["az"]))
            dx.append(int(row["dx"]))
            dy.append(int(row["dy"]))
            i2c_us.append(int(row.get("i2c_us", 0) or 0))
            dsp_us.append(int(row.get("dsp_us", 0) or 0))
    return (
        np.array(t), phase, state,
        np.array(gx), np.array(gy), np.array(gz),
        np.array(ax), np.array(ay), np.array(az),
        np.array(dx), np.array(dy),
        np.array(i2c_us), np.array(dsp_us),
    )


def analyze(t, phase, state, gx, gy, gz, ax, ay, az, dx, dy, i2c_us, dsp_us):
    names = ["X (gx)", "Y (gy)", "Z (gz)"]
    G = np.vstack([gx, gy, gz])

    def mask_for(p):
        return np.array([ph == p for ph in phase], dtype=bool)

    m_q = mask_for("QUIETO")
    m_x = mask_for("MOV_X")
    m_p = mask_for("PAUSA")
    m_y = mask_for("MOV_Y")
    m_f = mask_for("FIN")

    fs = (len(t) - 1) / max(float(t[-1] - t[0]), 1e-3)
    st_counts = {}
    for st in state:
        st_counts[st] = st_counts.get(st, 0) + 1
    st_str = ", ".join(f"{k}:{v}" for k, v in st_counts.items())

    summary = []
    summary.append(f"=== ANALISIS DE MOVIMIENTO Y DRIFT [{TRIAL_NAME}] ({len(t)} muestras @ {fs:.1f} Hz | FSM: {st_str}) ===")

    if np.any(i2c_us > 0):
        summary.append(
            f"Latencia real embebida: I2C={np.mean(i2c_us):.0f} us (max {np.max(i2c_us)} us) | "
            f"DSP={np.mean(dsp_us):.0f} us (max {np.max(dsp_us)} us) | Total={(np.mean(i2c_us)+np.mean(dsp_us))/1000:.2f} ms"
        )

    # Drift real acumulado en fases de reposo (QUIETO, PAUSA, FIN)
    drift_parts = []
    for pname, m in [("QUIETO", m_q), ("PAUSA", m_p), ("FIN", m_f)]:
        if np.any(m):
            ddx = int(np.sum(dx[m]))
            ddy = int(np.sum(dy[m]))
            dur = max(float(t[m][-1] - t[m][0]), 0.1)
            gx_mean, gz_mean = float(np.mean(gx[m])), float(np.mean(gz[m]))
            gx_rms, gz_rms = float(np.sqrt(np.mean(gx[m] ** 2))), float(np.sqrt(np.mean(gz[m] ** 2)))
            drift_parts.append(
                f"{pname}({dur:.1f}s): dX={ddx:+d}px, dY={ddy:+d}px | gyro mean(X/Z)={gx_mean:+.2f}/{gz_mean:+.2f} dps | RMS(X/Z)={gx_rms:.2f}/{gz_rms:.2f} dps"
            )
    for dp in drift_parts:
        summary.append("DRIFT " + dp)

    # Gravedad y postura natural en reposo
    if np.any(m_q):
        ax0, ay0, az0 = np.mean(ax[m_q]), np.mean(ay[m_q]), np.mean(az[m_q])
        roll_deg = math.degrees(math.atan2(ay0, az0))
        pitch_deg = math.degrees(math.atan2(-ax0, math.sqrt(ay0 * ay0 + az0 * az0)))
        summary.append(
            f"Postura en reposo: ax={ax0:+.2f}g ay={ay0:+.2f}g az={az0:+.2f}g (Roll={roll_deg:+.1f} deg, Pitch={pitch_deg:+.1f} deg)"
        )

    # Analisis de ejes y angulo anatomico optimo en el plano (GZ, GX)
    for label, m in [("MOV_X (Izq/Der)", m_x), ("MOV_Y (Arr/Abj)", m_y)]:
        if not np.any(m):
            continue
        rms = [float(np.sqrt(np.mean(G[i, m] ** 2))) for i in range(3)]
        peak = [float(np.max(np.abs(G[i, m]))) for i in range(3)]
        order = np.argsort(rms)[::-1]
        dom, sec = order[0], order[1]
        coupling = (rms[sec] / rms[dom] * 100.0) if rms[dom] > 1e-3 else 0.0
        span_x = int(np.max(np.cumsum(dx[m])) - np.min(np.cumsum(dx[m])))
        span_y = int(np.max(np.cumsum(dy[m])) - np.min(np.cumsum(dy[m])))
        summary.append(
            f"{label}: RMS(X/Y/Z)={rms[0]:.1f}/{rms[1]:.1f}/{rms[2]:.1f} dps | Picos={peak[0]:.1f}/{peak[1]:.1f}/{peak[2]:.1f} | "
            f"Dom={names[dom]}, Acopl={coupling:.1f}% | Recorrido cursor X={span_x}px Y={span_y}px"
        )

    # Estimacion de angulo optimo phi en (GZ, GX) que minimiza acoplamiento cruzado
    if np.any(m_x) and np.any(m_y):
        best_phi, best_err = 0.0, 1e9
        for deg in np.linspace(-30.0, 30.0, 241):
            rad = math.radians(deg)
            c, s = math.cos(rad), math.sin(rad)
            vx_x = c * gz[m_x] - s * gx[m_x]
            vy_x = s * gz[m_x] + c * gx[m_x]
            vx_y = c * gz[m_y] - s * gx[m_y]
            vy_y = s * gz[m_y] + c * gx[m_y]
            cx = float(np.sqrt(np.mean(vy_x ** 2)) / max(np.sqrt(np.mean(vx_x ** 2)), 1e-3))
            cy = float(np.sqrt(np.mean(vx_y ** 2)) / max(np.sqrt(np.mean(vy_y ** 2)), 1e-3))
            if cx + cy < best_err:
                best_err = cx + cy
                best_phi = float(deg)
        summary.append(f"Angulo anatomico optimo estimado en anillo 3D (plano GZ,GX): phi = {best_phi:+.1f} deg (actual en firmware: -10.8 deg)")

    return "\n".join(summary)


def render_png(t, phase, gx, gy, gz, ax, ay, az, dx, dy, summary_text):
    cum_x = np.cumsum(dx).astype(float)
    cum_y = np.cumsum(dy).astype(float)

    W, H = 1480, 1240
    img = Image.new("RGB", (W, H), (248, 250, 252))
    dr = ImageDraw.Draw(img)

    try:
        font_title = ImageFont.truetype("arialbd.ttf", 22)
        font_sub = ImageFont.truetype("arialbd.ttf", 14)
        font_small = ImageFont.truetype("consola.ttf", 13)
    except Exception:
        font_title = font_sub = font_small = ImageFont.load_default()

    dr.text((28, 16), f"Registro de Movimientos y Drift [{TRIAL_NAME}] - Anillo 3D M3 (ESP32-C3 + MPU-6500)", fill=(15, 23, 42), font=font_title)

    panels = [
        {
            "title": "1) Velocidad Angular del Giroscopio (deg/s)  [Rojo=GX (Vertical) | Verde=GY (Roll) | Azul=GZ (Horizontal)]",
            "box": (90, 68, W - 35, 395),
            "series": [("GX", gx, (220, 38, 38)), ("GY", gy, (22, 163, 74)), ("GZ", gz, (37, 99, 235))],
            "min_span": 20.0,
            "fmt": "{:+6.1f}",
        },
        {
            "title": "2) Desplazamiento Acumulado Real del Cursor y Drift (px)  [Azul=Cursor X | Rojo=Cursor Y (negativo=arriba)]",
            "box": (90, 445, W - 35, 745),
            "series": [("X_px", cum_x, (37, 99, 235)), ("Y_px", cum_y, (220, 38, 38))],
            "min_span": 50.0,
            "fmt": "{:+6.0f}",
        },
        {
            "title": "3) Acelerometro / Vector Gravedad (g)  [Rojo=AX | Verde=AY | Azul=AZ]",
            "box": (90, 795, W - 35, 1005),
            "series": [("AX", ax, (220, 38, 38)), ("AY", ay, (22, 163, 74)), ("AZ", az, (37, 99, 235))],
            "min_span": 1.4,
            "fmt": "{:+6.2f}",
        },
    ]

    t_min, t_max = float(t[0]), max(float(t[-1]), float(t[0]) + 0.1)
    phase_colors = {
        "QUIETO": (241, 245, 249),
        "MOV_X":  (219, 234, 254),
        "PAUSA":  (254, 249, 195),
        "MOV_Y":  (220, 252, 231),
        "FIN":    (241, 245, 249),
    }
    phase_labels = {
        "QUIETO": "QUIETO (Drift)",
        "MOV_X":  "MOV_X (Izq/Der)",
        "PAUSA":  "PAUSA (Drift)",
        "MOV_Y":  "MOV_Y (Arr/Abj)",
        "FIN":    "FIN (Drift)",
    }

    segs = []
    cur, i0 = phase[0], 0
    for i in range(1, len(phase)):
        if phase[i] != cur:
            segs.append((t[i0], t[i - 1], cur))
            cur, i0 = phase[i], i
    segs.append((t[i0], t[-1], cur))

    for p in panels:
        x0, y0, x1, y1 = p["box"]
        dr.text((x0, y0 - 22), p["title"], fill=(30, 41, 59), font=font_sub)

        for ts, te, code in segs:
            px0 = x0 + (ts - t_min) / (t_max - t_min) * (x1 - x0)
            px1 = x0 + (te - t_min) / (t_max - t_min) * (x1 - x0)
            dr.rectangle([px0, y0, px1, y1], fill=phase_colors.get(code, (255, 255, 255)))
            dr.line([(px0, y0), (px0, y1)], fill=(203, 213, 225), width=1)
            if (px1 - px0) > 75:
                dr.text((px0 + 6, y0 + 5), phase_labels.get(code, code), fill=(71, 85, 105), font=font_small)

        all_vals = np.concatenate([s[1] for s in p["series"]])
        vmax = max(float(np.max(np.abs(all_vals))) * 1.15, p["min_span"])
        vmin = -vmax

        for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
            yy = y0 + frac * (y1 - y0)
            val = vmax - frac * (vmax - vmin)
            col = (148, 163, 184) if abs(val) < 1e-6 else (226, 232, 240)
            dr.line([(x0, yy), (x1, yy)], fill=col, width=2 if abs(val) < 1e-6 else 1)
            dr.text((8, yy - 7), p["fmt"].format(val), fill=(71, 85, 105), font=font_small)

        for sec in range(int(math.ceil(t_min)), int(math.floor(t_max)) + 1):
            xx = x0 + (sec - t_min) / (t_max - t_min) * (x1 - x0)
            dr.line([(xx, y1), (xx, y1 + 5)], fill=(100, 116, 139), width=1)
            dr.text((xx - 10, y1 + 7), f"{sec}s", fill=(71, 85, 105), font=font_small)

        for name, arr, color in p["series"]:
            pts = [(x0 + (ti - t_min) / (t_max - t_min) * (x1 - x0),
                    y0 + (vmax - vi) / (vmax - vmin) * (y1 - y0)) for ti, vi in zip(t, arr)]
            if len(pts) >= 2:
                dr.line(pts, fill=color, width=2)

        dr.rectangle([x0, y0, x1, y1], outline=(100, 116, 139), width=2)

    # Caja resumen
    dr.rectangle([28, 1035, W - 28, H - 14], fill=(255, 255, 255), outline=(203, 213, 225), width=2)
    yy = 1044
    for line in summary_text.splitlines():
        dr.text((40, yy), line, fill=(15, 23, 42), font=font_small)
        yy += 18

    img.save(OUT_PNG)
    print(f"[OK] Grafica PNG guardada en: {OUT_PNG}")


def render_html(t, phase, gx, gy, gz, ax, ay, az, dx, dy, summary_text):
    cum_x = np.cumsum(dx).astype(int)
    cum_y = np.cumsum(dy).astype(int)
    payload = {
        "t": [round(float(v), 3) for v in t],
        "phase": phase,
        "gx": [round(float(v), 2) for v in gx],
        "gy": [round(float(v), 2) for v in gy],
        "gz": [round(float(v), 2) for v in gz],
        "cx": [int(v) for v in cum_x],
        "cy": [int(v) for v in cum_y],
        "ax": [round(float(v), 3) for v in ax],
        "ay": [round(float(v), 3) for v in ay],
        "az": [round(float(v), 3) for v in az],
    }
    html = f"""<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="utf-8">
<title>Movimientos y Drift [{TRIAL_NAME}] - Anillo 3D M3</title>
<style>
  body {{ font-family: system-ui, Segoe UI, sans-serif; background:#0f172a; color:#e2e8f0; margin:20px; }}
  h1 {{ font-size:20px; margin:0 0 12px 0; }}
  .card {{ background:#1e293b; border-radius:10px; padding:14px; margin-bottom:14px; }}
  canvas {{ width:100%; height:260px; display:block; background:#0b1220; border-radius:8px; }}
  pre {{ background:#0b1220; padding:12px; border-radius:8px; overflow-x:auto; font-size:13px; color:#a7f3d0; }}
  .legend span {{ display:inline-block; margin-right:16px; font-size:13px; }}
  .dot {{ width:10px; height:10px; border-radius:50%; display:inline-block; margin-right:5px; }}
</style>
</head>
<body>
<h1>Registro de Movimientos y Drift [{TRIAL_NAME}] - Anillo 3D M3 (ESP32-C3 + MPU-6500)</h1>
<div class="card">
  <div class="legend"><strong>Giroscopio (deg/s):</strong>
    <span><i class="dot" style="background:#ef4444"></i>GX (Vert)</span>
    <span><i class="dot" style="background:#22c55e"></i>GY (Roll)</span>
    <span><i class="dot" style="background:#3b82f6"></i>GZ (Horiz)</span>
  </div>
  <canvas id="cGyro" width="1300" height="280"></canvas>
</div>
<div class="card">
  <div class="legend"><strong>Desplazamiento Acumulado del Cursor y Drift (px):</strong>
    <span><i class="dot" style="background:#3b82f6"></i>Cursor X</span>
    <span><i class="dot" style="background:#ef4444"></i>Cursor Y</span>
  </div>
  <canvas id="cCur" width="1300" height="260"></canvas>
</div>
<div class="card">
  <div class="legend"><strong>Acelerometro (g):</strong>
    <span><i class="dot" style="background:#ef4444"></i>AX</span>
    <span><i class="dot" style="background:#22c55e"></i>AY</span>
    <span><i class="dot" style="background:#3b82f6"></i>AZ</span>
  </div>
  <canvas id="cAcc" width="1300" height="220"></canvas>
</div>
<div class="card"><strong>Resumen cuantitativo:</strong><pre>{summary_text}</pre></div>
<script>
const D = {json.dumps(payload)};
function drawChart(id, keys, colors, minSpan) {{
  const cv = document.getElementById(id), ctx = cv.getContext('2d');
  const W = cv.width, H = cv.height, padL = 62, padR = 16, padT = 18, padB = 24;
  const t0 = D.t[0], t1 = Math.max(D.t[D.t.length-1], t0 + 0.1);
  let vmax = minSpan;
  keys.forEach(k => D[k].forEach(v => {{ if (Math.abs(v) > vmax) vmax = Math.abs(v); }}));
  vmax *= 1.12;
  const tx = t => padL + (t - t0)/(t1 - t0)*(W - padL - padR);
  const ty = v => padT + (vmax - v)/(2*vmax)*(H - padT - padB);
  const phCol = {{ MOV_X:'rgba(59,130,246,0.16)', MOV_Y:'rgba(34,197,94,0.16)', PAUSA:'rgba(250,204,21,0.10)' }};
  for (let i = 0; i < D.t.length - 1; i++) {{
    const c = phCol[D.phase[i]];
    if (c) {{ ctx.fillStyle = c; ctx.fillRect(tx(D.t[i]), padT, tx(D.t[i+1]) - tx(D.t[i]) + 1, H - padT - padB); }}
  }}
  ctx.strokeStyle = '#334155'; ctx.lineWidth = 1; ctx.fillStyle = '#94a3b8'; ctx.font = '12px monospace';
  [-vmax, -vmax/2, 0, vmax/2, vmax].forEach(v => {{
    const y = ty(v);
    ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(W - padR, y); ctx.stroke();
    ctx.fillText(v.toFixed(1), 6, y + 4);
  }});
  keys.forEach((k, idx) => {{
    ctx.strokeStyle = colors[idx]; ctx.lineWidth = 2; ctx.beginPath();
    D[k].forEach((v, i) => {{ const x = tx(D.t[i]), y = ty(v); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); }});
    ctx.stroke();
  }});
}}
drawChart('cGyro', ['gx','gy','gz'], ['#ef4444','#22c55e','#3b82f6'], 20);
drawChart('cCur',  ['cx','cy'],      ['#3b82f6','#ef4444'], 50);
drawChart('cAcc',  ['ax','ay','az'], ['#ef4444','#22c55e','#3b82f6'], 1.4);
</script>
</body>
</html>"""
    with open(OUT_HTML, "w", encoding="utf-8") as f:
        f.write(html)
    print(f"[OK] Grafica HTML guardada en: {OUT_HTML}")


def main():
    if not os.path.exists(IN_CSV):
        print(f"No existe {IN_CSV}. Ejecuta primero capturar_datos.py")
        return
    t, phase, state, gx, gy, gz, ax, ay, az, dx, dy, i2c_us, dsp_us = load_data()
    if len(t) < 5:
        print(f"Muy pocas muestras capturadas ({len(t)}). Revisa COM7.")
        return
    summary = analyze(t, phase, state, gx, gy, gz, ax, ay, az, dx, dy, i2c_us, dsp_us)
    print("\n" + summary + "\n")
    render_png(t, phase, gx, gy, gz, ax, ay, az, dx, dy, summary)
    render_html(t, phase, gx, gy, gz, ax, ay, az, dx, dy, summary)


if __name__ == "__main__":
    main()
