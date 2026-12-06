import sys, csv, json, math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

D = sys.argv[1]; OUT = sys.argv[2]
B = f"{D}/2026-11-24_banco_y_comunicacion_v2/pruebas_banco"
plt.rcParams.update({"font.size": 8, "font.family": "serif", "axes.spines.top": False,
                     "axes.spines.right": False, "savefig.dpi": 300})

def col(path, name):
    with open(path) as f:
        return np.array([float(r[name]) for r in csv.DictReader(f)])

lat = col(f"{B}/latencia_20261124_115026/ensayos.csv", "latencia_s") * 1000
paro = col(f"{B}/paro_20261124_115744/ensayos.csv", "t_detencion_s")
wd = col(f"{B}/watchdog_20261124_115951/ensayos.csv", "t_detencion_s")
es = col(f"{B}/estop_20261124_120322/ensayos.csv", "t_detencion_s")
print("lat", len(lat), lat.mean(), lat.std(ddof=1), lat.min(), lat.max())
for n, a in (("paro", paro), ("wd", wd), ("estop", es)):
    print(n, len(a), a.mean(), a.std(ddof=1))

# 1) latencia y paros
fig, ax = plt.subplots(1, 2, figsize=(3.5, 1.9), gridspec_kw={"width_ratios": [1, 1.1]})
ax[0].hist(lat, bins=np.arange(50, 155, 7.5), color="#4a6fa5", edgecolor="white")
ax[0].axvline(lat.mean(), color="k", lw=0.8, ls="--")
ax[0].set_xlabel("Latencia (ms)"); ax[0].set_ylabel("Ensayos")
ax[0].set_title(f"n={len(lat)}, media {lat.mean():.0f} ms", fontsize=7)
rng = np.random.default_rng(1)
for i, (a, c) in enumerate(((es, "#b23a48"), (paro, "#4a6fa5"), (wd, "#7a9e3d"))):
    ax[1].scatter(i + rng.uniform(-0.12, 0.12, len(a)), a, s=9, color=c, zorder=3)
    ax[1].hlines(a.mean(), i - 0.25, i + 0.25, color="k", lw=0.9)
ax[1].set_xticks([0, 1, 2], ["Paro de\nemerg.", "Cmd.\nen cero", "Sin\ncomandos"], fontsize=6.5)
ax[1].set_ylabel("Tiempo a detenerse (s)"); ax[1].set_ylim(0, 0.6)
fig.tight_layout(); fig.savefig(f"{OUT}/fig_banco_tiempos.png"); plt.close(fig)

# 2) seguimiento (valores corregidos de RESULTADOS.md, corrida 1 / corrida 2)
err = {0.05: [(1.9, 3.7), (2.2, 1.4), (-7.2, -8.1), (-1.1, -1.6)],
       0.10: [(1.9, 1.2), (-0.1, 2.4), (-3.5, 0.4), (-0.1, -0.6)],
       0.15: [(0.8, 2.1), (0.9, 0.4), (1.3, 1.4), (1.1, 1.0)],
       0.20: [(1.1, 2.8), (1.3, 2.7), (0.6, 1.9), (0.2, 1.9)]}
fig, ax = plt.subplots(figsize=(3.5, 1.8))
names = ["FL", "FR", "RL", "RR"]; colors = ["#4a6fa5", "#7a9e3d", "#b23a48", "#d99a2b"]
for j, v in enumerate(err):
    for w in range(4):
        x = j + (w - 1.5) * 0.17
        r1, r2 = err[v][w]
        ax.bar(x, (r1 + r2) / 2, width=0.15, color=colors[w], label=names[w] if j == 0 else None)
        ax.plot([x, x], [r1, r2], color="k", lw=0.6)
ax.axhline(0, color="k", lw=0.5)
ax.set_xticks(range(4), [f"{v:.2f}" for v in err]); ax.set_xlabel("Velocidad de avance (m/s)")
ax.set_ylabel("Error de velocidad (%)")
ax.legend(ncol=4, fontsize=6.5, frameon=False, loc="lower right")
fig.tight_layout(); fig.savefig(f"{OUT}/fig_seguimiento.png"); plt.close(fig)

# 3) reinicio de la Tlaloc: rumbo del EKF y validez
R = f"{D}/2026-11-24_ekf_reinicio_v3"
def rows(name):
    with open(f"{R}/{name}") as f:
        for r in csv.DictReader(f):
            yield float(r["t_bag_s"]), json.loads(r["mensaje_json"])
odo = [(t, m["pose"]["pose"]["orientation"]) for t, m in rows("odom.csv")]
t0 = odo[0][0]
to = np.array([t - t0 for t, _ in odo])
yaw = np.degrees([2 * math.atan2(q["z"], q["w"]) for _, q in odo])
tw = np.array([t - t0 for t, _ in rows("tlaloc__wheel__odom_raw.csv")])
lv = [(t - t0, m["data"]) for t, m in rows("tlaloc__localization_valid.csv")]
gaps = np.diff(tw); k = np.argmax(gaps)
print("hueco ruedas", tw[k], tw[k + 1], gaps[k])
fig, ax = plt.subplots(2, 1, figsize=(3.5, 2.3), sharex=True, gridspec_kw={"height_ratios": [2.2, 1]})
ax[0].axvspan(tw[k], tw[k + 1], color="#b23a48", alpha=0.12, lw=0)
ax[0].plot(to, yaw - yaw[0], color="#4a6fa5", lw=0.9)
ax[0].set_ylabel("Rumbo EKF (°)")
ax[0].text(tw[k] + 0.5, ax[0].get_ylim()[1] * 0.85, "sin datos de la Tlaloc", fontsize=6.5, color="#b23a48")
tl = np.array([a for a, _ in lv]); vl = np.array([1 if b else 0 for _, b in lv])
ax[1].step(tl, vl, where="post", color="k", lw=0.9)
ax[1].set_yticks([0, 1], ["inválida", "válida"]); ax[1].set_ylim(-0.2, 1.2)
ax[1].set_xlabel("Tiempo (s)")
ax[1].axvspan(tw[k], tw[k + 1], color="#b23a48", alpha=0.12, lw=0)
fig.tight_layout(); fig.savefig(f"{OUT}/fig_reinicio_ekf.png"); plt.close(fig)
