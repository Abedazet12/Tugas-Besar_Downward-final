"""Tinjau ulang rekaman closed-loop setelah handover swing-up -> balance.

Skrip ini hanya membaca CSV dan metadata yang sudah ada. Tidak ada simulasi
ulang dan tidak ada berkas rekaman yang diubah. Velocitas yang diplot adalah
state estimator yang dikirim firmware pada kolom xdot_mps dan phidot_radps.
Telemetri CSV berjarak 0,01 s; loop kendali berjalan 500 Hz dan PDM 2 kHz.
"""

import re
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "Program-(Code)" / "OL-CL_Record-rev-timer"
OUT = Path(__file__).resolve().parent / "post_switch"
OUT.mkdir(exist_ok=True)

# Nama pendek mengikuti Tabel 7 laporan. EST/PDM/FF dibaca dari meta masing-masing.
RUNS = {
    "data_v4/olcl_cl_R_bal_20261212_125635.csv": "v4/bal",
    "data_v4/olcl_cl_R_bal_elo_ff1_2_2_20261212_125725.csv": "v4/bal_elo",
    "data_v4/olcl_cl_R_sw_20261212_125737.csv": "v4/sw",
    "data_v4/olcl_cl_R_sw_2_20261212_125744.csv": "v4/sw_2",
    "data_v4/olcl_cl_R_sw_2_dist_20261212_125753.csv": "v4/sw_2_dist",
    "data_v4/olcl_cl_R_sw_elo_ff1_2_20261212_130046.csv": "v4/sw_elo",
    "data_v4/olcl_cl_R_sw_elo_ff1_2_2_20261212_130056.csv": "v4/sw_elo_2",
    "data_v4/olcl_cl_R_sw_elo_ff1_2_2_dist_20261212_130105.csv": "v4/sw_elo_2_dist",
    "data_v5/olcl_cl_R_bal_20261212_140947.csv": "v5/bal",
    "data_v5/olcl_cl_R_bal_elo_20261212_140957.csv": "v5/bal_elo",
    "data_v5/olcl_cl_R_sw_20261212_141003.csv": "v5/sw",
    "data_v5/olcl_cl_R_sw_2_20261212_141733.csv": "v5/sw_2",
    "data_v5/olcl_cl_R_sw_bail_20261212_133352.csv": "v5/sw_bail",
    "data_v5/olcl_cl_R_sw_elo_20261212_141011.csv": "v5/sw_elo",
    "data_v5/olcl_cl_R_sw_elo_2_20261212_141025.csv": "v5/sw_elo_2",
    "data_v5/olcl_cl_R_sw_elo_disturbance_20261212_141718.csv": "v5/sw_elo_dist",
    "data/olcl_cl_R_sw_elo_20261212_144926.csv": "data/sw_elo",
}

COLOURS = {
    "FD-PDM1": "#0072B2",
    "FD-PDM2": "#009E73",
    "ELO-PDM1": "#D55E00",
    "ELO-PDM2": "#CC79A7",
}


def metadata(csv_path):
    meta = csv_path.with_name(csv_path.name.replace(".csv", ".meta.txt")).read_text(
        encoding="utf-8"
    )
    est = int(re.search(r"\best=(\d+)", meta).group(1))
    pdm = int(re.search(r"\bpdm=(\d+)", meta).group(1))
    ff = float(re.search(r"\bff=([0-9.]+)", meta).group(1))
    bail = int("bail=1" in meta)
    return ("FD" if est == 0 else "ELO", pdm, ff, bail)


def contiguous_segments(mode):
    idx = np.flatnonzero(mode == 3)
    if not len(idx):
        return []
    return [g for g in np.split(idx, np.where(np.diff(idx) > 1)[0] + 1) if len(g) >= 2]


def sustained_time(t, y, band, offset):
    """Waktu sesudah masuknya terakhir kali keluar dari pita around offset."""
    outside = np.flatnonzero(np.abs(y - offset) > band)
    if not len(outside):
        return 0.0
    nxt = outside[-1] + 1
    return float(t[nxt] - t[0]) if nxt < len(t) else np.nan


rows = []
for rel, label in RUNS.items():
    path = DATA / rel
    df = pd.read_csv(path)
    est, pdm, ff, bail = metadata(path)
    segs = contiguous_segments(df["mode"].to_numpy())
    swing_entries = [g for g in segs if df["mode"].iloc[g[0] - 1] == 2]
    g_first = segs[0]  # entri mode 3 paling awal, termasuk bila langsung bail/kembali swing
    s_first = df.iloc[g_first]
    g = max(segs, key=len)  # segmen balance terpanjang; untuk FD sama dengan yang pertama
    s = df.iloc[g]
    t = (s["t_s"] - s["t_s"].iloc[0]).to_numpy()
    x = s["x_m"].to_numpy() * 1e3
    phi = np.rad2deg(s["phi_rad"].to_numpy())
    xd = s["xdot_mps"].to_numpy() * 1e3
    wd = s["phidot_radps"].to_numpy()
    u = s["u_mean"].to_numpy()
    late = t >= t[-1] - 5.0
    xf = float(np.mean(x[late]))
    pf = float(np.mean(phi[late]))
    row = {
        "run": label,
        "est": est,
        "pdm": pdm,
        "ff": ff,
        "bail": bail,
        "sw_entries": len(swing_entries),
        "interruptions": max(len(segs) - 1, 0),
        "first_t0": float(s_first["t_s"].iloc[0]),
        "first_dur": float(s_first["t_s"].iloc[-1] - s_first["t_s"].iloc[0]),
        "first_x_mm": float(s_first["x_m"].iloc[0] * 1e3),
        "first_phi_deg": float(np.rad2deg(s_first["phi_rad"].iloc[0])),
        "first_xdot_mms": float(s_first["xdot_mps"].iloc[0] * 1e3),
        "first_phidot_rads": float(s_first["phidot_radps"].iloc[0]),
        "main_t0": float(s["t_s"].iloc[0]),
        "main_dur": float(t[-1]),
        "main_n": len(g),
        "entry_x_mm": float(x[0]),
        "entry_phi_deg": float(phi[0]),
        "entry_xdot_mms": float(xd[0]),
        "entry_phidot_rads": float(wd[0]),
        "max_x_mm": float(np.max(x)),
        "t_max_x_s": float(t[np.argmax(x)]),
        "min_x_mm": float(np.min(x)),
        "t_min_x_s": float(t[np.argmin(x)]),
        "phi_at_max_x_deg": float(phi[np.argmax(x)]),
        "min_phi_deg": float(np.min(phi)),
        "t_min_phi_s": float(t[np.argmin(phi)]),
        "max_abs_phi_deg": float(np.max(np.abs(phi))),
        "min_xdot_mms": float(np.min(xd)),
        "t_min_xdot_s": float(t[np.argmin(xd)]),
        "max_abs_xdot_mms": float(np.max(np.abs(xd))),
        "max_abs_phidot_rads": float(np.max(np.abs(wd))),
        "final_x_mean_mm": xf,
        "final_phi_mean_deg": pf,
        "final_5s_x_sd_mm": float(np.std(x[late])),
        "final_5s_phi_sd_deg": float(np.std(phi[late])),
    }
    # Waktu pemulihan empiris sesudah handover, bukan settling time tangga.
    for band in (10, 5, 2):
        row[f"recover_x_pm{band}mm_s"] = sustained_time(t, x, band, xf)
    for band in (0.5, 0.3):
        row[f"recover_phi_pm{band}deg_s"] = sustained_time(t, phi, band, pf)
    rows.append(row)

summary = pd.DataFrame(rows)
summary.to_csv(OUT / "ringkasan_post_switch.csv", index=False, float_format="%.4f")


def load(label):
    rel = next(k for k, v in RUNS.items() if v == label)
    return pd.read_csv(DATA / rel)


def main_segment(label):
    df = load(label)
    segs = contiguous_segments(df["mode"].to_numpy())
    g = max(segs, key=len)
    return df.iloc[g].copy()


plt.rcParams.update(
    {
        "font.size": 10,
        "axes.titlesize": 11,
        "axes.titleweight": "bold",
        "axes.grid": True,
        "grid.alpha": 0.25,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "figure.facecolor": "white",
    }
)

# ---------------------------------------------------------------------------
# Gambar 1: run terbaik v4/sw_2, 8 detik pertama sesudah handover.
# ---------------------------------------------------------------------------
s = main_segment("v4/sw_2")
t = (s["t_s"] - s["t_s"].iloc[0]).to_numpy()
x = s["x_m"].to_numpy() * 1e3
phi = np.rad2deg(s["phi_rad"].to_numpy())
xd = s["xdot_mps"].to_numpy() * 1e3
wd = s["phidot_radps"].to_numpy()
u = s["u_mean"].to_numpy()
sel = t <= 8.0
fig, ax = plt.subplots(5, 1, figsize=(10.5, 12.2), sharex=True)
fig.suptitle(
    "v4/sw_2: respons sesudah swing-up beralih ke balance pada t = 4,03 s\n"
    "EST 0 (beda hingga), PDM 2, FFGAIN 1,0\n"
    "Area kuning: 1,5 s pertama tiap tangkapan, dibuang dari metrik RMS laporan",
    fontsize=13,
    fontweight="bold",
)

ax[0].plot(t[sel], x[sel], color=COLOURS["FD-PDM2"], lw=1.9, label="x terukur")
ax[0].axhline(0, color="black", lw=0.8)
ax[0].axhline(x[-1], color="gray", ls="--", lw=1.1, label=f"bias akhir {x[-1]:+.2f} mm")
ix = np.argmax(x)
ax[0].annotate(
    f"puncak +{x[ix]:.1f} mm pada {t[ix]:.2f} s",
    (t[ix], x[ix]),
    xytext=(16, 8),
    textcoords="offset points",
    arrowprops=dict(arrowstyle="->", lw=0.9),
)
ax[0].set_ylabel("x [mm]")
ax[0].legend(loc="upper right", fontsize=8.5)

ax[1].plot(t[sel], phi[sel], color=COLOURS["FD-PDM2"], lw=1.9)
ax[1].axhline(0, color="black", lw=0.8)
ax[1].axhline(phi[-1], color="gray", ls="--", lw=1.1)
ip = np.argmin(phi)
ax[1].annotate(
    f"tembus tegak, lalu berbalik ke {phi[ip]:.2f}° pada {t[ip]:.2f} s",
    (t[ip], phi[ip]),
    xytext=(25, 25),
    textcoords="offset points",
    arrowprops=dict(arrowstyle="->", lw=0.9),
)
ax[1].set_ylabel("φ [deg]")

ax[2].plot(t[sel], xd[sel], color=COLOURS["FD-PDM1"], lw=1.7)
ax[2].axhline(0, color="black", lw=0.8)
ixd = np.argmin(xd)
ax[2].annotate(
    f"{xd[ixd]:.0f} mm/s pada {t[ixd]:.2f} s",
    (t[ixd], xd[ixd]),
    xytext=(16, -22),
    textcoords="offset points",
    arrowprops=dict(arrowstyle="->", lw=0.9),
)
ax[2].set_ylabel("ẋ estimasi [mm/s]")

ax[3].plot(t[sel], wd[sel], color=COLOURS["ELO-PDM1"], lw=1.7)
ax[3].axhline(0, color="black", lw=0.8)
ax[3].set_ylabel("φ̇ estimasi [rad/s]")
ax[3].annotate(
    f"masuk {wd[0]:+.2f} rad/s",
    (t[0], wd[0]),
    xytext=(14, 5),
    textcoords="offset points",
    arrowprops=dict(arrowstyle="->", lw=0.9),
)

ax[4].plot(t[sel], u[sel], color="#555555", lw=1.0)
ax[4].axhline(0, color="black", lw=0.8)
ax[4].set_ylabel("u_mean [duty]")
ax[4].set_xlabel("waktu sejak handover [s]")
ax[4].set_xlim(0, 8)
for a in ax:
    a.axvspan(0, 1.5, color="#f0c674", alpha=0.16, lw=0)
fig.tight_layout(rect=(0, 0, 1, 0.94))
fig.savefig(OUT / "fig1_v4_sw_2_sesudah_handover.png", dpi=170)
plt.close(fig)

# ---------------------------------------------------------------------------
# Gambar 2: empat konfigurasi v4 (tanpa bail-out), transient dan residual.
# ---------------------------------------------------------------------------
labels = ["v4/sw", "v4/sw_2", "v4/sw_elo", "v4/sw_elo_2"]
names = {
    "v4/sw": "FD + PDM 1, FF 1,0",
    "v4/sw_2": "FD + PDM 2, FF 1,0",
    "v4/sw_elo": "ELO + PDM 1, FF 1,2",
    "v4/sw_elo_2": "ELO + PDM 2, FF 1,2",
}
keys = {
    "v4/sw": "FD-PDM1",
    "v4/sw_2": "FD-PDM2",
    "v4/sw_elo": "ELO-PDM1",
    "v4/sw_elo_2": "ELO-PDM2",
}
fig, ax = plt.subplots(2, 2, figsize=(12.5, 7.4))
fig.suptitle(
    "Empat konfigurasi data_v4 sesudah handover: transien tangkap dan residual jangka panjang",
    fontsize=13,
    fontweight="bold",
)
for lab in labels:
    s = main_segment(lab)
    tt = (s["t_s"] - s["t_s"].iloc[0]).to_numpy()
    xx = s["x_m"].to_numpy() * 1e3
    pp = np.rad2deg(s["phi_rad"].to_numpy())
    a = tt <= 4.0
    b = tt >= 15.0
    style = dict(color=COLOURS[keys[lab]], lw=1.6, label=names[lab])
    ax[0, 0].plot(tt[a], xx[a], **style)
    ax[0, 1].plot(tt[a], pp[a], **style)
    ax[1, 0].plot(tt[b], xx[b], **style)
    ax[1, 1].plot(tt[b], pp[b], **style)
ax[0, 0].set_title("Transien: posisi cart, 0–4 s")
ax[0, 1].set_title("Transien: sudut pendulum, 0–4 s")
ax[1, 0].set_title("Residual: posisi cart, 15–26 s")
ax[1, 1].set_title("Residual: sudut pendulum, 15–26 s")
for a in (ax[0, 0], ax[1, 0]):
    a.set_ylabel("x [mm]")
for a in (ax[0, 1], ax[1, 1]):
    a.set_ylabel("φ [deg]")
for a in ax[1]:
    a.set_xlabel("waktu sejak handover [s]")
for a in ax.flat:
    a.axhline(0, color="black", lw=0.8)
handles, lab_ = ax[0, 0].get_legend_handles_labels()
fig.legend(handles, lab_, loc="lower center", ncol=4, frameon=False, bbox_to_anchor=(0.5, 0.005))
fig.tight_layout(rect=(0, 0.06, 1, 0.94))
fig.savefig(OUT / "fig2_v4_konfigurasi_transien_residual.png", dpi=170)
plt.close(fig)

# ---------------------------------------------------------------------------
# Gambar 3: keadaan kinematik pada sampel pertama mode 3, semua run swing-up.
# ---------------------------------------------------------------------------
sw = summary[summary["sw_entries"] > 0].copy()
fig, ax = plt.subplots(1, 2, figsize=(12.2, 4.9))
fig.suptitle("Keadaan saat pertama kali masuk mode balance (13 run swing-up)", fontsize=13, fontweight="bold")
for _, r in sw.iterrows():
    key = f"{r['est']}-PDM{int(r['pdm'])}"
    c = COLOURS[key]
    marker = "o" if r["est"] == "FD" else ("s" if int(r["pdm"]) == 1 else "^")
    ax[0].scatter(r["first_x_mm"], r["first_xdot_mms"], s=55, color=c, marker=marker, edgecolor="white", linewidth=0.6, zorder=3)
    ax[1].scatter(r["first_phi_deg"], r["first_phidot_rads"], s=55, color=c, marker=marker, edgecolor="white", linewidth=0.6, zorder=3)
    if r["run"] in ("v4/sw_2", "v5/sw_2", "v4/sw_elo_2"):
        offsets_x = {"v4/sw_2": (6, 5), "v5/sw_2": (-58, -16), "v4/sw_elo_2": (-62, 2)}
        offsets_p = {"v4/sw_2": (6, -14), "v5/sw_2": (-50, -24), "v4/sw_elo_2": (-82, 10)}
        ax[0].annotate(r["run"], (r["first_x_mm"], r["first_xdot_mms"]), xytext=offsets_x[r["run"]], textcoords="offset points", fontsize=8)
        ax[1].annotate(r["run"], (r["first_phi_deg"], r["first_phidot_rads"]), xytext=offsets_p[r["run"]], textcoords="offset points", fontsize=8, arrowprops=dict(arrowstyle="-", lw=0.6, color="0.4"))
ax[0].axhline(0, color="black", lw=0.7)
ax[0].axvline(0, color="black", lw=0.7)
ax[0].set_xlabel("x saat masuk balance [mm]")
ax[0].set_ylabel("ẋ saat masuk balance [mm/s]")
ax[0].set_title("Posisi dan kecepatan cart")
ax[1].axhline(0, color="black", lw=0.7)
ax[1].axvline(0, color="black", lw=0.7)
ax[1].set_xlabel("φ saat masuk balance [deg]")
ax[1].set_ylabel("φ̇ saat masuk balance [rad/s]")
ax[1].set_title("Sudut dan kecepatan sudut pendulum")
# Legenda konfigurasi
for key, c in COLOURS.items():
    est, pdm = key.split("-")
    marker = "o" if est == "FD" else ("s" if pdm == "PDM1" else "^")
    ax[0].scatter([], [], color=c, marker=marker, s=55, label=key.replace("-", " + "))
ax[0].legend(fontsize=8, loc="best", frameon=True)
fig.tight_layout(rect=(0, 0, 1, 0.93))
fig.savefig(OUT / "fig3_kinematika_masuk_balance.png", dpi=170)
plt.close(fig)


def fmt(v, nd=2, sign=False):
    if pd.isna(v):
        return "tidak menetap"
    return f"{v:+.{nd}f}" if sign else f"{v:.{nd}f}"


print("Ringkasan disimpan:", OUT / "ringkasan_post_switch.csv")
print("\nRUN SWING-UP: sampel pertama mode 3 dan segmen balance terpanjang")
for _, r in summary[summary["sw_entries"] > 0].iterrows():
    print(
        f"{r['run']:18s} pertama t={r['first_t0']:5.2f}s dur={r['first_dur']:5.2f}s "
        f"masuk[{r['first_x_mm']:+6.1f}mm {r['first_phi_deg']:+5.1f}deg "
        f"{r['first_xdot_mms']:+6.0f}mm/s {r['first_phidot_rads']:+5.2f}rad/s] "
        f"segmen_terpanjang mulai {r['main_t0']:5.2f}s selama {r['main_dur']:5.2f}s "
        f"x[{r['min_x_mm']:+6.1f},{r['max_x_mm']:+6.1f}] "
        f"phi[{r['min_phi_deg']:+6.2f},{r['max_abs_phi_deg']:+5.2f}] "
        f"akhir x={r['final_x_mean_mm']:+6.2f}±{r['final_5s_x_sd_mm']:.2f}mm "
        f"phi={r['final_phi_mean_deg']:+5.2f}±{r['final_5s_phi_sd_deg']:.2f}deg"
    )

print("\nWAKTU PEMULIHAN EMPIRIS SESUDAH HANDOVER (segmen terpanjang)")
for lab in ("v4/sw_2", "v5/sw_2", "v4/sw", "v4/sw_elo", "v4/sw_elo_2"):
    r = summary.set_index("run").loc[lab]
    print(
        f"{lab:15s} x±10mm={fmt(r['recover_x_pm10mm_s'])}s "
        f"x±5mm={fmt(r['recover_x_pm5mm_s'])}s x±2mm={fmt(r['recover_x_pm2mm_s'])}s "
        f"phi±0,5deg={fmt(r['recover_phi_pm0.5deg_s'])}s "
        f"phi±0,3deg={fmt(r['recover_phi_pm0.3deg_s'])}s"
    )
