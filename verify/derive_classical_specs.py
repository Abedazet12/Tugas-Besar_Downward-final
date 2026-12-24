"""Turunkan angka klasik yang dapat dipertanggungjawabkan dari data yang ada.

1. zeta desain dihitung dari model linear diskret balance (Ad, Bd) dan gain
   LQR firmware yang sudah ada. Ini bukan zeta hasil identifikasi fisik.
2. Mp, Tr, Ts, dan ess adalah metrik ekuivalen respons handover->balance dari
   dua run nominal EST 0 + PDM 2 + FFGAIN 1,0. Bukan respons tangga.
"""

from pathlib import Path

import numpy as np
import pandas as pd


ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "Program-(Code)" / "OL-CL_Record-rev-timer"
OUT = Path(__file__).resolve().parent / "post_switch"
OUT.mkdir(exist_ok=True)

# Firmware esp32_olcl_timer.ino: defaultParams(), Ts = 2 ms.
Ad = np.array(
    [
        [1.0000000000, 0.0000072812, 0.0019946334, -0.0000000003],
        [0.0000000000, 1.0001288892, -0.0000257126, 0.0019999950],
        [0.0000000000, 0.0072747094, 0.9946381697, 0.0000021550],
        [0.0000000000, 0.1288587599, -0.0256897767, 1.0000379755],
    ]
)
Bd = np.array([0.0000313843, 0.0001503686, 0.0313562343, 0.1502349329])
K = np.array([-8.3333333333, 13.5842886405, -5.2359616203, 1.8312769643])
Ts_ctrl = 0.002

eig_d = np.linalg.eigvals(Ad - np.outer(Bd, K))
lam = np.log(eig_d.astype(complex)) / Ts_ctrl
pole_rows = []
for z, l in zip(eig_d, lam):
    sigma, omega_d = float(l.real), abs(float(l.imag))
    wn = float(abs(l))
    zeta = -sigma / wn
    pole_rows.append(
        {
            "z_discrete_re": float(z.real),
            "z_discrete_im": float(z.imag),
            "sigma_per_s": sigma,
            "omega_d_rad_s": omega_d,
            "omega_n_rad_s": wn,
            "f_n_Hz": wn / (2 * np.pi),
            "zeta": zeta,
            "Ts_2pct_approx_s": 4 / (zeta * wn) if zeta > 0 else np.inf,
            "Ts_5pct_approx_s": 3 / (zeta * wn) if zeta > 0 else np.inf,
        }
    )
pd.DataFrame(pole_rows).to_csv(OUT / "pole_desain_linear.csv", index=False, float_format="%.6f")


def first_crossing(t, y, level):
    for k in range(1, len(t)):
        if (y[k - 1] - level) * (y[k] - level) <= 0 and y[k] != y[k - 1]:
            return float(
                t[k - 1] + (level - y[k - 1]) * (t[k] - t[k - 1]) / (y[k] - y[k - 1])
            )
    return np.nan


def balance_response(relpath):
    df = pd.read_csv(DATA / relpath)
    idx = np.flatnonzero(df["mode"].to_numpy() == 3)
    groups = [
        g for g in np.split(idx, np.where(np.diff(idx) > 1)[0] + 1) if len(g) >= 2
    ]
    g = max(groups, key=len)
    s = df.iloc[g]
    t = (s["t_s"] - s["t_s"].iloc[0]).to_numpy()
    return t, s["x_m"].to_numpy() * 1e3, np.rad2deg(s["phi_rad"].to_numpy())


rows = []
runs = {
    "v4/sw_2": "data_v4/olcl_cl_R_sw_2_20261212_125744.csv",
    "v5/sw_2": "data_v5/olcl_cl_R_sw_2_20261212_141733.csv",
}
for label, relpath in runs.items():
    t, x, phi = balance_response(relpath)
    for channel, y, unit in (("x", x, "mm"), ("phi", phi, "deg")):
        y0 = float(y[0])
        yf = float(np.mean(y[t >= t[-1] - 1.0]))
        delta = yf - y0
        travel = np.sign(delta)
        t10 = first_crossing(t, y, y0 + 0.10 * delta)
        t90 = first_crossing(t, y, y0 + 0.90 * delta)
        if travel < 0:
            iext, iwrong = int(np.argmin(y)), int(np.argmax(y))
        else:
            iext, iwrong = int(np.argmax(y)), int(np.argmin(y))
        overshoot_abs = (y[iext] - yf) * travel
        row = {
            "run": label,
            "channel": channel,
            "unit": unit,
            "y0": y0,
            "y_final": yf,
            "delta": delta,
            "t10_s": t10,
            "t90_s": t90,
            "Tr_10_90_s": t90 - t10,
            "t_extreme_s": float(t[iext]),
            "extreme": float(y[iext]),
            "Mp_pct_of_delta": 100 * max(overshoot_abs, 0.0) / abs(delta),
            "wrong_way_extreme": float(y[iwrong]),
            "t_wrong_way_s": float(t[iwrong]),
            "ess": yf,  # referensi regulator adalah nol
        }
        for pct in (0.02, 0.05, 0.10):
            band = pct * abs(delta)
            outside = np.flatnonzero(np.abs(y - yf) > band)
            row[f"Ts_{int(pct*100)}pct_s"] = (
                float(t[outside[-1] + 1]) if len(outside) and outside[-1] + 1 < len(t) else 0.0
            )
            row[f"band_{int(pct*100)}pct"] = band
        rows.append(row)

metrics = pd.DataFrame(rows)
metrics.to_csv(OUT / "spesifikasi_klasik_ekuivalen.csv", index=False, float_format="%.5f")

print("ZETA DESAIN DARI MODEL LINEAR (bukan diestimasi dari handover)")
for r in pole_rows:
    print(
        f"  lambda={r['sigma_per_s']:+.4f}{r['omega_d_rad_s']:+.4f}j  "
        f"wn={r['omega_n_rad_s']:.4f} rad/s  zeta={r['zeta']:.4f}  "
        f"Ts2%_approx={r['Ts_2pct_approx_s']:.3f}s"
    )
print("\nMETRIK EKUIVALEN RESPONS HANDOVER -> BALANCE")
for r in rows:
    print(
        f"{r['run']:8s} {r['channel']:3s}: Tr={r['Tr_10_90_s']:.3f}s  "
        f"Mp={r['Mp_pct_of_delta']:.2f}%  Ts2%={r['Ts_2pct_s']:.2f}s  "
        f"Ts5%={r['Ts_5pct_s']:.2f}s  ess={r['ess']:+.3f}{r['unit']}  "
        f"wrong-way={r['wrong_way_extreme']:+.2f}{r['unit']}"
    )
