# Inverted Pendulum on a Cart — EL4031 Final Project

This repository contains the control design, simulations, ESP32 firmware, measurement tools, and recorded data for an inverted pendulum on a cart (Kit 2). The controller combines an energy-based swing-up, handover logic, and an LQR balance controller. State estimation can use finite differences or an extended Luenberger observer (ELO), while pulse-density modulation (PDM) converts the requested duty into motor pulses.

The checkout holds the parts retained for the final simulation and hardware documentation. All simulation results are model-based unless a file is identified as hardware data.

## Repository layout

| Path | Contents |
|---|---|
| [Matlab/](Matlab/) | Plant parameters, LQR and observer design, swing-up and cascade simulations, final-report simulations, model verification, and saved numeric results. See [Matlab/README.md](Matlab/README.md) for the script inventory. |
| [Program-(Code)/Pengukuran-Kit-Pendulum/](Program-%28Code%29/Pengukuran-Kit-Pendulum/) | ESP32 firmware and MATLAB host for plant measurement, together with recorded measurements, `analisis_parameter.m`, `sensitivitas_vs.m`, and analysis results. |
| [Program-(Code)/Swing-Up-Kit-Pendulum/](Program-%28Code%29/Swing-Up-Kit-Pendulum/) | Baseline PWM swing-up and balance firmware, MATLAB host, and recorded runs. |
| [Program-(Code)/Swing-Up-Kit-Pendulum_PDM/](Program-%28Code%29/Swing-Up-Kit-Pendulum_PDM/) | PDM variant of the swing-up firmware, its host, and test recordings. |
| [Program-(Code)/OL-CL_Record-rev/](Program-%28Code%29/OL-CL_Record-rev/) | Earlier combined open-loop and closed-loop firmware built on the PDM controller, with its host and data. |
| [Program-(Code)/OL-CL_Record-rev-timer/](Program-%28Code%29/OL-CL_Record-rev-timer/) | The report's primary open-loop and closed-loop firmware, with timer-driven PDM, the `olcl_host.m` host, and hardware logs from several iterations. |
| [figures/](figures/) | Exported simulation and hardware figures, including the balance response and hardware residual plots. |
| [blok-diagram.drawio](blok-diagram.drawio) | Editable block diagram of the controller: state estimator, swing-up and LQR controllers, handover logic, friction feedforward, saturation, plant, and PDM. |
| [Rules-Tugas-Besar.pdf](Rules-Tugas-Besar.pdf) | Original project brief and assessment rules in Indonesian. |

## Simulation and control design

The MATLAB scripts were developed with MATLAB R2024b. Existing outputs are stored in each folder's `hasil/` directory, so they can be inspected without rerunning the code. From the repository root:

```matlab
cd Matlab/lqr
desain_lqr                 % LQR gain and related design data
cd ../estimator
desain_elo                 % ELO gains for the three observer variants
cd ../..
run(fullfile('Matlab','simulasi-laporan','jalankan_laporan.m'))
```

The first two commands regenerate the design inputs used by the final simulation: `Matlab/lqr/hasil/desain_lqr.mat` and `Matlab/estimator/hasil/desain_elo.json`. The final-report driver runs nine balance cases and nine full swing-up cases, each with finite-difference and ELO estimation. It uses a 2 ms control period, nominal plant parameters, and 2 kHz PDM.

> **Before rerunning the final simulation:** `sim_laporan.m` calls `modulator_pdm`, which was located in the removed folder `Matlab/alternatif-solusi-amplitudo-cart/`. The helper is not in the current working tree, so restore it (it is available in the repository history) or provide an equivalent function on the MATLAB path. The saved outputs from the completed run remain in `Matlab/simulasi-laporan/hasil/`.

[Matlab/README.md](Matlab/README.md) lists the remaining design scripts, their outputs, and the other simulation studies.

## Saved results

| Study | Where to look | Recorded result |
|---|---|---|
| Final-report simulation | [ringkasan_laporan.txt](Matlab/simulasi-laporan/hasil/ringkasan_laporan.txt), [summary figure](Matlab/simulasi-laporan/hasil/fig/fig_lengkap.png) | Finite-difference and ELO estimators each reached 9/9 balance and 9/9 handover and capture. Mean handover time was 4.481 s for finite differences and 4.293 s for ELO. Worst cart excursion was 91.4 mm and 91.7 mm, respectively. |
| LQR design and assessment | [lqr/hasil/](Matlab/lqr/hasil/) | LQR gain, catch-region sweep, robustness check, and the catch-region plot. |
| Swing-up design and robustness | [swingup/hasil/](Matlab/swingup/hasil/) | Gain design, parameter sweep, earlier cascade simulation, robustness results, and figures. |
| ELO observer design | [estimator/hasil/](Matlab/estimator/hasil/) | Gain matrices, spectral radii, and quantization-noise estimates for the three variants. |
| Model verification | [verifikasi_model/hasil/](Matlab/verifikasi_model/hasil/) | Verification summary and seven figures covering linearization, poles, energy, friction, cart motion, convergence, and shaft torque. |

| Simulation | Hardware |
|:---:|:---:|
| <img src="figures/fig_balance.png" width="380" alt="Simulated balance response comparing finite-difference and ELO estimators"> | <img src="figures/fig_hw_balance.png" width="380" alt="Recorded cart position, pendulum angle, and mean duty after handover"> |
| Simulated balance response, finite differences versus ELO. | Recorded cart, pendulum, and duty response over eight seconds after handover. |

The `figures/` folder also contains [fig_lengkap.png](figures/fig_lengkap.png) and [fig_hw_residual.png](figures/fig_hw_residual.png).

## Firmware and experiment data

**Plant measurement.** The [measurement kit README](Program-%28Code%29/Pengukuran-Kit-Pendulum/README.md) describes the ESP32 wiring, the [firmware](Program-%28Code%29/Pengukuran-Kit-Pendulum/esp32_pengukuran_pendulum/esp32_pengukuran_pendulum.ino), and the serial menu in [pend_log.m](Program-%28Code%29/Pengukuran-Kit-Pendulum/pend_log.m). The menu covers encoder calibration, motor dead zone, free oscillation, PRBS, pulses, and coast/brake tests. Recorded `.mat` and `.csv` files are in `data/`. The analysis scripts and their outputs are in `analisis/`.

**Baseline and PDM controllers.** [Swing-Up-Kit-Pendulum](Program-%28Code%29/Swing-Up-Kit-Pendulum/README.md) contains the earlier PWM firmware, its MATLAB host, and `data/` recordings for two kits and several trigger and feedforward settings. [Swing-Up-Kit-Pendulum_PDM](Program-%28Code%29/Swing-Up-Kit-Pendulum_PDM/README.md) replaces continuous PWM with a first-order sigma-delta PDM. Its folder contains a separate firmware, host, and five test recordings. Consult each README for its build and bench status.

**Combined open-loop and closed-loop studies.** [OL-CL_Record-rev](Program-%28Code%29/OL-CL_Record-rev/README.md) combines the PDM controller with open-loop and closed-loop recording in one firmware and host. The later [timer-PDM firmware](Program-%28Code%29/OL-CL_Record-rev-timer/README.md) moves the modulator into a timer ISR. It is the main firmware for the report; its README documents the commands, estimator variants, recovery logic, logs in `data/` and `data_v1/` through `data_v5/`, and bench results. Hardware balance after handover has not yet passed, and some newer modes have only been compiled or simulated. Treat the firmware as experimental and follow its wiring and safety instructions before powering the motor.

## Status and limitations

- The final-report simulation results are based on the nominal model. They do not demonstrate that the same performance is achieved on the physical kit.
- The hardware work has unresolved balance and static-friction issues; the firmware README gives the most detailed account of their current status.
- No explicit license is included. The code, documents, and data remain the property of their respective authors.
