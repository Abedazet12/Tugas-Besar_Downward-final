# Inverted Pendulum on a Cart — EL4031 Final Project

This repository brings together the models, control designs, implementation, and test data for an inverted pendulum on a cart (Kit 2). The controller swings the pendulum up from its hanging position, takes over as it approaches the upright position, and keeps it balanced with LQR. The hardware implementation uses an ESP32, quadrature encoders, a DC motor, and an L298N driver.

The repository documents the work that has been completed, including simulations, telemetry logs, plant identification data, and working notes. It is not the final report.

## Contents

[Repository layout](#repository-layout) · [Working documents](#working-documents) · [Simulations and control design](#running-the-simulations-and-control-design) · [Firmware](#running-the-firmware) · [Results and limitations](#results-and-limitations) · [License](#license)

## Repository layout

| Location | Contents |
|---|---|
| [Matlab/](Matlab/) | Plant parameters, nonlinear model, linearization, LQR design, swing-up, estimators, verification, and uncertainty analysis. |
| [Program-(Code)/](Program-%28Code%29/) | ESP32 firmware, the MATLAB host, measurement tools, and several firmware versions and experiment logs. The main report firmware is in `OL-CL_Record-rev-timer`. |
| [Paper-&-References/](Paper-%26-References/) | Reference PDFs on modeling, LQR, and swing-up control of pendulums. |
| [Daftar_Pekerjaan_Tersisa.md](Daftar_Pekerjaan_Tersisa.md) | A working note on project status and remaining tasks, written in Indonesian. |
| `*.docx` and `Rules-Tugas-Besar.pdf` | Working documents covering model derivation, identification, control design, measurement protocols, and assignment requirements. Most are in Indonesian. |
| [Session Summary/](Session%20Summary/) | A short handoff note from an earlier analysis. |
| `workspace-old-implementation/`, `workspace-old-v3/` | Copies of older implementations and results. They are kept as archives rather than as the main reference. |

## Working documents

These working documents are a useful starting point for understanding the design:

- [Model derivation](Penurunan_Model_Inverted_Pendulum_Cart_rev.docx)
- [LQR controller and handover criteria](Desain_Kontroler_LQR_dan_Syarat_Handover.docx)
- [Swing-up and estimator design](Desain_Swing-Up_dan_Estimator.docx)
- [Swing-up control method and strategy](Metode_dan_Strategi_Kontrol_Swing-Up_Inverted_Pendulum.docx)
- [Pendulum model parameter analysis (old-v1)](Analisis_Parameter_Model_Pendulum_old-v1.docx)
- [Parameter measurement and experiment protocol (rev 3.0, amended)](Protokol_Pengukuran_dan_Percobaan_Parameter_Model_Pendulum_rev3.0_amandemen.docx)

## Running the simulations and control design

The MATLAB scripts were developed and run with MATLAB R2024b. Each design folder adds the dependencies it needs to the search path. For example, from the repository root:

```matlab
cd Matlab/lqr
desain_lqr
cd ../swingup
simulasi_swingup
```

`desain_lqr` generates `lqr/hasil/desain_lqr.mat`, which several subsequent scripts use. [Matlab/README.md](Matlab/README.md) gives the full run order, approximate run times, and a description of each folder. Simulation outputs and figures are already stored in the relevant `hasil/` subfolders, so the existing results can be inspected before rerunning the scripts.

The earlier PWM and PDM implementations and their recordings are in `Program-(Code)/Swing-Up-Kit-Pendulum` and `Program-(Code)/Swing-Up-Kit-Pendulum_PDM`. The MATLAB firmware consistency check reads the earlier PWM sketch, not the timer firmware.

## Running the firmware

**Before running the hardware:** read [Safety and setup](#safety-and-setup).

### Build and upload

The report's main ESP32 firmware is [OL-CL_Record-rev-timer](Program-%28Code%29/OL-CL_Record-rev-timer/README.md), with its sketch in `Program-(Code)/OL-CL_Record-rev-timer/esp32_olcl_timer` and MATLAB host `olcl_host.m`. The sketch folder includes `swingup_core.cpp`, `swingup_core.h`, and the three `elo_*.h` variants. Arduino-ESP32 supplies the platform headers; the firmware comments target an ESP32 Dev Module with core 2.0.x or 3.x, and the timer README refers to core 2.0.15. See that README and host for the timer-specific protocol and setup.

The earlier baseline controller firmware is in `Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup`. It was built with Arduino-ESP32 core 2.0.15. The following commands show how to compile and upload it with `arduino-cli`:

```powershell
arduino-cli compile --fqbn esp32:esp32:esp32 "Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup"
arduino-cli upload --fqbn esp32:esp32:esp32 -p COM5 "Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup"
```

### Baseline MATLAB host

This example shows how to use the MATLAB host, with the serial port set for your device:

```matlab
cd('Program-(Code)/Swing-Up-Kit-Pendulum')
sw_fw_host('open','COM5')
sw_fw_host('cmd','ZERO')
R = sw_fw_host('arm', 12, struct('trigCart',false,'visc',true));
sw_fw_host('close')
```

### Safety and setup

Run `ZERO` with the cart centered on the rail and the pendulum hanging down. The [firmware README](Program-%28Code%29/Swing-Up-Kit-Pendulum/README.md) documents the pin map, encoder scales, motor direction, serial protocol, safety parameters, and bench procedure. Read it and check the wiring and polarity before applying power to the motor. The firmware is not a certified safety system, so provide a physical way to disconnect motor power.

### Other firmware and tools

The [Swing-Up-Kit-Pendulum_PDM](Program-%28Code%29/Swing-Up-Kit-Pendulum_PDM/README.md) firmware is an experimental variant that replaces PWM with a sigma-delta modulator. That variant has not been tested on hardware. The [Pengukuran-Kit-Pendulum](Program-%28Code%29/Pengukuran-Kit-Pendulum/README.md) and [Pengukuran-Kit-Pendulum_nominal-kontroler](Program-%28Code%29/Pengukuran-Kit-Pendulum_nominal-kontroler/README.md) folders contain tools for measuring the plant. Some other folders hold older versions or experiment snapshots; check each folder's README before using it.

## Results and limitations

- **Cascade simulation.** The [swing-up simulation summary](Matlab/swingup/hasil/simulasi_swingup.txt) reports that 36/36 runs achieved handover and were caught: nine initial conditions for each of four estimator configurations. The simulation uses the `old-v1` model, either finite-difference or ELO estimation, and a 2 ms control period. The maximum cart excursion in the finite-difference group was 91.8 mm.
- **Hardware logs.** The [firmware data folder](Program-%28Code%29/Swing-Up-Kit-Pendulum/data/) contains 16 `fw_k*.mat` logs covering two kits, two trigger settings, two viscous feedforward settings, and two repetitions with the finite-difference estimator. The [project work list](Daftar_Pekerjaan_Tersisa.md) reports that all 16 runs reached balance mode. The raw logs are available for reanalysis.
- **Cart oscillation during balance.** The [cart amplitude analysis](Matlab/analisis-amplitudo-cart-balance/README.md) found that the pendulum could remain upright while the cart oscillated with a range of 57–201 mm. The main cause was the static friction dead zone. A PDM simulation in [alternatif-solusi-amplitudo-cart](Matlab/alternatif-solusi-amplitudo-cart/README.md) reduced the peak-to-peak oscillation from 34.9 mm to 2.0 mm, but that result has not yet been verified on hardware.
- **Plant parameters.** The original design uses the `old-v1` parameters. [Matlab/robust_2kit/README.md](Matlab/robust_2kit/README.md) contains a new evaluation using the fitted parameters for Kit 2 and Kit 3. That folder also records a discrepancy between predictions from the fitted model and the behavior observed on the hardware.

Hardware tests with the ELO estimator, closed-loop disturbance tests, the final IEEE report, slides, and video were still unfinished according to the [project work list](Daftar_Pekerjaan_Tersisa.md) dated 8 December 2026. That list is a working note and does not replace an evaluation of the most recent data.

## License

No explicit license is included. The code, documents, and data remain the property of their respective authors.
