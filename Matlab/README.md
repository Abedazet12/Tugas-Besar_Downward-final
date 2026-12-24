# Matlab — control design and simulation

This folder contains the MATLAB implementation of the pendulum-cart model, controller design, simulations, and model verification. Numerical parameters are defined once in `parameter_plant.m`, swing-up gains in `gain_swingup.m`, and handover conditions in `syarat_handover.m`. The scripts add the folders they need to the MATLAB path.

## Current layout

| Folder | Scripts | Purpose |
|---|---|---|
| `Matlab/` | `parameter_plant.m`, `gain_swingup.m`, `syarat_handover.m`, `fig_laporan.m` | Shared parameters and constraints, plus the standalone report-figure generator. |
| `bersama/` | `lin_model.m`, `plant_deriv.m`, `rk4_prop.m`, `wrap_pi.m` | Linearized model, nonlinear plant dynamics, RK4 integration, and angle wrapping. |
| `lqr/` | `desain_lqr.m`, `catch_area.m`, `sapuan_catch.m`, `uji_robust_lqr.m` | LQR gain selection, catch-region sweep, and robustness analysis. `desain_lqr.m` produces the gain used by the final simulation. |
| `swingup/` | `desain_swingup.m`, `sapuan_parameter.m`, `simulasi_swingup.m`, `uji_robust_swingup.m`, `cermin_firmware.m` | Swing-up gain design, parameter sweep, cascade simulation, robustness study, and the MATLAB mirror of the firmware control loop. |
| `estimator/` | `varian_elo.m`, `elo_gain.m`, `desain_elo.m` | Three ELO variants, the fixed-gain observer calculation, and the design script that writes the observer outputs. |
| `simulasi-laporan/` | `parameter_laporan.m`, `sim_laporan.m`, `jalankan_laporan.m`, `gambar_laporan.m` | Final-report simulations for balance-only and swing-up through balance, for finite-difference and ELO estimators. |
| `verifikasi_model/` | `verifikasi_model_pendulum.m` | Independent verification of the nonlinear model and its parameters. |

Each study keeps its outputs in its own `hasil/` directory. The `hasil/` folders currently contain the saved outputs from these scripts.

## Running the scripts

Run the following from the repository root. The first two scripts generate the design inputs used by the final simulation.

```matlab
cd Matlab/lqr
desain_lqr

cd ../estimator
desain_elo

cd ../swingup
desain_swingup
simulasi_swingup
```

Additional LQR and swing-up studies are available in their respective folders: `sapuan_catch`, `uji_robust_lqr`, `sapuan_parameter`, and `uji_robust_swingup`. The standalone model check is run from `verifikasi_model`:

```matlab
verifikasi_model_pendulum
```

The final-report entry point is:

```matlab
run(fullfile('Matlab','simulasi-laporan','jalankan_laporan.m'))
```

It writes `ringkasan_laporan.txt`, `ringkasan_laporan.json`, `simulasi_laporan.mat`, and the two figures under `simulasi-laporan/hasil/`.

### Dependency needed by the final simulation

`sim_laporan.m` calls `modulator_pdm` to turn the requested duty into pulses for the PDM plant model. That helper previously lived in `Matlab/alternatif-solusi-amplitudo-cart/modulator_pdm.m`, which is no longer in the working tree. `parameter_laporan.m` also adds that removed folder to the path. Restore the helper from the repository history, or provide an equivalent function on the MATLAB path, before rerunning `jalankan_laporan.m`. The saved results in `simulasi-laporan/hasil/` were produced before the folder was removed and remain available.

The other simulation scripts listed above do not call `modulator_pdm`; they use their own plant and controller implementations.

## Output conventions

- `phi = 0` at upright; the state is `z = [x; phi; xdot; phidot]`.
- `u` is normalized motor duty, saturated to `|u| <= 1`; `x` and angles use SI units.
- Plant parameters are sourced from `parameter_plant.m`. The ELO design reads those parameters through `elo_gain.m`, and `simulasi-laporan/parameter_laporan.m` loads the saved LQR and ELO results directly.
- `fig_laporan.m` is a standalone generator for an older set of report figures. It is not called by `simulasi-laporan/jalankan_laporan.m`.
