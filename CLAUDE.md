# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is a MATLAB-based educational platform for **Integrated Chassis Control (ICC)** — an undergraduate control systems term project. The provided infrastructure includes a multi-DOF vehicle plant, 13 ISO/FMVSS test scenarios, a driver model, and KPI measurement tools. Students design the four controller functions (`ctrl_lateral.m`, `ctrl_longitudinal.m`, `ctrl_vertical.m`, `ctrl_coordinator.m`).

**Language**: MATLAB (R2023b+). No compilation step — all files are interpreted `.m` scripts/functions.

## Commands

All MATLAB commands are run from the `icc-project/` directory.

### Initialize environment (required before anything else)
```matlab
run('scripts/utils/init_project.m')
```

### Run full benchmark (6 P1 scenarios, controller OFF vs ON)
```matlab
run('scripts/run_icc_benchmark.m')
```

### Run a single scenario
```matlab
[result, kpi] = run_icc_scenario('A1', '14dof', 'Controller', 'on', 'SavePlot', false);
```
Scenario IDs: `A1`, `A2`, `A3`, `A4`, `A5`, `A6`, `A7`, `B1`, `B2`, `B3`, `C1`, `C2`, `D1`.
Plant models: `'bicycle'`, `'3dof'`, `'7dof'`, `'14dof'`.

### Run unit tests (individual scripts, no test framework)
```matlab
test_bicycle_model      % 2-DOF lateral dynamics
test_plant_14dof        % Full 14-DOF model
test_plant_7dof
test_plant_3dof
test_tire_force
test_plant_interface
```

### Generate grade report (required before submitting)
```matlab
cd icc-project
run('scripts/grade.m')
% → produces icc-project/grade_report.json
```

### Compare solvers
```matlab
run('scripts/utils/compare_solver.m')
```

## Architecture

### Simulation loop (`run_icc_scenario.m`)
The core loop runs at 1 kHz (`SIM.dt = 0.001`). Each step:
1. **Driver** (`driver_dispatch`) → steering angle δ_driver
2. **Scenario** → forced brake command (4-wheel torques)
3. **ICC controllers** (when `Controller='on'`):
   - `ctrl_lateral` → `deltaAdd.steerAngle` + `deltaAdd.yawMoment`
   - `ctrl_longitudinal` → `forceCmd.Fx_total` + `forceCmd.brakeRatio`
   - `ctrl_vertical` → per-wheel damping coefficients (4×1)
   - `ctrl_coordinator` → final actuator allocation: `steerAngle`, `brakeTorque(4×1)`, `dampingCoeff(4×1)`
4. **Plant** (`plant_step` / `plant_dispatch`) → integrates vehicle dynamics
5. **Tire forces** (Magic Formula Pacejka, 4-parameter)
6. **Logging** → KPI computation post-loop

### Plant models (selectable via `SIM.plantModel`)
| Model | States | Use case |
|---|---|---|
| `bicycle` | 2 (vx, yaw) | Fast lateral-only design |
| `3dof` | 3 (vx, vy, r) | Longitudinal + lateral + yaw |
| `7dof` | 7 (above + roll/pitch + wheel speeds) | Add suspension roll |
| `14dof` | 14 (7dof + wheel hop + suspension travel ×4) | Full grading model |

Grading always uses `14dof`.

### Controller interface (student-editable files)
The four controller files live at `scripts/control/`:

- **`ctrl_lateral.m`** — `(yawRateRef, yawRate, slipAngle, vx, ctrlState, CTRL, LIM, dt)` → `deltaAdd.{steerAngle, yawMoment}`
- **`ctrl_longitudinal.m`** — `(vxRef, vx, ax, ctrlState, CTRL, LIM, dt)` → `forceCmd.{Fx_total, brakeRatio}`
- **`ctrl_vertical.m`** — `(suspState, ctrlState, CTRL, dt)` → `verCmd.dampingCoeff(4×1)`
- **`ctrl_coordinator.m`** — `(latCmd, lonCmd, verCmd, vx, VEH, CTRL, LIM)` → `actAdd.{steerAngle, brakeTorque(4×1), dampingCoeff(4×1)}`

Starter templates are in `scripts/control/starter/`. These are the starting points — copy to `scripts/control/` and fill in the `%% TODO` sections.

Helper functions (read-only): `calc_bicycle_model.m`, `calc_ref_yaw_rate.m`, `calc_tire_force.m`.

### Configuration (`config/sim_params.m`)
Students may only modify:
- `CTRL.*` — controller gains (LAT/LON/VER/COORD sub-structs)
- `LIM.*` — actuator limits
- `SIM.solver` — ODE integrator (`'ode45'`/`'ode23'`/`'ode15s'`/`'rk4'`/`'euler'`)

Modifying vehicle parameters (`VEH.*`, `TIRE.*`) or `SIM.dt` invalidates grading.

If `SIM.vehicleSet = 'bmw5_cm15'` and the CarMaker file at `SIM.cm_vehicleFile` doesn't exist, it silently falls back to `'generic'` parameters — this is expected on student machines.

### Grading (`scripts/grade.m` + `.github/workflows/classroom.yml`)
- `grade.m` runs all 6 P1 scenarios (OFF + ON), scores 15 KPIs, and writes `grade_report.json`
- The JSON includes a `ctrl_signature` (SHA256 of the four `ctrl_*.m` files concatenated)
- GitHub Actions **does not run MATLAB** — it validates `grade_report.json` schema and recomputes `ctrl_signature` to detect tampering
- Scoring: each KPI is compared to a threshold; baseline must be improved or score is 0

### KPI library (`scripts/utils/kpi/`)
Eight KPI helper functions called by `run_icc_scenario.m`:
`kpi_yawrate_response`, `kpi_braking`, `kpi_abs_slip`, `kpi_sine_with_dwell`, `kpi_lateral_path_deviation`, `kpi_tire_utilization`, `kpi_ltr` (lateral transfer ratio), `kpi_ride_iso2631`.

## Key Constraints

- `SIM.dt = 0.001` (1 kHz) is fixed — do not change it
- Controller functions must not use `global` variables or branch on scenario ID
- `ctrl_*.m` must run error-free through all 6 P1 scenarios or the quantitative score is 0
- After modifying any `ctrl_*.m`, re-run `grade.m` to regenerate `grade_report.json` — mismatched `ctrl_signature` fails CI
- Files outside `scripts/control/ctrl_*.m`, `config/sim_params.m` (CTRL/LIM sections only), `scripts/student_info.m`, and `docs/report.md` must not be modified

## Submission Checklist

```bash
git add icc-project/scripts/control/ctrl_lateral.m \
        icc-project/scripts/control/ctrl_longitudinal.m \
        icc-project/scripts/control/ctrl_vertical.m \
        icc-project/scripts/control/ctrl_coordinator.m \
        icc-project/scripts/student_info.m \
        icc-project/grade_report.json \
        icc-project/docs/report.md
git commit -m "Final submission: <student_id>"
git push origin main
```
