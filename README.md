# BFR Lapsim r1.3

Quasi-steady-state lap time simulator for FSAE vehicles. Simulates all four dynamic events (Endurance, Autocross, Acceleration, Skidpad) and scores them against 2025 FSAE Michigan reference times.

## Quick start

```matlab
% From the project root — run once per MATLAB session
run('setup.m')

% Open the GUI
Lap_Sim_Sweep_UIv12
```

`setup.m` adds all subdirectories to the MATLAB path so all functions resolve correctly.

## Architecture

The simulator is a **quasi-steady-state (QSS)** lap time simulator. It does not integrate equations of motion in time. Instead it pre-computes a performance envelope (the GGV) that describes the car's maximum acceleration in every direction at every speed, then uses that envelope to integrate a velocity profile along a discretized track.

```
Lap_Sim_Sweep_UIv12        UI — reads parameters, plots results
  └── lapSimFuncV5.m        orchestrates all four events + scoring
        ├── makeCar2.m      build car struct from parameters
        ├── makeGGVc.m      compute performance envelope (GGV)
        │     ├── corneringForce.m   lateral balance solver
        │     │     ├── loadTransfer.m
        │     │     └── tire.m
        │     └── longForce.m        longitudinal force solver
        │           ├── loadTransfer.m
        │           └── tire.m
        └── lap.m           forward-backward velocity integration
              └── makeTrackFunc2.m   parse CSV track data
```

**Key concept — the GGV:** `makeGGVc` sweeps a range of turning radii and speeds and solves for the car's maximum lateral and longitudinal acceleration at each point. The results are stored as cubic splines that `lap.m` queries at every track segment. This is what makes parameter sweeps fast — the GGV is built once per car configuration, not once per track segment.

## Vehicle parameters

All parameters are passed to `makeCar2` (directly or through `lapSimFuncV5`/the UI). Defaults represent BFR's 2025 car.

| Parameter | Default | Description |
|---|---|---|
| `mass` | 268 kg | Total vehicle mass including driver |
| `h_cg` | 0.303 m | CG height |
| `tw` | 1.245 m | Trackwidth (front = rear assumed) |
| `wb` | 1.530 m | Wheelbase |
| `wdf` | 0.50 | Front weight distribution fraction |
| `lltd` | 0.50 | Lateral load transfer distribution — fraction to front axle |
| `cla` | 2.70 m² | Downforce coefficient × reference area (ClA) |
| `cda` | 1.00 m² | Drag coefficient × reference area (CdA) |
| `cop` | 0.50 | Aerodynamic center of pressure, fraction from front |
| `finalGear` | 40/11 ≈ 3.636 | Final drive ratio |
| `powerMultiplier` | 1.0 | Scales the torque file (1.0 = no scaling) |
| `rollStiff` | 40 000 N/m | Front roll stiffness; rear is computed from LLTD |
| `camberGain` | 0 | Camber gain [rad/rad] — camber change per radian of chassis roll |

**Torque curve:** loaded from `data/powertrain/torque_curve.xlsx` (two columns: RPM, Nm). A cubic spline is fit to the data. Set `powerMultiplier` to scale the entire curve.

**Hardcoded constants:**
- Tire radius: 0.2032 m (8-inch radius)
- Primary gear: 19/9 ≈ 2.111
- Gear ratios (1st–6th): 2.667, 1.938, 1.611, 1.409, 1.261, 1.167
- Redline: 13 500 RPM
- Drivetrain efficiency: 0.90
- Brake bias: 0.70 front

## Physics modules

### `loadTransfer.m`
Returns a 2×2 matrix of wheel loads `[FL, FR; RL, RR]` accounting for static weight, lateral load transfer (split by LLTD), longitudinal load transfer, and aerodynamic downforce distributed by center of pressure.

### `tire.m`
Pacejka-based model with:
- Load-sensitive friction coefficients (`mu_y` and `mu_x` decrease as Fz increases above the reference load)
- Nonlinear Fy saturation: `Fy = D·sin(C·atan(B·α))` where `D = mu_y·Fz·(1 - k_gamma·IA²)`
- Camber thrust: `Fy_camber = Cgamma·IA`
- Friction ellipse coupling: `Fx = mu_x·Fz·sqrt(1 - (Fy_slip/D)²)`

Tire parameters are tunable at the top of `tire.m`. Targets: `mu_y0 = 1.85`, `mu_x0 = 1.90`, `Ca0 = 22 000 N/rad`, `Fz0 = 650 N`.

### `corneringForce.m`
Given a guessed lateral acceleration and turning radius, returns the actual lateral acceleration and yaw moment by:
1. Computing wheel loads via `loadTransfer`
2. Computing roll angle: `phi = Ay·m·cg / (rgf + rgr)`
3. Applying camber gain to outer tires: `IA_outer = -iag·phi`
4. Applying Ackermann slip angle offset: `dAlpha = tw/(2R)` added/subtracted per tire
5. Summing tire forces

### `longForce.m`
Returns maximum longitudinal acceleration at a given speed:
- **Braking:** brake bias splits demand between axles; whichever axle reaches its tire limit first caps total braking force
- **Acceleration:** rear-wheel drive only; gear is selected to stay below redline; engine torque × drivetrain efficiency is compared to rear tire traction; the minimum wins

### `makeGGVc.m`
Builds the GGV via two nested fixed-point iterations for cornering, and one for longitudinal:

**Cornering:** For each radius R ∈ {3, 6, …, 30} m, an outer loop adjusts front/rear slip angles until yaw moment Mz → 0 (balanced car), while an inner loop finds the self-consistent Ay that results from those slip angles.

**Longitudinal:** For each speed V ∈ {3, 6, …, 36} m/s, iterates on acceleration guess until `longForce` output matches the input (because load transfer depends on acceleration).

### `lap.m`
Forward-backward integration:

1. **Forward pass** — car accelerates from the start, limited at each segment by corner speed from the GGV. Friction ellipse reduces available longitudinal acceleration when lateral demand is nonzero.
2. **Backward pass** — car brakes from the end of the track backward. Same logic with decel spline.
3. **Combine:** `Vs = min(Vforward, Vbackward)` — the physically achievable speed at each point.
4. **Lap time:** `sum(lengths ./ Vs)`.

## Track data

Tracks are CSV files with the OpenTRACK format. Header rows 1–12 contain metadata; data starts at row 14.

Required columns (in order): distance [m], speed [m/s], yaw rate [rad/s], lateral acceleration [m/s²], elevation [m], banking [deg], grip factor, sector.

Curvature is extracted from logged data as `κ = ay/v²`, smoothed with a 0.1 s moving average, then resampled to a 1-meter uniform grid.

Track files live in `data/tracks/`. The two active tracks are:
- `michigan_enduro_2025_L6_v1.csv` — endurance lap
- `autox_2025_r2.csv` — autocross course

## Running simulations

### GUI (recommended)

Open `Lap_Sim_Sweep_UIv12` after running `setup.m`. The UI has two modes:

**Single sim** — enter baseline parameters and click "RUN SINGLE SIM". Plots simulated velocity vs. distance overlaid on actual telemetry from the endurance track.

**Sweep** — select up to two parameters to sweep, set min/max/steps, and click "RUN SWEEP". Results are plotted as score vs. parameter (1D) or contour heatmaps (2D).

**Manual sweep** — enter a table of specific (Var1, Var2) value pairs to compare named configurations.

### Programmatic

```matlab
run('setup.m')

% Build a car
car = makeCar2(260, 0.300, 1.250, 1.530, 0.48, 0.52, 3.0, 1.1, 0.50);

% Build GGV
ggv = makeGGVc(car);

% Run a single event
[lapTime, dat] = lap(car, ggv, 'michigan_enduro_2025_L6_v1.csv');

% Run all events and get FSAE scores
[pts, enduro, autox, skidpad, accel, dat] = lapSimFuncV5( ...
    260, 0.300, 1.250, 1.530, 0.48, 0.52, 3.0, 1.1, 0.50);
```

## Scoring

All events use the FSAE proportional formula:

```
score = max_pts × (T_max/T_your - 1) / (T_max/T_min - 1) + base_pts
```

Reference times (`T_min`) are hardcoded to **2025 FSAE Michigan** results. Update `lapSimFuncV5.m` lines 35, 64, 70, 80 for subsequent years.

| Event | T_min | T_max factor | Max pts | Base pts |
|---|---|---|---|---|
| Endurance (10 laps) | 1295.3 s | 1.45× | 250 + efficiency | 25 |
| Autocross | 48.9 s | 1.45× | 118.5 | 6.5 |
| Acceleration | 4.17 s | 1.50× | 95.5 | 4.5 |
| Skidpad | 5.08 s | 1.25× | 71.5 | 3.5 |

Driver consistency corrections are applied: Endurance uses a 0.925 factor (best lap × laps ÷ consistency = total time); Autocross and Skidpad additionally subtract 2.35σ to estimate the best of 4 runs (σ = 0.062 s, fit from 2025 all-team data).

The efficiency score (up to 100 pts added to Endurance) is based on a combined time and fuel ratio relative to the 2025 best team.

## Tests

```matlab
run('setup.m')
cd tests
RunAllTests
```

Tests are organized into `tests/unit/` (tire, load transfer, cornering, longitudinal force) and `tests/integration/` (GGV, lap). Run `RunAllTests.m` to execute all 74 tests.
