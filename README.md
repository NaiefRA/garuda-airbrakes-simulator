# Garuda airbrakes: 6-DOF flight sim and apogee controller

MATLAB simulation used to design and test the Garuda airbrake apogee controller
(IREC 2026). Quaternion 6-DOF rocket model with an airbrake deployment state,
a 4D CFD-derived apogee predictor, and several controllers (sliding mode is the
main one), plus parameter sweeps and Monte Carlo robustness studies.

## How to run

Open MATLAB in this folder and run one of the scripts at the top level. Each one
calls `setupPaths()` itself, so nothing needs adding to the path by hand.

| Script | What it does |
|---|---|
| `run_flight.m` | One flight, with plots. Set `AIRBRAKES = false` for a passive flight. |
| `run_smc_sweep.m` | Grid search over SMC gains. Writes `results/tuning_results_SMC.csv`. |
| `run_monte_carlo_controller.m` | Controller robustness: disperses thrust, drag, mass, wind, coast delay, min deploy altitude. |
| `run_monte_carlo_vehicle.m` | Vehicle dispersions: launch angles, wind, mass, CD, thrust, CG, inertia. Writes `results/mc_results.csv`. |

## Where things live

```
config/buildNominalParams.m   every parameter (rocket, environment, airbrakes, controllers)
src/dynamics/                 equations of motion, aero, atmosphere, wind, motor
src/airbrakes/                controller, actuator model, airbrake drag
src/sim/                      runFlight (boost + coast integration), launch/ground helpers
src/io/                       OpenRocket CSV loaders, projectFile path helper
src/analysis/                 post-processing, plots, static margin
tools/                        checkApogeeTable (4D table sanity checks), compareDragFits
data/                         OpenRocket export, 4D apogee table, motor and CD data
results/                      outputs from the sweep and Monte Carlo scripts
```

To change a parameter, edit `config/buildNominalParams.m`. `run_smc_sweep.m`
overrides the gains it sweeps (and currently locks min deploy altitude at 1700 m).

## Controller in one paragraph

After burnout plus a coast delay, the controller predicts apogee as current
altitude plus a lookup from the 4D table (altitude, Mach, airbrake deflection,
flight-path inclination). The SMC uses the sliding surface `S = c*e + de/dt` on
the apogee error, with a `tanh(S/Phi)` boundary layer and a gain scaled by
`(V/v_burnout)^v_exp`. Commands are clamped to [0, 1] (airbrakes can only add
drag), forced closed below `min_deploy_alt`, and passed through a rate-limited
actuator model.

## Known issues (not fixed yet)

- **Predictor always uses deflection = 0.** `airbrakeControl` reads
  `params.ab_ctrl.last_delta`, but `rocketEOM` only updates its own local copy of
  `params` (MATLAB passes structs by value), after the controller has run. The
  table lookup therefore always uses the retracted slice. Fix to try: pass
  `delta_actual` in `ctrl_state` and use it in the controller.
- **Controller runs inside the ODE right-hand side.** Its persistent state
  (`prev_err`, `int_err`) updates on every solver stage, including rejected
  steps, so `err_dot` is not taken at real control ticks.
- The two Monte Carlo scripts integrate the coast with `ode113`; `runFlight`
  uses `ode23`.
- `loadRocketData` fits CLa, CMa, CMq, CNb from a placeholder reference table, not
  from CFD.

## Data

- `data/open_rocket_datas_9April.csv`: OpenRocket export (motor, mass, CG/CP, CD vs time).
- `data/apogee_table_4d.mat`: precomputed apogee gain table used by the predictor.
- `data/archive/apogee_table.mat`: older table, not used by the code.
- `results/archive/`: outputs from earlier sweeps.
