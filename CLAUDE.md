# CLAUDE.md

## What this is

VI_discretized_TO (Beck, Nguyen, Duong, Atanasov, Nguyen, "High Accuracy Aerial Maneuvers on Legged Robots using
Variational Integrator Discretized Trajectory Optimization", ICRA 2025). Trajectory optimisation (TO) in which the
dynamics constraints are discretised with a variational integrator (VI: discrete Lagrangian, implicit momentum update
rules `p0`, `p1` at the midpoint) instead of forward Euler, so that the optimised trajectory stays dynamically consistent
for long flight phases (e.g. a 2D A1 quadruped doing a triple backflip off a 3 m platform). MATLAB code: Symbolic Math
Toolbox generates the dynamics, CasADi `Opti` + IPOPT solves the NLP, Simscape/Simulink models replay the result.

## Layout

- `1_SinglePendulum`, `2_DoublePendulum`, `3_CartPole`, `3_5_CartPendulum`, `4_SingleAcrobat`, `5_DoubleAcrobat`,
  `6_Hector_2D` (biped), `7_Quadruped_2D` (A1, the paper's backflip), `8_G1_Biped_2D_WORK_IN_PROGRESS`: each has
  `Main_*.m` (builds and solves the TO, selects `INTEGRATION_METHOD = "Euler" | "VI"`, then plots, animates and runs
  the Simulink model), `get*Struct*.m` (robot as a tree of `Joint` / `Mass` / `Contact` nodes), `animate_*.m`.
- `Utilities/Functions/genDynamics.m` - from the node tree: kinematics, Lagrangian, writes `dynamicsFunctions/` with
  `p<Node>` positions, contact Jacobian `Jf`, Euler `M`, `C`, VI momenta `p0`, `p1`, and `VI_JointTermCon`
  (terminal joint-rate condition, nx > 3). Also `disp_box.m`, `inertiaMat.m`, Hector/G1 Simulink init helpers.
- `Utilities/casadi` (Linux MATLAB CasADi 3.4 binaries), `Utilities/casadi-windows-matlabR2016a-v3.5.1`.
- `SimulinkModels/` - Simscape Multibody models used to validate each TO result (needs Simulink >= R2023b).

## Build / run (upstream)

Open a `Main_*.m` in the MATLAB editor and run it (the script locates itself with
`matlab.desktop.editor.getActiveFilename`). Requires MATLAB with Symbolic Math Toolbox, Simulink, Simscape Multibody.

## Docker (replication, GNU Octave instead of MATLAB)

- `Dockerfile` (`debian:bookworm`): Octave 7.3, octave-symbolic 3.0.1 (SymPy 1.11), official CasADi 3.6.7 Octave
  build (`/opt/casadi`, IPOPT + MUMPS). Copies the example folders and `Utilities/Functions` to `/opt/vito`,
  pre-generates the 7-DOF quadruped dynamics into `/opt/vito/generated` (about 14 min of SymPy at build time), runs
  as user `vito`. CPU only.
- `docker/prepare_main.py` - converts an upstream `Main_*.m` into an Octave script: keeps the section from
  `%% Robot Parameters and Dynamics Generation` to the solve, drops the MATLAB-desktop path setup and the
  plot/animation/Simulink tail, rewrites `X == "abc"` as `strcmp`, lets `VITO_METHOD` override the integration method.
- `docker/octave/genDynamics.m` - Octave/SymPy port of the upstream generator (same equations; output folder from
  `VITO_DYN`; `VITO_SIMPLIFY=0` skips `simplify`; `VI_JointTermCon` written in closed form `Mjb*(Mbb\pBody)` on top
  of the generated `M`). Shadows the upstream file (add `docker/octave` to the path after `Utilities/Functions`).
  For the single pendulum and the cart-pendulum its output matches the MATLAB-generated `dynamicsFunctions/`
  bundled upstream to 1e-15.
- `docker/octave/vito_write_function.m` - `matlabFunction` replacement. Generated files evaluate on doubles; with
  CasADi MX arguments they trace the expression once on SX and call a cached `casadi.Function` (op-by-op MX
  evaluation from Octave is far too slow for the quadruped). Uses `vertcat(horzcat(...))`: `[a, b; c, d]` mixing
  doubles and MX fails in Octave.
- `docker/octave/round.m` - MATLAB-style `round(x, n)`.
- `docker/octave/vito_gen.m` - pre-generates one example's dynamics (used in the Dockerfile).
- `docker/octave/vito_run.m` - runs one example, prints IPOPT status/iterations/objective (and body motion for
  floating-base robots), writes `*_q.csv`, `*_tau.csv`; for contact-free examples replays the optimised torques open
  loop on the continuous dynamics (ode45, linear and zero-order-hold torque) and reports max |q_sim - q_TO|
  (stand-in for the Simulink validation).
- `docker/octave/vito_demo.m`, `docker/run_demo.sh` (default CMD) - single pendulum, double pendulum, cart-pendulum
  with Euler and VI (VI must replay more accurately) and the A1 triple backflip with VI; prints
  `[demo] RESULT: PASS|FAIL`. Other examples can be passed as arguments.

```bash
docker build -t osrr/drcl-usc__vi_discretized_to:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v "$PWD/out:/out" -e VITO_OUT=/out \
    osrr/drcl-usc__vi_discretized_to:demo
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/drcl-usc__vi_discretized_to:demo \
    /opt/vito/docker/run_demo.sh 1_SinglePendulum
```

Known: `3_CartPole` with VI does not converge (IPOPT max iterations) in Octave/CasADi 3.6.7 while Euler does; the
acrobat and Hector examples were not tried. Not available: Simulink/Simscape validation, `animate_*` figures, the G1
work-in-progress example.
