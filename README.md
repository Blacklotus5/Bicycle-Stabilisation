# Bicycle Stabilisation

This project is a MATLAB control study of the linearized benchmark bicycle model (Meijaard et al., 2007). It checks how the natural stability of the bicycle changes with forward speed and then designs a PID steering controller to keep it stable at a slow, otherwise unstable speed (`v = 2.0 m/s`).

## Contents

- `bicylcle.m` - A single self-contained MATLAB script containing the state-space model, velocity sweep, PID tuning, classical stability plots, and closed-loop step simulation.

## Model Overview

The script starts from the linearized second-order equations for lean angle `phi` and steering angle `delta`:

```text
M * q_ddot + v * C * q_dot + (g * K0 + v^2 * K2) * q = tau
```

It rewrites this in first-order state-space form using the state vector `[phi, delta, phi_dot, delta_dot]`, steering torque as the input, and lean angle as the output.

Benchmark constants used in the script:

- Gravity: `g = 9.81 m/s^2`
- Mass matrix `M`: `[80.81722, 2.31941; 2.31941, 0.29710]`
- Velocity matrix `C`: `[0, 33.86641; -0.85038, 2.86851]`
- Gravity stiffness matrix `K0`: `[-80.95, -2.59952; -2.59952, -0.80329]`
- Velocity-squared stiffness matrix `K2`: `[0, 76.59734; 0, 2.65432]`

## What the Script Does

1. Sweeps forward speed `v` from `0` to `10 m/s` in steps of `0.1 m/s`, computes eigenvalues of `A(v)`, and plots their real parts (`figure(1)`). This shows the natural self-stability window from roughly `4.3 m/s` to `6.0 m/s`.
2. Builds the state-space system and SISO transfer function `sys_tf` at `v_design = 2.0 m/s`.
3. Tunes a PID controller with `pidtune(sys_tf, 'PID')` and forms the open-loop system `L` and unity-feedback closed-loop system `T`.
4. Draws a 2x2 plot window (`figure(2)`) with the open-loop root locus, compensated root locus, Bode plot with margins, and zoomed Nyquist plot (`[-2, 2]` on both axes).
5. Plots the closed-loop step response of lean angle (`figure(3)`).

## Requirements

- MATLAB
- Control System Toolbox (`ss`, `tf`, `pidtune`, `feedback`, `rlocus`, `margin`, `nyquist`, `step`)

## How to Run

Open MATLAB in this folder and run:

```matlab
bicylcle
```

The tuned PID gains and tuning summary print in the Command Window, and the three figures open automatically.

## Note

The script file is spelled `bicylcle.m`. Keep that exact spelling when running it from MATLAB.
