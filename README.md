# Bicycle Stabilisation

A MATLAB control-engineering study that analyzes the **self-stability** of the linearized benchmark bicycle model (*Meijaard et al., 2007*) across forward velocity and designs a **PID steering controller** to stabilize the bicycle at an unstable low speed (`v = 2.0 m/s`).

---

## Project Contents

| File | Description |
| :--- | :--- |
| `bicylcle.m` | Self-contained MATLAB script implementing the benchmark state-space model, velocity-sweep eigenvalue analysis, PID synthesis, frequency/root-locus analysis, and closed-loop step simulation. |

---

## Mathematical Model

The script uses the canonical linearized second-order equations of motion for the benchmark bicycle with lean angle $\phi$ and steering angle $\delta$:

$$M \ddot{q} + v C \dot{q} + \left(g K_0 + v^2 K_2\right) q = \tau, \quad q = \begin{bmatrix}\phi \\ \delta\end{bmatrix}$$

rewritten in first-order state-space form with state vector $x = [\phi,\; \delta,\; \dot{\phi},\; \dot{\delta}]^T$, steering-torque input $T_\delta$, and lean-angle output $y = \phi$:

$$A(v) = \begin{bmatrix} 0_{2\times 2} & I_2 \\ -M^{-1}(g K_0 + v^2 K_2) & -M^{-1}(v C) \end{bmatrix}, \quad B = \begin{bmatrix} 0_{2\times 1} \\ M^{-1}\begin{bmatrix}0 \\ 1\end{bmatrix} \end{bmatrix}, \quad C_{\text{mat}} = \begin{bmatrix}1 & 0 & 0 & 0\end{bmatrix}$$

### Benchmark Matrices Used
- **Gravitational acceleration:** `g = 9.81 m/s²`
- **Mass matrix `M`:** `[80.81722, 2.31941; 2.31941, 0.29710]`
- **Damping/velocity matrix `C`:** `[0, 33.86641; -0.85038, 2.86851]`
- **Gravity stiffness matrix `K0`:** `[-80.95, -2.59952; -2.59952, -0.80329]`
- **Velocity-squared stiffness matrix `K2`:** `[0, 76.59734; 0, 2.65432]`

---

## Analysis Pipeline

1. **Stability Sweep (`v = 0` to `10 m/s`, step `0.1 m/s`):** Computes the eigenvalues of `A(v)` and plots their real parts against velocity (`figure(1)`), highlighting the natural self-stability window (~`4.3 m/s` weave-stable to `6.0 m/s` capsize-unstable).
2. **Low-Speed Plant (`v_design = 2.0 m/s`):** Builds `sys_ss` and converts it to the SISO transfer function `sys_tf` (steering torque → lean angle) in the unstable low-speed regime.
3. **PID Controller Synthesis:** Tunes a PID compensator using `pidtune(sys_tf, 'PID')` and forms open-loop `L = C_pid * sys_tf` and unity-feedback closed-loop `T = feedback(L, 1)`.
4. **Classical Stability Plots (`figure(2)`):** 2×2 dashboard showing:
   - Open-loop Root Locus (`rlocus(sys_tf)`)
   - Compensated Root Locus (`rlocus(L)`)
   - Bode plot & stability margins (`margin(L)`)
   - Nyquist plot (`nyquist(L)` zoomed to `[-2, 2] × [-2, 2]`)
5. **Time-Domain Validation (`figure(3)`):** Closed-loop step response (`step(T)`) of lean angle (rad).

---

## Requirements

- **MATLAB**
- **Control System Toolbox** (`ss`, `tf`, `pidtune`, `feedback`, `rlocus`, `margin`, `nyquist`, `step`)

---

## Usage

Run directly from MATLAB in this directory:

```matlab
bicylcle
```

The tuned PID gains and info summary are printed to the MATLAB Command Window, and three figures (`Eigenvalue Real Parts vs. Forward Velocity`, `Stability Analysis 2x2`, and `Closed-Loop Step Response`) are generated automatically.

> **Note:** The script filename is spelled `bicylcle.m`. Keep that exact spelling when invoking it from MATLAB.
