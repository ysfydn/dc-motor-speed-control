# DC Motor Speed Control: PID Design under Actuator Saturation

MATLAB/Simulink project that models a DC motor from first principles, compares P, PI and PID speed controllers, and then redesigns the controller for a realistic **±12 V driver limit** with **anti-windup**.

The main point of the project: the textbook PID meets every specification on paper but needs **1100 V** at start-up. Once the voltage is limited to 12 V it suffers from integrator windup (19 % overshoot, 3.9 s settling). Clamping anti-windup fixes it, and an analytically designed PI meets all requirements without ever reaching the limit.

| Requirement (1 rad/s step) | Textbook PID, no limit | Textbook PID, ±12 V | + clamping anti-windup | **Our PI, ±12 V** |
|---|---|---|---|---|
| Settling time < 2 s | 0.27 s | 3.85 s ✗ | 1.24 s | **1.59 s** |
| Overshoot < 5 % | 0.9 % | 19.4 % ✗ | 0 % | **0 %** |
| Steady-state error < 1 % | 0 | 0 | 0 | **0** |
| Max voltage ≤ 12 V | 1100 V ✗ | 12 V | 12 V | **11.5 V** |

---

## 1. Motor model

Armature-controlled DC motor with the standard textbook parameters from the University of Michigan [Control Tutorials for MATLAB & Simulink](https://ctms.engin.umich.edu/CTMS/index.php?example=MotorSpeed&section=SystemModeling) (CTMS):

| J | b | K | R | L |
|---|---|---|---|---|
| 0.01 kg·m² | 0.1 N·m·s | 0.01 N·m/A | 1 Ω | 0.5 H |

$$L\frac{di}{dt} = V - Ri - K\omega \qquad J\frac{d\omega}{dt} = Ki - b\omega$$

$$G(s) = \frac{\Omega(s)}{V(s)} = \frac{K}{(Js+b)(Ls+R)+K^2} = \frac{2}{s^2 + 12s + 20.02}$$

The model is built in Simulink from the two equations (one integrator per state), not from the transfer function:

![Motor subsystem](results/model_motor_subsystem.png)

## 2. Stage 1: open loop and model verification

`step1_open_loop.m` simulates a 1 V step and compares the Simulink model with the analytical transfer function. The maximum difference is **2·10⁻⁵ rad/s**, i.e. solver tolerance.

- Poles: −2.003 (electrical, ≈ −R/L) and −9.997 (mechanical, ≈ −b/J)
- Steady-state speed: 0.0999 rad/s per volt, settling time 2.07 s, no overshoot

![Open loop](results/01_open_loop.png)

## 3. Stage 2: P, PI and PID

`step2_p_pi_pid.m` closes the loop with the CTMS textbook gains. Every Simulink run is verified against `feedback(C*G,1)`.

| Controller | Overshoot | Settling | Steady-state error | Max voltage |
|---|---|---|---|---|
| P (Kp = 100) | 24.9 % | 0.57 s | 9.1 % | 100 V |
| PI (Kp = 100, Ki = 200) | 30.5 % | 0.77 s | 0 | 101 V |
| PID (Kp = 100, Ki = 200, Kd = 10) | 0.9 % | 0.27 s | 0 | **1100 V** |

What the numbers show:
- **P:** the plant is type 0, so the error is $1/(1+K_pG(0)) = 1/10.99$, i.e. 9.1 %. Increasing Kp cannot fix it: the closed-loop poles are $-6 \pm j\sqrt{2K_p-15.98}$, so the real part is fixed at −6 and only the oscillation grows.
- **PI:** the zero at $-K_i/K_p = -2$ cancels the slow motor pole, the loop reduces to $200/(s(s+10))$ and the overshoot follows exactly from ζ = 0.354.
- **PID:** the response is excellent, but the step in the error passes through the derivative term: $u(0^+) = K_p + K_dN = 100 + 1000 = 1100$ V.

![P, PI, PID](results/02_p_pi_pid.png)

## 4. Stage 3: ±12 V limit and anti-windup

`step3_saturation_aw.m` limits the controller output to ±12 V.

![Saturation and anti-windup](results/03_saturation_aw.png)

**Physical limit.** Holding 1 rad/s already needs 10 V, so only 2 V are left for acceleration. Even with a constant 12 V from t = 0 the motor needs **0.96 s** to reach 98 % of the target; no controller can do better (dotted line).

**Windup.** While the output is stuck at 12 V, the integrator keeps accumulating the large error. It grows to 0.42 rad, while 0.05 rad is all that is needed in steady state. After the speed passes the target it takes ~1.8 s to unwind, so the voltage stays at 12 V until t ≈ 2.8 s and the speed overshoots to 1.19 rad/s.

**Clamping anti-windup** stops the integrator whenever the output is saturated and the error would push it further into saturation. With the gains unchanged, overshoot drops from 19.4 % to 0 and settling time from 3.85 s to 1.24 s.

**Our PI design**, done analytically instead of by trial and error:
1. $K_i/K_p = 2$ places the PI zero on the slow motor pole → closed loop $s^2 + 10s + 2K_p = 0$
2. At t = 0 the controller outputs $K_p \cdot 1$ V and the integrator adds to it afterwards, so Kp is chosen well below 12
3. $K_p = 10$: poles −2.76 and −7.24 (ζ = 1.12), no overshoot, peak voltage 11.5 V

It is 0.35 s slower than the textbook PID with anti-windup, but it has no derivative term (less sensitive to measurement noise) and never saturates, so its behaviour is fully predictable by linear analysis.

![Closed-loop model](results/model_closed_loop.png)

## How to run

Requirements: MATLAB, Simulink, Control System Toolbox (tested on R2024b).

```matlab
run_all            % runs all stages, regenerates models/ and results/
% or individually:
step1_open_loop
step2_p_pi_pid
step3_saturation_aw
```

All Simulink models are generated by the scripts (`add_block` / `add_line`), so the `.slx` files in `models/` can always be rebuilt.

## Repository structure

```
motor_params.m          motor parameters (single source)
add_motor_plant.m       builds the motor subsystem (inputs V, TL; outputs w, i)
step1_open_loop.m       Stage 1: open-loop model and verification
step2_p_pi_pid.m        Stage 2: P / PI / PID comparison
step3_saturation_aw.m   Stage 3: ±12 V limit, anti-windup, PI design
run_all.m               runs every stage
models/                 generated Simulink models
results/                figures and CSV result tables
```

## Next steps

- Load-torque disturbance rejection (the motor subsystem already has a TL input)
- Robustness to parameter changes (e.g. R +20 % as the winding heats up)
- Derivative on measurement instead of on error

## Author

Yusuf Aydın, Control and Automation Engineering, Yıldız Technical University
