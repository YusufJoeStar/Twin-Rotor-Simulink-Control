# Twin Rotor MIMO System Modeling, Simulation & PID Control

A classic control engineering project on the **Twin Rotor MIMO System (TRMS)**  a two-degree-of-freedom helicopter-like benchmark with strong nonlinear cross-coupling between pitch and yaw. The work covers full nonlinear modeling, open-loop characterization, and a complete PID control design with notch filtering, anti-windup, and gravity feedforward.

<img width="707" height="591" alt="image" src="https://github.com/user-attachments/assets/ad7ed008-0b94-44b7-abfd-9dcc542d87aa" />


---

## Project Team

| Name | ID | Tutorial |
|------|-----|---------|
| Yusuf Osama | 16009255 | 19 |
| Yusuf Sherif | 16009152 | 19 |
| Mahmoud Elnagar | 16009646 | 19 |
| Tony Magdy | 16002914 | 22 |
| Ayad Saher | 16004359 | 21 |

---

## Repository Contents

Both PDF's are attached

---

## What is the TRMS?

The TRMS is a beam pivoted at its center with a main rotor at one end (controls **pitch**, ψ) and a tail rotor at the other (controls **yaw**, φ). A cable spring provides a passive restoring torque on the yaw axis. The system is nonlinear, strongly coupled, and open-loop unstable in pitch — making it an ideal testbed for control design.

**Two control inputs:** main rotor voltage (u_m), tail rotor voltage (u_t)
**Two controlled outputs:** pitch angle (ψ), yaw angle (φ)

---

## Milestone 1 — Open-Loop Behavior

### The Model

The system was derived from Euler-Lagrange mechanics into a six-state nonlinear model:

```
x = [ψ, ψ̇, φ, φ̇, ω_m, ω_t]ᵀ
```

The equations capture gravity, aerodynamic thrust and drag, viscous and Coulomb friction, cable restoring torque, gyroscopic coupling, and DC motor electrical dynamics.

### Open-Loop Findings

The system was tested under step, ramp, parabolic, parameter-perturbed, and disturbance scenarios. Key findings:

- **Pitch is open-loop unstable.** Under sustained excitation, ψ either diverges or oscillates poorly around a non-target offset.
- **Yaw is marginally stable** thanks to the cable spring, but settles far from any commanded reference with large steady-state error.
- **Strong cross-coupling** — exciting one rotor disturbs the other channel.
- **No disturbance rejection** — a brief external torque leaves a permanent offset.
- **Highly parameter-sensitive** — small changes in damping or inertia push the system into sustained oscillation or divergence.

<img width="775" height="432" alt="image" src="https://github.com/user-attachments/assets/29af23eb-2823-478f-84e8-98fa7838827b" />


| Scenario | Pitch Behavior | Yaw Behavior |
|----------|---------------|--------------|
| Step (both rotors) | Oscillates, settles at −22.3° | Overshoots to 6.4°, settles at 3° |
| Ramp input | Unbounded growth | Drifts, no steady state |
| Parabolic input | Accelerating drift | Drifts negative |
| External pitch torque | Permanent offset after disturbance | Permanent offset |

**Conclusion:** the open-loop system cannot track any reference. Closed-loop feedback is required.

---

## Milestone 2 — Closed-Loop PID Control

### Design Approach

Two independent PID controllers were designed — one for pitch, one for yaw — each operating around a carefully derived equilibrium point. The full control architecture combines:

1. **Equilibrium operating point** — exact motor speeds (ω_m₀ = 203.42 rad/s, ω_t₀ = 148.74 rad/s) at which the system is balanced
2. **PID controllers** with anti-windup back-calculation
3. **Notch filter** at the pitch resonance (2.0475 rad/s) to allow higher proportional gains
4. **Gravity feedforward** — dynamic bias voltages computed from the reference signal
5. **Cross-coupling feedforward** from pitch rate into the yaw loop
6. **Reference saturation and rate limiting** to stay within the physical operating envelope

<img width="1869" height="670" alt="image" src="https://github.com/user-attachments/assets/9dc243dd-3dca-4615-b8c0-4c193c95b124" />
<img width="1102" height="721" alt="image" src="https://github.com/user-attachments/assets/9fe79a6f-084d-4d71-93b2-2c5ef5fddca1" />


### Controller Tuning Progression

The full PID was built up term by term to show why each is needed:

| Controller | Pitch Behavior | Yaw Behavior |
|------------|---------------|--------------|
| **P only** | Sustained oscillations, 45.7% overshoot | 91.6% overshoot, never settles |
| **PI** | Growing oscillations (no damping) | 123% overshoot |
| **PD** | Damped but persistent steady-state error | Persistent offset |
| **Full PID** | 4.8% overshoot, settles in 26 s | 3.4% overshoot, settles in 3.5 s |

<img width="1290" height="660" alt="image" src="https://github.com/user-attachments/assets/1a2ad74a-2a21-431e-b2ed-685a07e97050" />


### Final PID Gains

**Pitch loop:** K_p = 2.0, K_i = 0.1255, K_d = 3.9
**Yaw loop:** K_p = 0.5, K_i = 0.058, K_d = 0.7

### Key Engineering Decisions

- **Notch filter** — without it, any K_p above 0.065 destabilizes the pitch loop at resonance. With it, K_p = 2.0 becomes stable (a 30× gain margin improvement).
- **Anti-windup is mandatory before tuning** — otherwise saturated integrators mask the true closed-loop behavior.
- **Fixed-step solver (ode4, Ts = 0.005 s)** — variable-step solvers interact badly with the continuous notch filter and produce artificial limit cycles.
- **Initial conditions matter** — rounding motor speed equilibria to fewer than 8 significant figures causes divergence within seconds.

---



## Operating Envelope and Limitations

- **Maximum stable pitch:** 0.50 rad (28.6°) — beyond this, the resonance frequency shifts away from the fixed notch and oscillations grow
- **Thrust-limited pitch ceiling:** 0.6779 rad (38.84°) at 2.5 V supply
- **Coupling asymmetry:** pitch motion disturbs yaw significantly; yaw barely disturbs pitch (intrinsic to the physical design)

---

## Tools Used

- MATLAB / Simulink (PID tuner, MATLAB Function blocks, continuous transfer functions)
- Fixed-step Runge-Kutta solver (ode4)

---

## How to Reproduce

1. Open the Simulink model in `matlab/`
2. Verify the equilibrium initial conditions in the integrator blocks match those listed above
3. Run the simulation with the provided PID gains
4. Check the scope outputs against the result tables

---

## References

The full mathematical derivation, parameter tables, debugging log, and figures are in the two milestone reports in the `docs/` folder.
