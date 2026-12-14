# 🎛️ Furuta Inverted Pendulum — PID, LQR & Swing-Up Control

![MATLAB](https://img.shields.io/badge/MATLAB-0076A8?style=flat)
![Simulink](https://img.shields.io/badge/Simulink-F28C28?style=flat)
![Control Systems](https://img.shields.io/badge/Control_Systems-PID_%26_LQR-blue)
![Quanser](https://img.shields.io/badge/Hardware-QUBE_Servo_3-555555)
![Status](https://img.shields.io/badge/Status-Hardware_Validated-brightgreen)

## 📌 Project Overview

Modeling, simulation, and experimental control of a **Furuta rotary inverted pendulum** using MATLAB, Simulink, and the Quanser QUBE-Servo 3.

The objective is to stabilize the pendulum in its inherently unstable upright position while controlling the rotary arm's angular position.

Three control strategies were developed and implemented:

- Dual-loop PID control.
- Linear Quadratic Regulator (LQR).
- Energy-based swing-up with automatic transition to balance control.

Developed as part of **Control Systems Lab (ELE 443) at the Lebanese American University (LAU)**.

---

## ⚙️ Physical System

The Furuta pendulum is a nonlinear, underactuated mechanical system consisting of:

- A horizontal rotary arm driven by a DC motor.
- A freely rotating pendulum attached to the arm.
- Rotary encoders measuring both angular positions.
- A single motor controlling a system with two degrees of freedom.

| Parameter | Value |
|---|---:|
| Rotary arm mass | 0.095 kg |
| Rotary arm length | 0.085 m |
| Pendulum mass | 0.024 kg |
| Pendulum length | 0.129 m |
| Motor resistance | 7.5 Ω |
| Motor torque constant | 0.0422 N·m/A |

---

## 📐 Mathematical Modeling

The nonlinear equations of motion were derived from first principles using the **Euler–Lagrange method**.

The modeling process included:

1. Rotary arm kinetic energy.
2. Pendulum translational and rotational kinetic energy.
3. Gravitational potential energy.
4. Lagrangian formulation.
5. Motor torque, back-EMF, and viscous friction.
6. Coupled nonlinear equations of motion.
7. Linearization around the upright and hanging equilibria.

The governing Euler–Lagrange equation is:

$$
\frac{d}{dt}\left(\frac{\partial\mathcal{L}}{\partial\dot{q}}\right)
-\frac{\partial\mathcal{L}}{\partial q}=Q_q
$$

### State-Space Representation

The system is represented using four states:

$$
x=\begin{bmatrix}
\theta & \alpha & \dot{\theta} & \dot{\alpha}
\end{bmatrix}^{T}
$$

where:

- $\theta$ is the rotary arm angle.
- $\alpha$ is the pendulum angle measured from upright.
- $\dot{\theta}$ and $\dot{\alpha}$ are the angular velocities.

The motor voltage is the system input.

$$
\dot{x}=Ax+Bu
$$

$$
y=Cx+Du
$$

Eigenvalue analysis confirmed the instability of the upright equilibrium, while controllability analysis returned a full rank of 4.

---

## 🏗️ Development Workflow

```mermaid
flowchart TD
    A[Physical System] --> B[Nonlinear Modeling]
    B --> C[Linearization]
    C --> D[State-Space Representation]
    D --> E[MATLAB Implementation]
    E --> F[PID Controller]
    E --> G[LQR Controller]
    F --> H[Simulink Testing]
    G --> H
    H --> I[Controller Optimization]
    I --> J[QUBE Hardware Validation]
    B --> K[Energy-Based Swing-Up]
    K --> J
```

---

## 🎯 PID Control

A dual-loop PID architecture was implemented to simultaneously stabilize the pendulum and regulate the rotary arm position.

The pendulum controller responds to deviations from the upright position, while the arm controller returns the arm toward its reference position.

The two controller outputs are combined into a single motor voltage command:

$$
V_m=u_{\alpha}-u_{\theta}
$$

### Final PID Gains

| Controller | Kp | Ki | Kd |
|---|---:|---:|---:|
| Pendulum | 30 | 0.1 | 5 |
| Rotary arm | 1.5 | 0.05 | 1.5 |

The gains were tuned using the mathematical plant in Simulink before being tested on the physical hardware.

---

## 🧠 Linear Quadratic Regulator (LQR)

LQR was implemented as an optimal full-state feedback controller.

$$
u=-K(x-x_{\mathrm{ref}})
$$

The feedback gain minimizes a quadratic cost function balancing state errors against control effort.

$$
J=\int_0^\infty(e^TQe+u^TRu)\,dt
$$

### Weighting Matrix Optimization

The initial design used:

$$
Q=\operatorname{diag}(1,1,2,1),\qquad R=1
$$

To improve rotary arm positioning, the weight associated with the arm angle was increased:

$$
Q=\operatorname{diag}(10,1,2,1),\qquad R=1
$$

This reduced the simulated arm settling time from approximately **6 seconds to 2 seconds**.

The final feedback gain was:

$$
K=\begin{bmatrix}
-3.1623 & 48.0403 & -2.3227 & 4.2784
\end{bmatrix}
$$

Angular velocities were estimated using filtered differentiation to reduce the effects of encoder noise.

---

## 🔄 Energy-Based Swing-Up

An additional nonlinear controller was developed to bring the pendulum from its hanging position to its upright equilibrium without manual positioning.

The controller regulates the pendulum's mechanical energy toward the energy required at the upright position.

$$
E=\frac{1}{2}J_h\dot{\alpha}^{2}
+\frac{mgL}{2}(1+\cos\alpha)
$$

The implementation incorporates:

- Energy-error regulation.
- Arm-position centering.
- Filtered angular velocity estimation.
- Angle wrapping.
- Voltage saturation.
- Hysteresis-based controller switching.
- Safety-stop logic.

Once the pendulum approaches the upright position, the controller automatically transitions from energy-based swing-up to linear state-feedback balancing.

```mermaid
flowchart TD
    A[Hanging Pendulum] --> B[Energy-Based Swing-Up]
    B --> C{Near Upright?}
    C -->|No| B
    C -->|Yes| D[State-Feedback Balance]
    D --> E{Balance Maintained?}
    E -->|Yes| D
    E -->|No| B
```

The complete swing-up and switching logic is implemented within a MATLAB Function block in Simulink.

---

## 🧪 Simulation & Hardware Implementation

The PID and LQR controllers were initially developed and tuned using the mathematical state-space model in Simulink.

Following simulation, the mathematical plant was replaced with the Quanser QUBE-Servo 3 hardware interface for experimental validation.

Both controllers successfully stabilized the physical pendulum.

### PID vs. LQR

| Performance | PID | LQR |
|---|---|---|
| Upright stabilization | Successful | Successful |
| Arm-position regulation | Successful | Successful |
| Simulated disturbance rejection | Good | Improved |
| Oscillations | More pronounced | Reduced |
| Recovery after disturbances | Slower | Faster |

LQR demonstrated improved simulated dynamic performance and disturbance rejection compared with the dual-loop PID controller.

The energy-based swing-up controller was also successfully demonstrated on physical hardware.

---

## 💻 MATLAB & Simulink Implementation

The repository contains all MATLAB and Simulink files used throughout the project.

| File / Folder | Description |
|---|---|
| [Pendulum.m](Pendulum.m) | Physical parameters, state-space models, stability analysis, controllability, and controller gains |
| [Simulation only Files](Simulation%20only%20Files/) | PID and LQR simulation models |
| [Hardware Files](Hardware%20Files/) | PID, LQR, and swing-up hardware implementations |
| [Demo Videos](Demo%20Videos/) | Physical hardware demonstrations |

Hardware models are included in both MATLAB R2026a and R2024a formats.

---

## 📈 Potential Improvements

- Integral action in the LQR controller.
- State estimation using an observer.
- Experimental identification of mechanical parameters.
- Further optimization of swing-up performance.
- Improved robustness against modeling uncertainties.

---

## 📂 Technical Report

[Read the Full Technical Report](Furuta_Pendulum_Report.docx)

The report includes the complete mathematical derivation, nonlinear equations of motion, state-space matrices, controller design, Simulink models, simulation plots, experimental results, and handwritten derivations.

---

## 🎥 Hardware Demonstrations

Three demonstration videos of the physical QUBE-Servo 3 system are uploaded directly to this repository without audio.

- [PID Balance Control](Demo%20Videos/PID_hardware_demo.mp4)
- [LQR Balance Control](Demo%20Videos/LQR_hardware_demo.mp4)
- [Energy-Based Swing-Up & Balance](Demo%20Videos/Swingup_hardware_demo.mp4)

---

**Developed as a team project at the Lebanese American University (LAU) — Fall 2026.**
