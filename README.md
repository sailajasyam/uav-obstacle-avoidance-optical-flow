# UAV Obstacle Avoidance & Optical Flow Navigation

A modular **MATLAB** framework for bio-inspired **2D/3D optical flow balance** and **time-to-collision ($\text{TTC}$)** reactive UAV navigation.

---

## 1. Module & I/O Specification

| Module | File | Method / Formulation | Inputs (`in`) | Outputs (`out`) |
| :--- | :--- | :--- | :--- | :--- |
| **2D Flow & TTC** | `src/optical_flow_ttc.m` | Ray-cast range + $\Phi \propto v\sin(\theta)/d$ | $p, v \in \mathbb{R}^2$, `obstacles`, `fov_deg` | $\Phi_{\text{left}}, \Phi_{\text{right}}, \text{TTC}_{\text{front}}$ |
| **3D Flow & TTC** | `src/optical_flow_3d.m` | Lateral + vertical 5-ray flow sensing | $p, v \in \mathbb{R}^3$, `obstacles_3d`, `fov_deg` | $\Phi_{\text{lat}}, \Phi_{\text{vert}}, \text{TTC}_{\text{front}}$ |
| **Reactive Control** | `src/reactive_avoidance.m` | Flow balancing + $\text{TTC}$ speed scaling | $p, v, p_{\text{goal}}, \Phi_L, \Phi_R, \text{TTC}$ | $v_{\text{cmd}} \in \mathbb{R}^2$ |
| **2D Demo** | `scripts/run_optical_flow_demo.m` | Planar cluttered obstacle field | — | 2D path & flow balance plots |
| **3D Demo** | `scripts/run_3d_optical_flow_demo.m` | 3D lateral + vertical avoidance | — | 3D avoidance trajectory |

---

## 2. Key Parameters

| Parameter | Value | Description |
| :--- | :--- | :--- |
| $\text{FOV}$ Offset | $40^\circ\text{–}45^\circ$ | Lateral/vertical sensor beam angle |
| $v_{\text{cruise}}$ | $2.5\text{ m/s}$ | Nominal forward cruise speed |
| $\text{TTC}_{\text{thresh}}$ | $1.8\text{ s}$ | Speed-scaling threshold |

---

## 3. Run Commands (MATLAB)

```matlab
run('scripts/run_optical_flow_demo.m')
run('scripts/run_3d_optical_flow_demo.m')
```

## License
MIT License — **Sailaja Kolluru** ([@sailajasyam](https://github.com/sailajasyam)).
