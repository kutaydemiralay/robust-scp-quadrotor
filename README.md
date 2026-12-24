# Robust SCP for Quadrotor Trajectory Planning

[Read the manuscript](Demiralay_RoMoCo_2027.pdf) · [Run the notebooks](#run-the-notebooks) · [Compare all eight cases](#simulation-results)

How much control effort does a quadrotor need to reach its goal when wind pushes it off course? This project compares feedback tracking, repeated trajectory optimization, and disturbance estimation for a point-mass quadrotor navigating three spherical obstacles.

In the constant-drift experiment, the open-loop trajectory misses the goal by **19 m**. Wind-Adaptive Residual Correction (WARC) estimates the drift after the first interval and replans once. It reaches the goal to the reported precision with **0.066% more control effort** than the wind-free reference.

| Open loop under wind | WARC under the same wind |
|:---:|:---:|
| ![Fig. 2. The nominal controls leave the quadrotor 19 m from the goal.](figures/Fig2.png) | ![Fig. 6. The replanned trajectory reaches the goal under constant drift.](figures/Fig6.png) |
| Fig. 2 · 19.000 m terminal error | Fig. 6 · 0.000 m terminal error |

## Simulation results

Click a figure number to open the full image or a method name to inspect its notebook.

| Figure | Method | Control effort | Sampled violation | Goal error (m) |
|:--:|:--|--:|--:|--:|
| [1](figures/Fig1.png) | [Nominal SCP, no wind](notebooks/01_SCP.ipynb) | 194.310 | 0.000 | 0.000 |
| [2](figures/Fig2.png) | [Open-loop SCP, wind](notebooks/01_SCP.ipynb) | 194.310 | 0.000 | 19.000 |
| [3](figures/Fig3.png) | [Linear quadratic regulator (LQR)](notebooks/02_LQR.ipynb) | 197.080 | 0.000 | 5.990 |
| [4](figures/Fig4.png) | [Receding-horizon SCP](notebooks/03_RH_SCP.ipynb) | 203.182 | 0.000 | 2.073 |
| [5](figures/Fig5.png) | [Receding-horizon SCP with soft half-space](notebooks/03_RH_SCP.ipynb) | 202.416 | 0.000 | 2.000 |
| [6](figures/Fig6.png) | [**WARC**](notebooks/04_WARC.ipynb) | **194.438** | **0.000** | **0.000** |
| [7](figures/Fig7.png) | [Local tracking SCP, no margin](notebooks/05_Tracking_SCP.ipynb) | 345.651 | 1.605 | 1.000 |
| [8](figures/Fig8.png) | [Local tracking SCP, 1 m margin](notebooks/05_Tracking_SCP.ipynb) | 339.509 | 0.000 | 1.000 |

**Reading the table.** Control effort sums interval thrust magnitudes using first-order hold (FOH) midpoint inputs for SCP and applied inputs for LQR. Local tracking averages the fine-step magnitudes within each outer interval. This discrete metric measures neither battery energy nor fuel mass. Goal error is the Euclidean distance between the final position and the goal. Sampled violation sums the positive normalized squared-distance deficits over physical obstacles and sampled positions. A zero value leaves clearance between samples unverified.

## Experiment design

The 1 kg quadrotor starts at $(-10,0,0)$ m and aims for $(10,0,0)$ m with zero initial and terminal velocity. Its six states are position and velocity. The nominal dynamics are

$$
\dot p=v,\qquad \dot v=\frac{u}{m}+g.
$$

Sequential Convex Programming (SCP) minimizes a thrust-effort objective subject to the dynamics, boundary conditions, and state and input bounds. The exterior of each sphere is nonconvex. SCP updates local affine approximations around a reference trajectory. The implementation uses soft obstacle penalties and virtual controls, so the evaluation checks the resulting positions separately.

The outer grid has **20 nodes and 19 intervals** of 0.4 s. Wind adds a position increment along the positive y-axis without changing velocity. Each interval contributes $2.5\,\mathrm{m/s}\times0.4\,\mathrm{s}=1\,\mathrm{m}$. Reusing the nominal controls for all 19 intervals explains both the 19 m miss and the unchanged effort in Fig. 2.

### Feedback and replanning

| Fig. 1 · Nominal reference | Fig. 3 · LQR tracking |
|:---:|:---:|
| ![Wind-free SCP reference through three spherical obstacles](figures/Fig1.png) | ![LQR tracking under persistent lateral drift](figures/Fig3.png) |
| **Fig. 4 · Receding-horizon SCP** | **Fig. 5 · Soft half-space** |
| ![Trajectory replanned from the measured state at each update](figures/Fig4.png) | ![Replanned trajectory with a soft lateral boundary](figures/Fig5.png) |

LQR tracks a fixed reference. Receding-horizon SCP updates the remaining route after each measurement. Adding a soft wall at $y=2$ m discourages lateral excursions in the wind direction. In this run, effort decreased by 0.38% and terminal error fell from 2.073 m to 2.000 m. The final error includes the deviation already present before the last 1 m drift. Virtual controls used in planning are unavailable during execution.

### Why WARC worked here

WARC compares the first measured position with the wind-free prediction and inserts that residual into the remaining 18 predicted transitions. The estimate stays accurate because the simulated drift is constant and measurements are exact. Changing wind or noisy measurements could require repeated estimation. Both SCP solves reached the iteration limit, so the reported rollout does not establish convergence or optimality.

### Obstacle safety margins

| Fig. 7 · No margin | Fig. 8 · 1 m planning margin |
|:---:|:---:|
| ![Local tracking with positive sampled obstacle violation](figures/Fig7.png) | ![Local tracking with no detected violations after obstacle inflation](figures/Fig8.png) |

Inflating the planning radii by 1 m eliminated observed violations on the outer grid **(1.605 to 0)** and the finer stored grid **(1.968 to 0)**. Both cases were evaluated against the original physical radii. Effort decreased by 1.78%.

The local tracking experiments reset each new plan to the reference state plus drift. The final reset explains the 1 m error in both cases. This approximation limits direct comparison with continuously propagated trajectories.

## Run the notebooks

Clone the repository and create an isolated Python environment. The commands below use macOS or Linux.

```bash
git clone https://github.com/kutaydemiralay/robust-scp-quadrotor.git
cd robust-scp-quadrotor
python3 -m venv .venv
source .venv/bin/activate
python -m pip install numpy scipy sympy cvxpy ecos plotly jupyterlab ipykernel nbformat
python -m jupyter lab
```

Open [notebooks/](notebooks/) and start with [01_SCP.ipynb](notebooks/01_SCP.ipynb). Run each notebook from the first cell in a fresh kernel. Some cells write intermediate arrays or pickle files in the working directory. Run the notebooks one at a time to avoid overwriting intermediate results during another run.

To inspect the main comparison, run [04_WARC.ipynb](notebooks/04_WARC.ipynb) after the baseline. For the safety-margin experiment, run both cases in [05_Tracking_SCP.ipynb](notebooks/05_Tracking_SCP.ipynb) and compare the outer-grid and fine-grid diagnostics separately.

## Manuscript

**Kutay Demiralay** · [GitHub](https://github.com/kutaydemiralay)

[Robust Sequential Convex Programming for Quadrotor Trajectory Planning with Obstacle Avoidance Under Wind Disturbances](Demiralay_RoMoCo_2027.pdf)
