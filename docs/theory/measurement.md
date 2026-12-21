# Theory: Measurement

Symbols follow the [canonical notation](../../NOTATION.md#measurement-model).

The measurement vector $\bm{y}_\mathrm{meas}$ carries all information about the simulated aircraft and its environment that is available to the [estimator](estimation.md#state-estimator-system). It can combine exact state components, exogenous subsystem outputs and readings from modeled sensors. This includes signals the estimator treats as known inputs as well as causal approximations of control inputs.

## Assumptions

The measurement $\bm{y}_\mathrm{meas}$ is causal and almost surely continuous. Stochastic disturbances enter through the measurement dynamics. Additive white noise cannot enter the measurement directly under this assumption.

## Inputs and Outputs

**Inputs**

- Measurement model state $\bm{x}_\mathrm{meas} \in \mathbb{R}^{n_\mathrm{meas}}$
- [Simulation state](simulation.md#extended-simulation-state) $\bm{x} \in \mathbb{R}^{n_x}$
- Time $t \in \mathbb{R}_+$

**Outputs**

- Measurement $\bm{y}_\mathrm{meas} \in \mathbb{R}^{p_\mathrm{meas}}$

## Measurement Model

The measurement model state and measured output satisfy

$$
\begin{aligned}
\mathrm{d}\bm{x}_\mathrm{meas} &= \bm{f}_\mathrm{meas}(\bm{x}_\mathrm{meas},\bm{x},t) \,\mathrm{d}t + \bm{\sigma}_\mathrm{meas}(\bm{x}_\mathrm{meas},\bm{x},t) \,\mathrm{d}\bm{W}_\mathrm{meas} \\
\bm{y}_\mathrm{meas} &= \bm{h}_\mathrm{meas}(\bm{x}_\mathrm{meas},\bm{x},t)
\end{aligned}
$$

Here $\bm{W}_\mathrm{meas}$ is an $m_\mathrm{meas}$-dimensional Wiener process. The measurement model state can represent bias drift, correlated noise or instrument dynamics.

### Example: Exact and measured angular velocity

The measurement model specifies the order, units and frames of the entries in $\bm{y}_\mathrm{meas}$. The estimator decides how to use them. For example, an attitude estimator can receive the exact body angular velocity $\bm{\omega}$ in radians per second and a modeled three-axis magnetometer reading $\bm{y}_\mathrm{mag}$ in tesla, both expressed in the body frame:

$$
\bm{y}_\mathrm{meas} =
\begin{bmatrix}
\bm{\omega} \\
\bm{y}_\mathrm{mag}
\end{bmatrix}
\in \mathbb{R}^6
$$

To simulate the effect of gyroscope errors, replace the first three entries with the modeled gyroscope reading $\bm{y}_\mathrm{gyro}$. That is,

$$
\bm{y}_\mathrm{meas} =
\begin{bmatrix}
\bm{y}_\mathrm{gyro} \\
\bm{y}_\mathrm{mag}
\end{bmatrix} \in \mathbb{R}^6
$$

For example, include the gyroscope bias $\bm{b}_g$ and noise $\bm{\eta}_g$ in $\bm{x}_\mathrm{meas}$ as three-component vectors expressed in body axes in radians per second. Model the bias as a random walk and the colored measurement noise as an Ornstein–Uhlenbeck process with correlation time $\tau_g>0$.

$$
\begin{aligned}
\mathrm{d}\bm{b}_g &= \sqrt{\bm{Q}_b}\,\mathrm{d}\bm{W}_b \\
\mathrm{d}\bm{\eta}_g &= -\frac{1}{\tau_g}\bm{\eta}_g\,\mathrm{d}t
+ \frac{1}{\tau_g}\sqrt{\bm{R}_g}\,\mathrm{d}\bm{W}_g \\
\bm{y}_\mathrm{gyro} &= \bm{\omega} + \bm{b}_g + \bm{\eta}_g
\end{aligned}
$$

Here, $\bm{W}_b$ and $\bm{W}_g$ are independent three-dimensional blocks of $\bm{W}_\mathrm{meas}$. The matrix $\bm{Q}_b$ gives the bias covariance growth per unit time, and $\bm{R}_g$ is the noise intensity.

## Common Measurement Models

### Rigid Body State Measurement Model

The simplest case is when

$$
\bm{y}_\mathrm{meas} = \bm{x}_\mathrm{rb},
\quad
p_\mathrm{meas} = n_\mathrm{rb},
\quad
n_\mathrm{meas}=m_\mathrm{meas}=0
$$

### Ideal Measurement Model

The ideal measurement model reports the complete [simulation state](simulation.md#extended-simulation-state) followed by the potential zero-state outputs. These include the [generalized wind velocity](wind.md#wind-model) and the [aerodynamic force and moment residuals](aerodynamics.md#aerodynamic-modeling-error),

$$
\bm{y}_\mathrm{exo} = \begin{bmatrix}
    \bm{\varpi} \\
    \bm{y}_\mathrm{res}
\end{bmatrix} \in \mathbb{R}^{12}
$$

which both may be non-zero even if $\bm{x}_\mathrm{wind}$ and $\bm{x}_\mathrm{res}$ are zero.

The measurement model is then

$$
\bm{y}_\mathrm{meas} = \begin{bmatrix}
    \bm{x} \\
    \bm{y}_\mathrm{exo}
\end{bmatrix},
\quad
p_\mathrm{meas} = n_x + 12
$$

!!! Caution
    If there are no actuator dynamics (that is, $\bm{\delta}=\bm{u}$) and the aerodynamic residual $\bm{y}_\mathrm{res}$ depends on $\bm{\delta}$, feeding that residual back into a control law creates an algebraic loop.
