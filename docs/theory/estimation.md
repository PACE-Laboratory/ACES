# Theory: Estimation

Symbols follow the [canonical notation](../../NOTATION.md#estimation-model).

The estimator converts the [measurement vector](measurement.md#measurement-model) into the generalized state estimate $\bm{y}_\mathrm{est}=\hat{\bm{x}}$ used by the [controller](control.md#feedback-information). This feedback vector can contain a subset of the state, the full state or additional quantities such as wind velocity.

## Assumptions

The estimator dynamics are continuous in time. The estimator is causal and introduces no pure delay.

## Inputs and Outputs

**Inputs**

- Estimator state $\bm{x}_\mathrm{est} \in \mathbb{R}^{n_\mathrm{est}}$
- Measurement vector $\bm{y}_\mathrm{meas} \in \mathbb{R}^{p_\mathrm{meas}}$
- Time $t \in \mathbb{R}_{\geq 0}$

**Outputs**

- Generalized state estimate $\bm{y}_\mathrm{est} \in \mathbb{R}^{p_\mathrm{est}}$
- Estimator state derivative $\dot{\bm{x}}_\mathrm{est} \in \mathbb{R}^{n_\mathrm{est}}$

## State Estimator System

The estimator receives its own state, the measurement vector and time. All information about the simulated aircraft and its environment, including any quantities treated as known inputs, enters through $\bm{y}_\mathrm{meas}$.

$$
\begin{aligned}
\dot{\bm{x}}_\mathrm{est} &= \bm{f}_\mathrm{est}(\bm{x}_\mathrm{est},\bm{y}_\mathrm{meas},t) \\
\hat{\bm{x}} &= \bm{h}_\mathrm{est}(\bm{x}_\mathrm{est},\bm{y}_\mathrm{meas},t)
\end{aligned}
$$

Neither map has separate access to the simulation state $\bm{x}$. At fixed $\bm{x}_\mathrm{est}$, $\bm{y}_\mathrm{meas}$ and $t$, changing an unmeasured state component leaves both the estimator derivative and output unchanged.

### Attitude estimation example

For the [angular velocity and magnetometer example](measurement.md#example-exact-and-measured-angular-velocity), an attitude estimator can use the first three entries to propagate attitude and the last three to correct it. Internally, the algorithm can define a propagation input $\bm{u}_\mathrm{est}$ and an observation $\bm{z}_\mathrm{est}$ by

$$
\begin{aligned}
\bm{u}_\mathrm{est} &= (\bm{y}_\mathrm{meas})_{1:3} \\
\bm{z}_\mathrm{est} &= (\bm{y}_\mathrm{meas})_{4:6}
\end{aligned}
$$

This partition is specific to the algorithm. Another estimator could treat the gyroscope reading as an observation of angular velocity. Both receive the same measurement vector.

The simulation measurement model generates the magnetometer reading from the true attitude and modeled sensor errors. The estimator designer supplies an internal observation model to predict that reading from the estimated attitude. For example, a filter can rotate a known inertial magnetic field into body axes using its attitude estimate and subtract that prediction from $\bm{z}_\mathrm{est}$ to form the innovation. The simulated magnetometer can include a bias even if the filter assumes zero bias.

### Ideal (identity) estimator

The ideal estimator passes the complete measurement vector through unchanged.

$$
\hat{\bm{x}} = \bm{y}_\mathrm{meas}
\qquad
p_\mathrm{est} = p_\mathrm{meas}
$$

With the [ideal measurement model](measurement.md#ideal-measurement-model), the controller receives the exact state, generalized wind velocity and aerodynamic residuals. With the [rigid-body state measurement model](measurement.md#rigid-body-state-measurement-model), it receives only $\bm{x}_\mathrm{rb}$. With a noisy measurement model, the measurement errors also pass through unchanged.

## Relationship to the Extended Kalman Filter

For an extended Kalman filter that reports its entire state estimate, the estimator state also contains the error covariance $\bm{P}$.

$$
\bm{x}_\mathrm{est} = \begin{bmatrix}
\hat{\bm{x}} \\
\mathrm{vex}(\bm{P})
\end{bmatrix}
$$

Here $\mathrm{vex}(\bm{P})$ denotes the vectorization of the covariance matrix governed by the differential Riccati equation. The [measurement disturbance](measurement.md#measurement-model) belongs to the measurement model. Its statistics can differ from those assumed in the filter design.
