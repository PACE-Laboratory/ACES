# Theory: Control

Symbols follow the [canonical notation](../../NOTATION.md#control-model).

## Assumptions

The control law is causal. All feedback available to the controller enters through the [estimator output](estimation.md#state-estimator-system) $\hat{\bm{x}}$.

## Inputs and Outputs

**Inputs**

- Controller state $\bm{x}_\mathrm{ctrl} \in \mathbb{R}^{n_\mathrm{ctrl}}$
- Feedback vector $\hat{\bm{x}} \in \mathbb{R}^{p_\mathrm{est}}$
- Time $t \in \mathbb{R}$

**Outputs**

- Control input $\bm{u} \in \mathbb{R}^{p_\mathrm{ctrl}}$
- Controller state derivative $\dot{\bm{x}}_\mathrm{ctrl} \in \mathbb{R}^{n_\mathrm{ctrl}}$

## General control law form

$$
\begin{aligned}
\dot{\bm{x}}_\mathrm{ctrl} &= \bm{f}_\mathrm{ctrl}(\bm{x}_\mathrm{ctrl},\hat{\bm{x}},t) \\
\bm{u} &= \bm{h}_\mathrm{ctrl}(\bm{x}_\mathrm{ctrl},\hat{\bm{x}},t)
\end{aligned}
$$

A static controller has $n_\mathrm{ctrl}=0$. Its state and derivative are empty.

### Feedback information

The estimator and controller must agree on the quantities in $\hat{\bm{x}}$, their order, units and reference frames. The same controller can operate with exact or estimated feedback when these coordinates agree.

With the [ideal measurement model](measurement.md#ideal-measurement-model), the [identity estimator](estimation.md#ideal-identity-estimator) passes the full state, generalized wind velocity and aerodynamic residuals to the controller. To supply only the state, the [estimator output map](estimation.md#state-estimator-system) can select the first $n_x$ entries of this measurement.

A controller using only rigid-body and actuator states, wind and aerodynamic disturbances could instead receive the following vector under perfect information.

$$
\hat{\bm{x}} =
\begin{bmatrix}
\bm{x}_\mathrm{rb} \\
\bm{x}_\mathrm{act} \\
\bm{\varpi} \\
\bm{y}_\mathrm{res}
\end{bmatrix}
$$

The [generalized wind velocity](wind.md#wind-model) $\bm{\varpi}$ and [load residual](aerodynamics.md#aerodynamic-modeling-error) $\bm{y}_\mathrm{res}$ are model outputs. The [simulation state](simulation.md#extended-simulation-state) contains the corresponding internal states $\bm{x}_w$ and $\bm{x}_\mathrm{res}$. Consequently, setting $\hat{\bm{x}}=\bm{x}$ does not generally supply the wind velocity or the force and moment residuals.

For explicit evaluation, the feedback used to compute $\bm{u}$ must be available before that command is evaluated. The current [actuator state](actuators.md) $\bm{x}_\mathrm{act}$ is available at that point. If the physical configuration $\bm{\delta}$ depends directly on $\bm{u}$, feeding back its exact current value or a residual that depends on it would create an algebraic loop.

### Common Control Law Architectures

#### Linear static state feedback

$$
\delta\bm{u} = -\bm{K}(\hat{\bm{x}}-\bm{x}_\mathrm{ref})
$$

Here $\delta\bm{u}=\bm{u}-\bm{u}_\mathrm{ref}$, $\bm{x}_\mathrm{ref}$ uses the same coordinates as $\hat{\bm{x}}$, and $\bm{K}\in\mathbb{R}^{p_\mathrm{ctrl}\times p_\mathrm{est}}$.

#### Linear dynamic output feedback

$$
\begin{aligned}
\dot{\bm{x}}_\mathrm{ctrl} &= \bm{A}_\mathrm{ctrl} \bm{x}_\mathrm{ctrl} + \bm{B}_\mathrm{ctrl} \delta\bm{y} \\
\delta\bm{u} &= \bm{C}_\mathrm{ctrl} \bm{x}_\mathrm{ctrl} + \bm{D}_\mathrm{ctrl} \delta\bm{y}
\end{aligned}
$$

The output perturbation is $\delta\bm{y}=\bm{y}-\bm{y}_\mathrm{ref}$. For a reference specified in feedback coordinates, the same map gives both outputs.

$$
\bm{y}=\bm{h}(\hat{\bm{x}},t) \quad\text{and}\quad \bm{y}_\mathrm{ref}=\bm{h}(\bm{x}_\mathrm{ref},t)
$$

Here $\bm{y}$ is the output selected by the control law. With the identity map, $\bm{y}=\hat{\bm{x}}$. If the estimator also passes through the measurement, then $\bm{y}=\hat{\bm{x}}=\bm{y}_\mathrm{meas}$.

#### Nonlinear feedback

Both static and dynamic nonlinear laws use the [general form](#general-control-law-form). A static law can depend on $\hat{\bm{x}}$ and $t$ with an empty $\bm{x}_\mathrm{ctrl}$.
