# MATLAB wind

A wind model returns the wind velocity at the aircraft and the apparent angular velocity of the wind. Use it directly or pass it as `Wind` to [`aces.AircraftModel`](../../CODE.md). The [wind theory](../../../../docs/theory/wind.md) and [notation](../../../../NOTATION.md#wind-model) define the frames and signs.

## Air-relative velocities

In this example the aircraft points east. An eastward wind of 4 m/s reduces the aircraft's forward airspeed from 20 to 16 m/s.

```matlab
wind = aces.windModel("Constant", [0; 4; 0]);
body = aces.rigidbody.RigidBody(2, eye(3));
model = aces.AircraftModel(RigidBody=body, Wind=wind);
x_rb = [zeros(3,1); 0; 0; pi/2; 20; 0; 0; zeros(3,1)];
x_w = zeros(model.Wind.NumStates, 1);
w_gen = model.Wind.output(x_w, x_rb, 0);
[v_r, omega_r] = aces.wind.windTriangle(x_rb, w_gen, Attitude=body.Attitude);
assert(norm(v_r - [16; 0; 0]) < 1e-14)
```

[`windTriangle`](#aces.wind.windTriangle) takes the full rigid-body state and `w_gen = [w; omega_w]`. It rotates the NED velocity `w` into body axes before subtracting it from `v`. The angular velocity `omega_w` is already in body axes. The two 3-by-1 results, `v_r` (m/s) and `omega_r` (rad/s), are the air-relative inputs to the [actuator maps](../+actuator/CODE.md#common-interface).

## Common interface

Call all three maps with the same positional inputs, including those a particular model ignores. Use finite real `single` or `double` arrays for signals, matrices and callback results. Use one precision throughout to avoid implicit conversions.

| Argument | MATLAB type and size | Meaning |
| --- | --- | --- |
| `x_w` | `NumStates`-by-1 floating-point column | Current wind state, obtained from `x(model.Layout.Wind, :)`. Use `zeros(0,1)` for stateless wind. |
| `x_rb` | $n_\mathrm{rb} \times 1$ floating-point column | Full [rigid-body state](../+rigidbody/CODE.md#state-and-loads) in the selected coordinates. Pass `states.RigidBody` directly from [`aces.stateComponents`](../../CODE.md#working-with-state-columns). |
| `t` | Nonnegative floating-point scalar | Simulation time in seconds. |

The rigid-body state order is `[s; attitude coordinates; v; omega]`. The first three entries are North-East-Down (NED) position in m. The last six are body-axis velocity in m/s and angular velocity in rad/s. The column includes every coordinate even when a map uses only part of it. The struct returned by `body.stateView(x_rb)` is invalid as a wind input.

| Call | Result | Size |
| --- | --- | --- |
| `wind.drift(x_w, x_rb, t)` | State drift `f_w` | `NumStates` by 1 |
| `wind.diffusion(x_w, x_rb, t)` | Wiener input matrix `sigma_w` | `NumStates` by `NumNoiseInputs` |
| `wind.output(x_w, x_rb, t)` | Generalized wind velocity `w_gen = [w; omega_w]` with NED velocity (m/s) followed by apparent body-axis angular velocity (rad/s) | 6 by 1 |

The dimensions are read-only. A deterministic model returns `zeros(NumStates,0)` for diffusion. All maps must give the same results when repeated with the same inputs. Keep evolving state and random draws outside the maps.

## Attitude coordinates

The [rigid-body configuration](../../../../docs/theory/rigid-body.md#abstract-configuration-representation) admits multiple attitude representations. `WindField`, `ShapingFilterWind` and `windTriangle` need the body-to-NED rotation `R_IB`. Supply `Attitude=body.Attitude` to both the wind constructor and `windTriangle` so they decode the same coordinates. The option takes a scalar `aces.rigidbody.AttitudeRepresentation`. The MATLAB default matches `RigidBody` and uses Euler angles. `AircraftModel` stores the models as supplied.

Euler angles and rotation vectors both give 12 entries in `x_rb`, so length alone cannot distinguish them. The selected representation determines the required length of `x_rb`. The rotation calculation checks that length. `ConstantWind` and `FunctionWind` check that `x_rb` is a finite, real, nonempty floating-point column. They do not decode the attitude. `FunctionWind` passes the full column to each callback.

## Built-in models

Pass `"Constant"`, `"WindField"`, `"WindGrid"`, `"FourierWind"` or `"ShapingFilterWind"` to [`aces.windModel`](#aces.windModel). The factory forwards all remaining inputs to the selected constructor, including name-value options. Both `"WindGrid"` and `"FourierWind"` return a `WindField`.

- [`ConstantWind(w, omega_w)`](#aces.wind.ConstantWind) takes NED velocity `w` (m/s) and body-axis angular wind `omega_w` (rad/s). Each accepts a three-element row or column and is stored as a column. Omit the second for zero angular wind or both for calm air. Omitting the aircraft's `Wind` argument leaves the field empty.
- [`WindField`](#prescribed-fields) evaluates a prescribed field from callbacks, interpolated samples or a frozen Fourier fit. It contributes no states or noise inputs.
- [`ShapingFilterWind(A_w, B_w, C_delta_w_b, C_omega_w, w_bar)`](#aces.wind.ShapingFilterWind) rotates the translational fluctuation into inertial axes and adds the optional NED bulk wind `w_bar` (three-element row or column in m/s, default zero). The angular fluctuation stays in body axes.

### Prescribed fields

[`WindField(W, grad_W, gradientToAngular)`](#aces.wind.WindField) accepts two scalar function handles for the [inertial wind field](../../../../docs/theory/wind.md#wind-field). Both receive the 3-by-1 NED position `s` in m and simulation time `t` in s. `W(s,t)` returns a 3-by-1 NED velocity in m/s. Entry (i,j) of the 3-by-3 spatial Jacobian `grad_W(s,t)` is the derivative of velocity component i with respect to position component j at fixed time, in 1/s. A frozen field can ignore the second argument in both handles.

[`Phi_W = aces.wind.bodyWindGradient(grad_W, R_IB)`](#aces.wind.bodyWindGradient) transforms the evaluated spatial Jacobian into body axes. The optional `gradientToAngular` callback receives `(Phi_W, t)` or just `(Phi_W)` and returns a 3-by-1 apparent angular velocity `omega_w` in rad/s. The same choice is available for analytic, gridded and Fourier fields.

- The default [`fixedWingWindAngularVelocity(Phi_W)`](#aces.wind.fixedWingWindAngularVelocity) selects the gradient components in the [fixed-wing model](../../../../docs/theory/wind.md#wind-field-experienced-by-the-aircraft).
- Pass [`@aces.wind.windAngularVelocity`](#aces.wind.windAngularVelocity) to use the angular velocity `omega_W` of the skew-symmetric part of `Phi_W` as `omega_w`.

In this example the shear doubles between 1 and 2 seconds. The aircraft points east, so the vertical wind gradient along the east axis produces an apparent pitch rate.

```matlab
x_rb = [zeros(5,1); pi/2; 20; zeros(5,1)];
G = [0 0 0; 0 0 0; 0 0.1 0];
W = @(s,t) t*G*s;
grad_W = @(~,t) t*G;
field = aces.windModel("WindField", W, grad_W);
w_gen = field.output(zeros(0,1), x_rb, 2);
assert(norm(w_gen - [0; 0; 0; 0; -0.2; 0]) < 1e-14)
```

### Sampled fields

The static constructors `aces.wind.WindField.WindGrid` and `aces.wind.WindField.FourierWind` return a `WindField`. Supply strictly increasing north, east and down coordinate vectors in m, each with at least two points. Store the three NED velocities in m/s along the last array dimension. The first three dimensions follow MATLAB `ndgrid` order. In the table, N, E and D count spatial samples and T counts snapshots.

| Constructor | Size of `values` | Behavior |
| --- | --- | --- |
| [`WindField.WindGrid(north, east, down, values)`](#aces.wind.WindField.WindGrid) | N × E × D × 3 | One spatial grid, constant in time |
| `WindField.WindGrid(north, east, down, values, Time=times)` | N × E × D × T × 3 | Linear interpolation between snapshots at strictly increasing nonnegative times in seconds |
| [`WindField.FourierWind(north, east, down, values)`](#aces.wind.WindField.FourierWind) | N × E × D × 3 | Frozen periodic fit with an analytical spatial Jacobian |

`WindGrid` accepts nonuniform spacing. At construction it applies MATLAB `gradient` to each velocity component of each snapshot, using centered differences inside the grid and one-sided differences at the boundaries. It then interpolates velocities and nodal Jacobians separately with multilinear interpolation. For nonlinear data, the interpolated Jacobian can differ from the derivative of the piecewise linear velocity. With `Time`, supply at least two snapshots. Queries outside any sampled axis return `NaN` from the interpolants and cause `output` to reject the nonfinite wind.

`FourierWind` requires uniform spacing along each spatial axis. Supply one period per axis and omit the repeated endpoint. The period equals the sample count times the spacing. Both `W(s,t)` and `grad_W(s,t)` use the same frozen Fourier series at any position and ignore time.

Use `Modes=[mN mE mD]` to retain the first `mN`, `mE` and `mD` nonzero harmonics along north, east and down, respectively. Each count is an integer from zero through `floor(n/2)` for an axis with `n` samples. The constructor keeps a term only if it meets all three limits. Each harmonic includes both sine and cosine, except the Nyquist harmonic on an even grid, which has only a cosine. Zero removes variation along that axis, and `Modes=[0 0 0]` retains only the spatial mean. Omit `Modes` to keep all harmonics.

Here the down component varies sinusoidally with east position. Keeping only the first east harmonic reproduces its slope at the origin. The two snapshots of the grid have amplitudes 1 and 3 m/s.

```matlab
north = 0:2;
east = 0:7;
down = -1:1;
[~,E,~] = ndgrid(north, east, down);
calm = zeros(size(E));
values = cat(4, calm, calm, sin(pi*E/4));
frozen = aces.windModel("FourierWind", north, east, down, values, Modes=[0 1 0]);
grad_W = frozen.grad_W(zeros(3,1), 5);
assert(abs(grad_W(3,2) - pi/4) < 1e-13)

times = [0 2];
[~,E,~,T] = ndgrid(north, east, down, times);
calm = zeros(size(E));
snapshots = cat(5, calm, calm, (1+T).*sin(pi*E/4));
grid = aces.windModel("WindGrid", north, east, down, snapshots, 'Time', times);
assert(norm(grid.W([1; 2; 0], 1) - [0; 0; 2]) < 1e-13)
```

#### Comparing grid interpolation and Fourier fits

From `matlab/`, run the example with

```matlab
addpath('src','examples')
compareWindFields
```

`compareWindFields` fits the same frozen field with `WindGrid` and three `FourierWind` models. Edit the rows of `modes` to change the north, east and down limits. The default fits retain one, three and six harmonics per axis. The last fit captures all three waves used to generate the samples.

The first figure shows NED wind velocity along a northward line between grid nodes. The second shows the spatial Jacobian at those same positions. Each row corresponds to a velocity component and each column to a position coordinate. Compare the shortest wave in the velocity and gradient plots. Its small amplitude produces a large slope because the velocity changes over a short distance.

### Shaping filters

For a [shaping filter](../../../../docs/theory/wind.md#shaping-filter-models) with $n_w$ states, supply a square $n_w \times n_w$ matrix `A_w`, an $n_w \times 6$ matrix `B_w` and two $3 \times n_w$ output matrices. `C_delta_w_b` produces body-axis velocity fluctuations (m/s) and `C_omega_w` produces body-axis angular wind (rad/s). Each column of `B_w` corresponds to one of six independent Wiener inputs. Supply random increments separately when [integrating the state](../../../../docs/theory/simulation.md#extended-simulation-dynamics). Here the filter has two states and only the first two noise inputs affect the state.

```matlab
x_rb = [zeros(5,1); pi/2; 20; zeros(5,1)];
wind = aces.windModel("ShapingFilterWind", diag([-1 -2]), [eye(2) zeros(2,4)], ...
    [1 0; 0 1; 0 0], [0 0; 0 0; 1 1], [1; 0; 0]);
x_w = [2; 3];
f_w = wind.drift(x_w, x_rb, 0);
sigma_w = wind.diffusion(x_w, x_rb, 0);
w_gen = wind.output(x_w, x_rb, 0);
assert(isequal(f_w, [-2; -6]))
assert(isequal(size(sigma_w), [2 6]))
assert(norm(w_gen - [-2; 2; 0; 0; 0; 5]) < 1e-14)
```

## Function handles and custom classes

[`aces.windModel(numStates, numNoiseInputs, f_w, sigma_w, h_w, parameters)`](#aces.windModel) returns a [`FunctionWind`](#aces.wind.FunctionWind) with user-defined drift, diffusion and output maps. Supply `numStates` and `numNoiseInputs` as finite nonnegative integer-valued numeric scalars. The model stores both counts as `double`. Custom models choose their own noise dimension.

The three scalar function handles `f_w`, `sigma_w` and `h_w` each receive `(x_w, x_rb, t, parameters)`. The optional constructor argument `parameters` can be any fixed value, such as a numeric scalar or a struct. The adapter always passes a fourth argument, defaulting to `[]`. It checks callback results against the [common interface](#common-interface). Callers supply correctly shaped inputs, including for maps that ignore them.

This deterministic gust uses the NED down position from `x_rb` to set the target vertical wind speed. The gust speed is the only wind state.

```matlab
p = struct('tau', 4, 'gradient', 0.1);
f_w = @(x_w, x_rb, ~, p) (p.gradient*x_rb(3) - x_w) / p.tau;
sigma_w = @(~, ~, ~, ~) zeros(1,0);
h_w = @(x_w, ~, ~, ~) [0; 0; x_w; 0; 0; 0];
wind = aces.windModel(1, 0, f_w, sigma_w, h_w, p);
x_rb = [0; 0; -10; zeros(9,1)];
assert(wind.drift(2, x_rb, 0) == -0.75)
```

To define a custom class, subclass [`aces.wind.WindModel`](#aces.wind.WindModel), call `obj@aces.wind.WindModel(numStates, numNoiseInputs)` in the constructor and implement the three maps directly. Pass the constructor handle and its arguments to [`aces.windModel`](#aces.windModel). The [`windModels` example](../../../README.md#matlab-model-classes) implements a gust that decays toward zero using both callbacks and the `DecayingGust` class. Its constructor takes the decay time in seconds.

```matlab
addpath('src','examples')
wind = aces.windModel(@DecayingGust, 4);
x_rb = zeros(12,1);
assert(wind.drift(2, x_rb, 0) == -0.5)
```

## API reference

All models use the [same three method signatures](#common-interface).

::: +aces.windModel
    handler: matlab
    options:
      heading_level: 3
      show_root_heading: true
      show_signature: true
      show_source: false

::: +aces.wind
    handler: matlab
    options:
      heading_level: 3
      show_root_toc_entry: false
      filters: ["!^(drift|diffusion|output)$"]
      merge_constructor_into_class: true
      show_signature: true
      show_source: false
