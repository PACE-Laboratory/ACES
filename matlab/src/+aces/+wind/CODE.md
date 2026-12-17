# MATLAB wind

Pass an `aces.wind.WindModel` value object as `Wind` to [`aces.AircraftModel`](../../CODE.md). The aircraft assigns the wind state block. The caller supplies its current value, the decoded rigid-body state and time. See the [wind theory](../../../../docs/theory/wind.md), [notation](../../../../NOTATION.md#wind-model) and [coupled dynamics](../../../../docs/theory/simulation.md#extended-simulation-dynamics).

## Air-relative velocities

In this example the aircraft points east. An eastward wind of 4 m/s reduces the aircraft's forward airspeed from 20 to 16 m/s.

```matlab
wind = aces.wind.ConstantWind([0; 4; 0]);
model = aces.AircraftModel(RigidBody=aces.rigidbody.RigidBody(2, eye(3)), Wind=wind);
x_rb = model.RigidBody.stateView([zeros(3,1); 0; 0; pi/2; 20; 0; 0; zeros(3,1)]);
x_w = zeros(model.Wind.NumStates, 1);
w_gen = model.Wind.output(x_w, x_rb, 0);
[v_r, omega_r] = aces.wind.windTriangle(x_rb, w_gen);
assert(norm(v_r - [16; 0; 0]) < 1e-14)
```

[`windTriangle`](#aces.wind.windTriangle) returns two body-frame columns for use with [actuators](../+actuator/CODE.md) and other models that depend on air-relative motion. Only the translational wind needs rotation into the body frame.

## Common interface

Use finite real `single` or `double` arrays and column vectors. With a full simulation state `x`, obtain the `NumStates`-row column `x_w` from `x(model.Layout.Wind, :)`. Supply the time `t` as a scalar.

The [state utilities](../../CODE.md#working-with-state-columns) return the raw rigid-body column. For any [attitude representation](../+rigidbody/CODE.md#attitude-conversions), use `x_rb = model.RigidBody.stateView(states.RigidBody)`. The wind maps take this struct with inertial position `s`, body-to-inertial rotation `R_IB` (3-by-3), and body-frame velocities `v` and `omega`. Each vector has three rows.

| Call | Result | Size |
| --- | --- | --- |
| `wind.drift(x_w, x_rb, t)` | State drift `f_w` | `NumStates` by 1 |
| `wind.diffusion(x_w, x_rb, t)` | Wiener input matrix `sigma_w` | `NumStates` by `NumNoiseInputs` |
| `wind.output(x_w, x_rb, t)` | Generalized velocity `[w; omega_w]` with inertial translation followed by apparent body-frame angular velocity | 6 by 1 |

The dimensions are read-only. A stateless model takes `zeros(0,1)` as its state. A deterministic model returns `zeros(NumStates,0)` for diffusion. All maps must give the same results when repeated with the same inputs. Keep evolving state and random draws outside the maps.

## Built-in models

- [`ConstantWind(w, omega_w)`](#aces.wind.ConstantWind) takes two three-vectors. Omit the second for zero angular wind or both for calm air. Omitting the aircraft's `Wind` argument leaves the field empty.
- [`FrozenWindField(W, grad_W, gradientToAngular)`](#aces.wind.FrozenWindField) calls `W(s,t)` and `grad_W(s,t)` for the inertial velocity column and its 3-by-3 spatial gradient. [`bodyWindGradient`](#aces.wind.bodyWindGradient) transforms the gradient before the angular map runs. The default is [`fixedWingAngularVelocity`](#aces.wind.fixedWingAngularVelocity). Pass `@aces.wind.windAngularVelocity` to use the [skew-symmetric part](#aces.wind.windAngularVelocity) instead.
- [`ShapingFilterWind(A_w, B_w, C_delta_w_b, C_omega_w, w_bar)`](#aces.wind.ShapingFilterWind) rotates the translational fluctuation into inertial axes and adds the optional bulk wind `w_bar` (default zero). The angular fluctuation stays in body axes.

For a prescribed field, supply the field and its gradient in the same coordinates. This example uses the `x_rb` above.

```matlab
G = [0 0 0; 0 0 0; 0 0.1 0];
field = aces.wind.FrozenWindField(@(s,t) G*s, @(s,t) G);
w_gen = field.output(zeros(0,1), x_rb, 0);
assert(norm(w_gen - [0; 0; 0; 0; -0.1; 0]) < 1e-14)
```

For a [shaping filter](../../../../docs/theory/wind.md#shaping-filter-models) with $n_w$ states, supply a square $n_w \times n_w$ matrix `A_w`, an $n_w \times 6$ matrix `B_w` and two $3 \times n_w$ output matrices. Here the filter has two states and only the first two noise inputs affect the state.

```matlab
wind = aces.wind.ShapingFilterWind(diag([-1 -2]), [eye(2) zeros(2,4)], ...
    [1 0; 0 1; 0 0], [0 0; 0 0; 1 1], [1; 0; 0]);
x_w = [2; 3];
f_w = wind.drift(x_w, x_rb, 0);          % [-2; -6]
sigma_w = wind.diffusion(x_w, x_rb, 0);  % 2-by-6
w_gen = wind.output(x_w, x_rb, 0);       % [-2; 2; 0; 0; 0; 5]
```

## Function handles and custom classes

Use [`FunctionWind(numStates, numNoiseInputs, f, sigma, h, parameters)`](#aces.wind.FunctionWind) for user-defined drift, diffusion and output maps. Each handle receives the same inputs as the public method followed by the fixed `Parameters` value (default `[]`). The adapter checks each result against the table above. This deterministic gust has one external state and no noise inputs.

```matlab
f = @(x_w, ~, ~, tau) -x_w / tau;
sigma = @(~, ~, ~, ~) zeros(1,0);
h = @(x_w, ~, ~, ~) [0; 0; x_w; 0; 0; 0];
wind = aces.wind.FunctionWind(1, 0, f, sigma, h, 4);
assert(wind.drift(2, x_rb, 0) == -0.5)
```

To define a custom class, subclass [`aces.wind.WindModel`](#aces.wind.WindModel), call `obj@aces.wind.WindModel(numStates, numNoiseInputs)` in the constructor and implement the three maps directly. See `matlab/examples/DecayingGust.m` for the same gust as a value class. From `matlab/`, run `addpath('src','examples')` and then `windModels` to compare the models in an aircraft.

## API reference

All models use the [same three method signatures](#common-interface).

::: +aces.wind
    handler: matlab
    options:
      heading_level: 3
      show_root_toc_entry: false
      filters: ["!^(drift|diffusion|output)$"]
      merge_constructor_into_class: true
      show_signature: true
      show_source: false
