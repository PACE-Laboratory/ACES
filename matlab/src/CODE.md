# MATLAB aircraft model and state layout

[Simulation theory](../../docs/theory/simulation.md) defines the order of the state blocks and independent noise sources. See the [MATLAB quick start](../README.md#quick-start) for a complete example.

## Aircraft composition

`aces.AircraftModel` is a value class. Pass subsystems as named arguments. The model retains the supplied parameters, computes the index sets once, and keeps its properties read-only. Construct a new aircraft to change the selection. The evolving state lives outside the model.

| Argument | Stored information |
| --- | --- |
| `RigidBody` | Required. The [rigid body](+aces/+rigidbody/CODE.md) occupies the first 12 rows with Euler angles, 13 with a unit quaternion or 18 with a rotation matrix. Custom models supply their own `NumStates`. |
| `Environment` | Stateless. It contributes no layout field. |
| `Aerodynamics`, `Residual` | Separate nominal and residual [aerodynamic models](../../docs/theory/aerodynamics.md). |
| `Actuator` | An [actuator model](+aces/+actuator/CODE.md) provides dynamics and physical output. A struct with only `NumStates` suffices for indexing. |
| `Wind` | A [wind model](+aces/+wind/CODE.md) provides drift, diffusion and generalized wind velocity. Only `NumStates` contributes to the state layout. |
| `Estimator`, `Controller`, `Measurement` | Each supplies the dimension of the corresponding state block. |

Supply each state block as a scalar struct or value object with a finite, nonnegative integer `NumStates`. An omitted optional subsystem or an explicit `[]` occupies no indices. A stateless model with `NumStates = 0` is retained, including any other supplied parameters.

## Working with state columns

- `layout = model.Layout` gives the struct computed once by `aces.stateLayout(model)` during construction. Each block is a row of consecutive one-based indices or `[]`. Both `layout.NumStates` and `model.NumStates` give the total length.
- Create a column with `x0 = zeros(layout.NumStates, 1)` and assign each initial state by its indices, for example `x0(layout.RigidBody) = x_rb`.
- For the built-in rigid body, `layout.RigidBody(model.RigidBody.Layout.Attitude)` gives the attitude indices in the full state. The [rigid-body layout](+aces/+rigidbody/CODE.md#state-and-loads) also provides local indices for position, velocity and angular velocity.
- `states = aces.stateComponents(model, x)` takes one real numeric column of length `model.NumStates`. The returned struct has the eight subsystem fields, each a column with MATLAB value semantics. Stateless columns have size 0-by-1. To extract just one block, use `x(layout.Wind, :)`.

The core checks dimensions and leaves each subsystem to interpret its own coordinates. For the built-in rigid body, pass `states.RigidBody` directly to `model.RigidBody.dynamics`. Use `model.RigidBody.stateView(states.RigidBody)` to obtain the struct expected by the [wind maps](+aces/+wind/CODE.md#common-interface).
