# MATLAB aircraft model and state layout

[Simulation theory](../../docs/theory/simulation.md) defines the order of the state blocks and independent noise sources. See the [MATLAB quick start](../README.md#quick-start) for a complete example.

## Aircraft composition

`aces.AircraftModel` is a value class. Pass subsystems as named arguments. The model retains the supplied parameters, computes the index sets once, and keeps its properties read-only. Construct a new aircraft to change the selection. The evolving state lives outside the model.

| Argument | Stored information |
| --- | --- |
| `RigidBody` | Required. Its `NumStates` determines the first block, including for custom [rigid-body coordinates](../../docs/theory/rigid-body.md). |
| `Environment` | Stateless. It contributes no layout field. |
| `Aerodynamics`, `Residual` | Separate nominal and residual [aerodynamic models](../../docs/theory/aerodynamics.md). |
| `Actuator` | An [actuator model](+aces/+actuator/CODE.md) provides dynamics and physical output. A struct with only `NumStates` suffices for indexing. |
| `Estimator`, `Controller`, `Wind`, `Measurement` | Each supplies the dimension of the corresponding state block. |

Supply each state block as a scalar struct or value object with a finite, nonnegative integer `NumStates`. An omitted optional subsystem or an explicit `[]` occupies no indices. A stateless model with `NumStates = 0` is retained, including any other supplied parameters.

## Working with state columns

- `layout = model.Layout` gives the struct computed once by `aces.stateLayout(model)` during construction. Each block is a row of consecutive one-based indices or `[]`. Both `layout.NumStates` and `model.NumStates` give the total length.
- Create a column with `x0 = zeros(layout.NumStates, 1)` and assign each initial state by its indices, for example `x0(layout.RigidBody) = x_rb`.
- `states = aces.stateComponents(model, x)` takes one real numeric column of length `model.NumStates`. The returned struct has the eight subsystem fields, each a column with MATLAB value semantics. Stateless columns have size 0-by-1. To extract just one block, use `x(layout.Wind, :)`.

The core treats the coordinates within each block as opaque. It checks dimensions without evaluating subsystem equations or enforcing physical constraints such as quaternion normalization.
