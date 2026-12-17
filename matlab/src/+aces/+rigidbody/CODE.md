# MATLAB rigid-body dynamics

Use `aces.rigidbody.RigidBody(m, MoI)` on its own or as the `RigidBody` argument to [`aces.AircraftModel`](../../CODE.md). The model stores a positive mass `m` in kg and a symmetric positive definite 3-by-3 inertia matrix `MoI` in kg·m² about the center of gravity, expressed in body axes. Both parameters are finite and read-only. The read-only `Attitude` property defaults to `aces.rigidbody.EulerAngles()`. Select another representation with `Attitude=aces.rigidbody.UnitQuaternion()` or `Attitude=aces.rigidbody.RotationMatrix()`.

## State and loads

Supply `x_rb = [s; coordinates; v; omega]` as a column of length `body.NumStates`. Use real `single` or `double` arrays. The [rigid-body theory](../../../../docs/theory/rigid-body.md) and [notation](../../../../NOTATION.md#rigid-body-dynamics) define the frames and signs.

`body.Layout` contains read-only, one-based index ranges within `x_rb`. For example, `x_rb(body.Layout.Attitude)` extracts the attitude column for any representation.

| `body.Layout` field | Value | Euler (12 states) | Quaternion (13 states) | Matrix (18 states) |
| --- | --- | --- | --- | --- |
| `Position` | NED position `s` in m | 1–3 | 1–3 | 1–3 |
| `Attitude` | `Theta`, `q_IB` or `R_IB(:)` | 4–6 | 4–7 | 4–12 |
| `Velocity` | Inertial velocity `v` in body axes in m/s | 7–9 | 8–10 | 13–15 |
| `AngularVelocity` | Angular velocity `omega` in body axes in rad/s | 10–12 | 11–13 | 16–18 |

`body.dynamics(x_rb, F, M, g)` returns a derivative in state order with the same size as `x_rb`. Pass three 3-by-1 columns for force `F` in N, moment `M` about the center of gravity in N·m, and gravitational acceleration `g` in m/s². Express both loads in body axes and gravity in North-East-Down (NED) axes. Exclude weight from `F` because the model applies gravity separately.

For example, an aircraft initially moving east at 20 m/s travels 40 m east and falls 19.62 m in two seconds under gravity alone. The solver holds the evolving state.

```matlab
body = aces.rigidbody.RigidBody(2, diag([1 2 3]));
z = zeros(3,1);
g = [0; 0; 9.81];
x0 = [0; 0; -100; 0; 0; pi/2; 20; 0; 0; z];
[~, x] = ode45(@(~, x_rb) body.dynamics(x_rb, z, z, g), [0 2], x0);
state = body.stateView(x(end,:).');
assert(norm(state.s - [0; 40; -80.38]) < 1e-10)
```

`body.stateView(x_rb)` returns a struct with `s`, `R_IB`, `v` and `omega`. The 3-by-3 rotation `R_IB` maps body components to NED. Pass this struct to the [wind maps](../+wind/CODE.md#common-interface). See the [quick start](../../../README.md#quick-start) for a complete example with an aircraft state column.

## Attitude conversions

[`aces.rigidbody.AttitudeRepresentation`](#aces.rigidbody.AttitudeRepresentation) provides `source.convertTo(target, coordinates)`. It computes the body-to-NED rotation with `source.toRotationMatrix(coordinates)`, then calls `target.fromRotationMatrix(R_IB)`. Each built-in `fromRotationMatrix` method validates its input with [`aces.so3.mustBeRotationMatrix`](../+so3/CODE.md#rotations-and-rotation-vectors). Conversion returns a new coordinate column and leaves the solver state unchanged.

For example, initialize a quaternion body using roll, pitch and yaw, then recover principal Euler angles for display.

```matlab
euler = aces.rigidbody.EulerAngles();
quat = aces.rigidbody.UnitQuaternion();
body = aces.rigidbody.RigidBody(2, diag([1 2 3]), Attitude=quat);
Theta = [0; pi/3; 0];
q_IB = euler.convertTo(quat, Theta);
x0 = [zeros(3,1); q_IB; 20; 0; 0; 0; 0; 1];
angles = body.Attitude.convertTo(euler, x0(body.Layout.Attitude));
assert(numel(x0) == body.NumStates)
assert(norm(angles - Theta) < 1e-14)
```

### Rotation matrices

[`RotationMatrix`](#aces.rigidbody.RotationMatrix) stores the nine entries of the body-to-NED rotation in MATLAB column order. `fromRotationMatrix(R_IB)` returns `R_IB(:)` and `toRotationMatrix(coordinates)` reshapes that column to 3-by-3. To locate the attitude in the full aircraft state, map the local indices through `model.Layout.RigidBody`.

```matlab
matrix = aces.rigidbody.RotationMatrix();
body = aces.rigidbody.RigidBody(2, eye(3), Attitude=matrix);
model = aces.AircraftModel(RigidBody=body, Actuator=aces.actuator.FirstOrderActuator(0.5));
rows = model.Layout.RigidBody(body.Layout.Attitude);
x0 = zeros(model.NumStates, 1);
x0(rows) = body.Attitude.fromRotationMatrix(eye(3));
states = aces.stateComponents(model, x0);
state = body.stateView(states.RigidBody);
assert(isequal(state.R_IB, eye(3)))
assert(isequal(model.Layout.Actuator, 19))
```

The 9-by-3 rate matrix maps body angular velocity to the stacked columns of the [continuous-time rotation derivative](../../../../docs/theory/rigid-body.md#rigid-body-kinematics). Initialize the block with a proper rotation. The model neither projects the matrix onto $\mathsf{SO}(3)$ nor enforces its constraints during numerical integration. Ordinary additive integration can introduce orthogonality drift.

### Unit quaternions

[`UnitQuaternion`](#aces.rigidbody.UnitQuaternion) uses four [scalar-first coordinates](../../../../docs/theory/rigid-body.md#unit-quaternions). Initialize the identity attitude with `[1; 0; 0; 0]`. A zero quaternion raises `aces:ZeroQuaternion`. The rotation map normalizes a local copy of a finite, nonzero quaternion. The rate map uses the supplied coordinates directly, preserving the sign of the integrated state as the aircraft rotates through 180°. Start with a unit quaternion and monitor its norm for numerical drift.

`fromRotationMatrix` returns a unit quaternion with a nonnegative scalar component. At an exact half-turn the scalar component vanishes and the [shared inverse formula](../../../../docs/theory/rigid-body.md#unit-quaternions) divides by zero. MATLAB recovers the quaternion using its largest-magnitude component. When the scalar is zero, MATLAB chooses the sign that makes the first largest-magnitude vector component positive.

### Euler angles

[`EulerAngles`](#aces.rigidbody.EulerAngles) uses three [roll-pitch-yaw coordinates](../../../../docs/theory/rigid-body.md#euler-angles) in radians. The [inverse rotation map](../../../../docs/theory/rigid-body.md#euler-angles-from-a-rotation) returns principal angles. It chooses zero yaw when the magnitude of the pitch cosine is at most eight machine epsilons.

The [Euler rate map](../../../../docs/theory/rigid-body.md#rigid-body-kinematics) is singular at pitch $\pm\pi/2$. When `abs(cos(Theta(2))) <= sqrt(eps(class(Theta)))`, Euler `rateMatrix`, `kinematics`, `kinematicsMatrix` and `dynamics` raise `aces:SingularEulerRates`. Rotation conversion and `stateView` remain available.

## Kinematics and matrices

Use `attitude = body.Attitude` and `n = attitude.NumCoordinates`. The pose `eta = [s; coordinates]` has `3 + n` rows.

| Call | Result |
| --- | --- |
| `attitude.rateMatrix(coordinates)` | `n`-by-3 map from angular velocity to Euler rates (`L_IB`), quaternion rates (`Xi/2`) or column-stacked rotation rates |
| `attitude.kinematics(coordinates, omega)` | Coordinate rates as an `n`-row column |
| `body.kinematicsMatrix(eta)` | `(3 + n)`-by-6 matrix `J_eta` mapping `nu = [v; omega]` to the derivative of `eta` |
| `body.massMatrix()` | 6-by-6 generalized mass matrix in velocity order |

Use the [SO(3) utilities](../+so3/CODE.md) for the hat and vee maps, rotation vectors, and left and right Jacobians.

## API reference

::: +aces.rigidbody
    handler: matlab
    options:
      heading_level: 3
      show_root_toc_entry: false
      merge_constructor_into_class: true
      show_signature: true
      show_source: false
