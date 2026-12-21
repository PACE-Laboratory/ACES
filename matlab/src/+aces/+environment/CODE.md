# MATLAB environment

Call `[g, rho] = env.output(s)` with the aircraft's 3-by-1 North-East-Down (NED) position `s` in meters. The result is a 3-by-1 NED gravitational acceleration `g` in m/s² and a nonnegative scalar atmospheric density `rho` in kg/m³. Use `env.gravity(s)` or `env.density(s)` for one field. Inputs and results are finite real `single` or `double` values.

The [environment](../../../../docs/theory/environment.md) has no state, noise inputs or time argument. Pass it to [`aces.AircraftModel`](../../CODE.md#aircraft-composition) and extract position using the [rigid-body layout](../+rigidbody/CODE.md#state-and-loads). The [wind model](../+wind/CODE.md) is separate.

```matlab
body = aces.rigidbody.RigidBody(2, eye(3));
model = aces.AircraftModel(RigidBody=body, Environment=aces.environmentModel());
x_rb = zeros(body.NumStates, 1);
x_rb(body.Layout.Position) = [100; 500; -1000];
s = x_rb(body.Layout.Position);
[g, rho] = model.Environment.output(s);
assert(isequal(g, [0; 0; 9.81]) && rho == 1.225)
```

## Built-in models

`aces.environmentModel()` constructs `aces.environment.Environment()` with uniform gravity, constant density and a sea-level origin. Pass `"Environment"` and any of the named options `Gravity`, `Density` and `h0` to change the defaults. The component constructors below are in the `aces.environment` namespace.

| Component | Parameters and defaults | Evaluation |
| --- | --- | --- |
| `UniformGravity(g)` | Nonnegative downward magnitude, default 9.81 m/s² | `gravity(s)` |
| `ConstantDensity(rho)` | Nonnegative density, default 1.225 kg/m³ | `density(h)` |
| `ExponentialDensity(rho0, h0, h_scale)` | Nonnegative reference density in kg/m³, reference altitude in m and positive scale height in m | `density(h)` |
| `NASAMetricAtmosphere()` | [NASA Glenn metric fits](../../../../docs/theory/environment.md#nasa-standard-atmosphere) | `density(h)` |

Each built-in density component takes scalar altitude `h` in meters above mean sea level (MSL). The composite computes it with `aces.environment.altitude(s, h0)`, where `h0` is the MSL altitude of the NED origin. The helper defaults to `h0 = 0`. See the [environment notation](../../../../NOTATION.md#environment-model).

The [exponential atmosphere](../../../../docs/theory/environment.md#exponential-density) stores its own reference altitude `h0` independently of the origin. Here the reference density is at sea level, the NED origin is at 250 m and the aircraft is one scale height above sea level.

```matlab
atmosphere = aces.environment.ExponentialDensity(1.225, 0, 8500);
env = aces.environmentModel("Environment", Gravity=aces.environment.UniformGravity(9.807), ...
    Density=atmosphere, h0=250);
s = [0; 0; -8250];
assert(aces.environment.altitude(s, env.h0) == 8500)
assert(abs(env.density(s) - 1.225/exp(1)) < 1e-14)
```

For the NASA fits, MATLAB follows Julia in starting the lower stratosphere at 11,000 m and the upper stratosphere at 25,000 m. Below sea level it extrapolates the troposphere fit. Run [`EnvironmentModels`](../../../README.md#matlab-model-classes) to compare the atmospheres.

## Function handles and custom classes

`aces.environmentModel("Function", h_g, h_rho)` constructs the same `Environment` as `aces.environment.Environment(Gravity=h_g, Density=h_rho)`. Either option can also pair a handle with a built-in component. Both callbacks receive the full position `s`, so density may vary horizontally. The environment applies `h0` only when evaluating a density object. Capture fixed parameters in the handles. Keep both maps deterministic.

```matlab
gravity = aces.environment.UniformGravity();
rho0 = 1.2;
h_g = @(s) gravity.gravity(s);
h_rho = @(s) rho0 * (1 + 0.01*sin(s(1)/1000));
env = aces.environmentModel("Function", h_g, h_rho);
[g, rho] = env.output([0; 100; -500]);
assert(rho == rho0)
```

Custom components are ordinary scalar value objects. Supply an object implementing `g = gravity(obj, s)` as `Gravity` or one implementing `rho = density(obj, h)` as `Density`. The latter receives scalar MSL altitude in meters. Neither component requires an ACES superclass.

For a complete environment, subclass `aces.environment.EnvironmentModel` and implement `g = gravity(obj, s)` and `rho = density(obj, s)`. The inherited `output` calls both. Pass the constructor handle and its arguments to `aces.environmentModel` or supply an instance directly to `aces.AircraftModel`.

## API reference

::: +aces.environmentModel
    handler: matlab
    options:
      heading_level: 3
      show_root_heading: true
      show_signature: true
      show_source: false

::: +aces.environment
    handler: matlab
    options:
      heading_level: 3
      show_root_toc_entry: false
      filters: ["!^(gravity|density|output)$"]
      merge_constructor_into_class: true
      show_signature: true
      show_source: false
