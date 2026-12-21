# ACES

ACES (Aircraft Control and Estimation Simulator) is a framework for aircraft flight dynamics, control, and estimation with independent Julia and MATLAB implementations.

Start with [model design](design/architecture.md) to see how subsystems exchange signals. The [notation reference](../NOTATION.md) defines the symbols used in the equations.

## Getting started

- [Julia quick start](../julia/README.md#quick-start) constructs and simulates an aircraft under gravity.
- [MATLAB quick start](../matlab/README.md#quick-start) uses the [aircraft state layout](../matlab/src/CODE.md) to evaluate [Euler-angle rigid-body dynamics](../matlab/src/+aces/+rigidbody/CODE.md), [gravity and density](../matlab/src/+aces/+environment/CODE.md), [wind](../matlab/src/+aces/+wind/CODE.md), [measurement](../matlab/src/+aces/+measurement/CODE.md), [estimator](../matlab/src/+aces/+estimation/CODE.md), [controller](../matlab/src/+aces/+control/CODE.md) and [actuator](../matlab/src/+aces/+actuator/CODE.md) models.

## Theory and implementation

The [coupled simulation](theory/simulation.md) defines the state order, signal flow, and equations of motion. Use the links below to compare each mathematical model with its Julia interface.

| Theory | Julia |
| --- | --- |
| [Simulation](theory/simulation.md) | [Simulation assembly](../julia/src/CODE.md) |
| [Rigid-body dynamics](theory/rigid-body.md) | [Rigid-body models and attitude conversions](../julia/src/models/rigid_body/CODE.md) |
| [Environment](theory/environment.md) | [Gravity and atmospheric density](../julia/src/models/environment/CODE.md) |
| [Wind](theory/wind.md) | [Wind fields and shaping filters](../julia/src/models/wind/CODE.md) |
| [Aerodynamics](theory/aerodynamics.md) | [Nominal and residual loads](../julia/src/models/aerodynamics/CODE.md) |
| [Actuators](theory/actuators.md) | [Actuator models](../julia/src/models/actuators/CODE.md) |
| [Measurement](theory/measurement.md) | [Measurement models](../julia/src/models/measurement/CODE.md#built-in-measurement-models) |
| [Estimation](theory/estimation.md) | [Estimators](../julia/src/models/estimation/CODE.md#built-in-estimators) |
| [Control](theory/control.md) | [Controllers](../julia/src/models/control/CODE.md) |
