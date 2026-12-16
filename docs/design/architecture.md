# Architecture and Model Design

ACES separates the definition of each subsystem from the way subsystems exchange signals and the way a solver advances the aircraft state. Julia and MATLAB share the [mathematical specification](../theory/simulation.md) and [notation](../../NOTATION.md). Each implementation defines its own types and calling conventions.

## Subsystem models

A model defines the parameters, inputs, outputs, and state evolution of one subsystem. Keep evolving state explicit so that evaluating a model twice at the same time with the same state and inputs gives the same result. A stateless model computes its output directly from its inputs.

For example, an ideal actuator passes a command through to the aircraft. A first-order actuator introduces a state that tracks the command. Both provide an actuator configuration to the aerodynamic model. The [actuator theory](../theory/actuators.md) defines the two models.

## Simulation assembly

Assembly connects the selected models, assigns their state and noise blocks, and evaluates their outputs in dependency order. The [simulation theory](../theory/simulation.md) gives the signal-flow diagram and the ordering of the coupled equations. The numerical solver advances the assembled system and supplies the state and time for each evaluation.

## Adding a model

Start with the subsystem's theory to identify required signals, coordinate frames, and dimensions. Consult the [Julia](../../julia/src/CODE.md) or [MATLAB](../../matlab/src/CODE.md) implementation reference for the corresponding interface. Check the model in isolation before testing it in the coupled system. Keep reusable models in ACES and aircraft-specific data and tuning in the downstream project.
