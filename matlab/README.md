# ACES — MATLAB

This is the MATLAB implementation of [ACES (Aircraft Control and Estimation Simulator)](../README.md), a modular simulation framework for aircraft flight dynamics, control, and estimation. The shared framework describes the interconnection of rigid-body, environment, wind, aerodynamic, actuator, measurement, estimator, and controller models into deterministic or stochastic dynamical systems.

The MATLAB implementation is under active development. Capabilities are being introduced incrementally, and public interfaces may change before the first stable release. Not all capabilities of the Julia implementation or shared theory are currently supported. The MATLAB implementation is independent of Julia at runtime.

## Installation

Requirements:

- Minimum MATLAB release: **[TODO: specify supported release]**.
- Required toolboxes: **[TODO: specify dependencies, if any]**.
- Supported installation or toolbox distribution method: **[TODO: document once available]**.

To obtain a local checkout:

```sh
git clone https://github.com/PACE-Laboratory/ACES.git
cd ACES/matlab
```

Open MATLAB in the `matlab/` directory.

**[TODO: document the supported setup procedure, including the source path or MATLAB Project configuration.]**

## Quick start

The following example will demonstrate deterministic rigid-body motion under gravity with zero aerodynamic loads, using the capabilities available in the MATLAB implementation.

**[TODO: provide a runnable MATLAB example that constructs the model, specifies initial conditions, simulates its motion, and retrieves the resulting rigid-body state.]**

**[TODO: document the supported attitude parameterization, state ordering, state layout and extraction interfaces, simulation result format, and preflight validation procedure, where applicable.]**

## Visualizing saved results

Plotting is owned by downstream aircraft projects. ACES is intended to provide the mathematical models and numerical simulation results rather than aircraft-specific visualization or publication plotting utilities.

**[TODO: document how to extract saved states, convert attitude representations, and recover available subsystem signals for visualization.]**

## Aircraft-specific models

Reusable baseline models belong in ACES. Models specific to an aircraft should normally live in the user's workspace or in a separate MATLAB project or namespace.

The intended MATLAB architecture uses value classes for reusable parameterized mathematical models and function handles where appropriate. Numerical state is managed externally to model objects, and system assembly and integration are performed by numerical functions. Extensions should follow the implemented subsystem contracts and the shared mathematical specification.

**[TODO: provide a runnable example of a custom aerodynamic model, including its interface, implementation, and use in a simulation.]**

**[TODO: document supported model extension interfaces, namespace conventions, and validation requirements.]**

## Documentation

The shared [notation reference](../NOTATION.md) and [theory](../theory/) define the canonical mathematics and simulation contracts for both implementations. MATLAB-specific implementation and API documentation should describe how those contracts are realized in MATLAB, using source help comments and implementation documentation alongside the corresponding source files.

**[TODO: document the MATLAB API reference organization and commands for accessing local function and class documentation.]**

The [ACES documentation site](https://pace-laboratory.github.io/ACES/dev/) provides project documentation. During the repository transition, the published site may still reflect the previous Julia-only layout. See the shared [documentation directory](../docs/) for the applicable website build instructions.

## Testing

The MATLAB implementation is intended to maintain its own tests, with shared mathematical verification cases used where applicable. Tests should verify the documented equations, physical invariants, and numerical behavior independently of the Julia implementation. Comparisons with Julia provide additional verification of equivalent capabilities.

**[TODO: document the test suite location, setup requirements, and exact commands for running focused tests and the complete MATLAB test suite.]**

## License

ACES is distributed under the GNU General Public License, version 3. See [LICENSE](../LICENSE) for the full terms.
