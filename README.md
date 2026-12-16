# ACES

ACES (Aircraft Control and Estimation Simulator) is a modular simulation framework for aircraft flight dynamics, control, and estimation. It provides a common mathematical specification and independent Julia and MATLAB implementations.

The framework describes the interconnection of rigid body, environment, wind, aerodynamic, actuator, measurement, estimator, and controller models into deterministic or stochastic dynamical systems. Each implementation supports a subset of the shared specification and provides interfaces appropriate to its language.

ACES is under active development. Public interfaces and supported capabilities may change before stable releases. The Julia implementation is the existing implementation; MATLAB is being developed incrementally.

## Implementations

| Implementation | Documentation |
| --- | --- |
| Julia | [Installation, quick start, API usage, and testing](julia/README.md) |
| MATLAB | [MATLAB implementation](matlab/README.md) |

The implementations are independent and do not require one another at runtime. Consult the corresponding implementation documentation for supported capabilities, dependencies, and usage.

## Theory and notation

The shared [notation reference](NOTATION.md) and [theory](theory/) define the canonical mathematical symbols, governing equations, assumptions, subsystem contracts, and simulation assembly conventions. They are authoritative for both implementations. Language-specific implementation documentation describes how those mathematical models are realized in code.

## Repository organization

```text
ACES/
├── AGENTS.md       # Project-wide development instructions
├── README.md
├── LICENSE
├── NOTATION.md     # Canonical notation
├── theory/         # Shared mathematical specification
├── julia/          # Julia package and documentation
├── matlab/         # MATLAB implementation and documentation
├── verification/   # Shared verification cases (as developed)
└── docs/           # Documentation website and build tooling
```

## Development and verification

Each implementation maintains its own source code, dependencies, tests, and examples. Shared verification cases, as they are developed, provide a basis for checking mathematical correctness and comparing equivalent numerical results across implementations. Differences in supported capabilities, programming interfaces, and numerical methods are permitted; implemented models must conform to the shared theory.

Reusable baseline models belong in ACES. Aircraft-specific models, experimental data, controller tuning, and visualization normally belong in downstream aircraft projects.

See [AGENTS.md](AGENTS.md) and the applicable implementation instructions for development conventions. Refer to the implementation documentation for test and execution commands.

## Documentation

The [ACES documentation site](https://pace-laboratory.github.io/ACES/dev/) contains the project documentation. During the repository transition, the published site may continue to reflect the Julia implementation. The shared theory and notation in this repository remain the authoritative sources.

## License

ACES is distributed under the BSD 3-Clause license. See [LICENSE](LICENSE) for the full terms.
