# ACES

ACES (Aircraft Control and Estimation Simulator) is a modular simulation framework for aircraft flight dynamics, control, and estimation. It provides a common mathematical specification and independent Julia and MATLAB implementations.

The framework describes the interconnection of rigid body, environment, wind, aerodynamic, actuator, measurement, estimator, and controller models into deterministic or stochastic dynamical systems. Each implementation supports a subset of the shared specification and provides interfaces appropriate to its language.

ACES is under active development. Public interfaces and supported capabilities may change before stable releases. The Julia implementation is the existing implementation; MATLAB is being developed incrementally.

See the [documentation guide](docs/index.md) for quick starts and links to the theory and implementation of each subsystem.

## Implementations

| Implementation | Documentation |
| --- | --- |
| Julia | [Installation, quick start, API usage, and testing](julia/README.md) |
| MATLAB | [MATLAB implementation](matlab/README.md) |

The implementations are independent and do not require one another at runtime. Consult the corresponding implementation documentation for supported capabilities, dependencies, and usage.

## Theory and notation

The shared [notation reference](NOTATION.md) and [simulation theory](docs/theory/simulation.md) define the canonical mathematical symbols, governing equations, assumptions, subsystem contracts, and simulation assembly conventions. They are authoritative for both implementations. Language-specific implementation documentation describes how those mathematical models are realized in code.

## Repository organization

```text
ACES/
├── AGENTS.md       # Project-wide development instructions
├── README.md
├── LICENSE
├── NOTATION.md     # Canonical notation
├── zensical.toml   # Shared website configuration
├── julia/          # Julia package and documentation
├── matlab/         # MATLAB implementation and documentation
├── verification/   # Shared verification cases (as developed)
└── docs/           # Website pages, assets, and dependencies
    ├── theory/     # Shared mathematical specification
    └── design/     # Architecture, composition, and modeling interfaces
```

## Development and verification

Each implementation maintains its own source code, dependencies, tests, and examples. Shared verification cases, as they are developed, provide a basis for checking mathematical correctness and comparing equivalent numerical results across implementations. Differences in supported capabilities, programming interfaces, and numerical methods are permitted; implemented models must conform to the shared theory.

Reusable baseline models belong in ACES. Aircraft-specific models, experimental data, controller tuning, and visualization normally belong in downstream aircraft projects.

See [AGENTS.md](https://github.com/PACE-Laboratory/ACES/blob/main/AGENTS.md) and the applicable implementation instructions for development conventions. Refer to the implementation documentation for test and execution commands.

## Documentation

The [architecture and model design overview](docs/design/architecture.md) explains how subsystems fit together. Implementation details live beside the source in each language's `CODE.md` files. Start with [Julia simulation assembly](julia/src/CODE.md) or the [MATLAB aircraft model](matlab/src/CODE.md).

To build the [ACES documentation site](https://pace-laboratory.github.io/ACES/), set up a Python 3.12 environment once from the repository root. The site requires neither Julia nor MATLAB.

```sh
cd docs
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

With the environment active, run either command from `docs/`.

```sh
zensical build
zensical serve
```

The build writes to `docs/site/`. The preview at [localhost:8000](http://localhost:8000/) reloads when the source files change. MathJax loads from jsDelivr in the browser.

Edit Markdown in place and write links relative to each source file. Use `$...$` for inline math and `$$...$$` for display math. The symlink `docs/zensical.toml` points to the repository configuration so Zensical can read [notation](NOTATION.md), shared pages, and the language-specific README and `CODE.md` files directly. On a checkout without symlink support, run the same commands from the repository root.

The Documentation workflow checks pull requests and publishes the site from `main`. The repository’s Pages deployment source must be **GitHub Actions**.

## License

ACES is distributed under the BSD 3-Clause license. See [LICENSE](LICENSE) for the full terms.
