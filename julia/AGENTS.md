# ACES — Julia Implementation Instructions

These instructions apply to the Julia implementation under `julia/`. Follow the project-wide instructions in `../AGENTS.md` as well.

## Commands

Run from the `julia/` directory:

- Instantiate: `julia --project=. -e 'using Pkg; Pkg.instantiate()'`
- Run tests: `julia --project=. -e 'using Pkg; Pkg.test()'`
- Load package: `julia --project=. -e 'using ACES'`

Before finishing a code change, run the narrowest relevant tests and then the complete package test suite. Report any checks that could not be run.

## Theory and implementation documentation

- Read `../NOTATION.md`, the applicable shared theory in `../docs/theory/`, and any relevant simulation-assembly theory before modifying mathematical models, numerical implementations, state layouts, or subsystem interfaces.
- Read the nearest applicable `CODE.md` before modifying Julia source. These files are the canonical Julia implementation and API documentation; keep them beside their corresponding source files.
- Update affected `CODE.md` files in the same change as any observable changes to public types, functions, arguments, return values, state layouts, interface contracts, behavior, examples, or architectural relationships. Internal refactoring does not require a documentation edit if the documented behavior remains valid.
- Leave shared theory unchanged for implementation-only changes. For requested mathematical changes, update the applicable theory, affected Julia implementation, documentation, and tests together; follow the root instructions regarding effects on MATLAB and out-of-scope work.
- Treat inconsistencies among theory, notation, Julia code, `CODE.md`, and tests as blocking issues; report them rather than silently choosing one source.

## Julia architecture and conventions

- Keep `src/ACES.jl` limited to imports, includes, and exports.
- Keep reusable baseline models under `src/models/`, organized by subsystem. Keep system assembly separate from individual model definitions and numerical integration.
- Use Julia's multiple dispatch and concrete subtypes to implement subsystem interfaces. Preserve the distinction between exported API, public qualified evaluation hooks, and internal implementation details.
- Use the exact Julia identifiers from `../NOTATION.md` for mathematical arguments and results, including Unicode and subscripts. Check dispatch signatures and actual arguments passed by assembly and extension hooks. A vector view can preserve a specified state vector and its ordering. A decoded object with named fields changes what the caller must supply. Report such discrepancies under the project-wide mathematical interface rules.
- Preserve existing scalar-type genericity, state views, and in-place evaluation interfaces where applicable. Do not introduce unnecessary allocations or restrict numeric types without justification.
- Public types and functions require docstrings. Keep docstrings, `CODE.md`, and examples consistent with actual behavior.
- Retain SciML interoperability and existing problem/solver separation. Do not replace established numerical infrastructure solely to match MATLAB.
- Preserve read-only semantics for state views and model evaluation inputs; do not introduce hidden evolving model state or solver-call-dependent behavior.

## Documentation build and formatting

The shared Zensical project in `../docs/` publishes this implementation’s README and local `CODE.md` files. Follow the [shared build instructions](../README.md#documentation). Keep the API tables in sync with public names and Julia docstrings. The site build does not load Julia or check docstring coverage.

Follow the root Markdown conventions and the active documentation renderer's syntax. Preserve existing equation layout, keep short expressions on one physical line between display delimiters, and use semantic alignment rather than arbitrary line wrapping. Do not edit generated pages or commit build output. Build and check affected documentation before finishing; report unavailable tooling or unresolved errors.
