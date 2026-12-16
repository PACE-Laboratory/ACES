# ACES — Project Instructions

ACES (Aircraft Control and Estimation Simulator) is a common mathematical framework for aircraft flight dynamics, control, and estimation, with independent Julia and MATLAB implementations.

## Sources of truth

- The shared `NOTATION.md` and applicable files in `theory/` are the canonical sources for mathematical definitions, assumptions, equations, conventions, and invariants. Read them before changing a mathematical model, numerical implementation, state layout, or subsystem interface. Include the theory governing the coupled simulation when relevant.
- The Julia implementation and its tests are the secondary reference for existing behavior, particularly when implementing corresponding MATLAB functionality. They do not override the theory.
- Each implementation's `CODE.md` files document its own architecture, interfaces, and usage. Keep them synchronized with observable implementation changes. Do not treat language-specific implementation choices as shared mathematical requirements.
- Report inconsistencies among theory, notation, code, documentation, and tests rather than silently resolving them. Do not infer missing mathematical conventions from common aerospace practice.

## Repository boundaries

- `theory/`: shared, language-independent mathematical specification.
- `julia/`: Julia package, implementation documentation, tests, and examples.
- `matlab/`: MATLAB package, implementation, documentation, tests, and examples.
- `docs/`: shared documentation site and build tooling.
- `verification/`: shared mathematical verification cases, when available.

Follow the applicable nested `AGENTS.md` for language-specific development. Shared mathematical authority and repository-wide rules remain applicable. If inherited instructions refer to obsolete paths or conflict with the shared specification, report the inconsistency.

## Development principles

- Implement only the requested functionality. Prefer the simplest correct design; do not introduce speculative interfaces, abstractions, subsystems, or dependencies. Consider the eventual coupled simulation architecture without implementing it prematurely.
- Maintain independent, idiomatic implementations. Neither language should require the other at runtime. Do not require identical APIs, internal representations, numerical methods, or feature coverage solely for symmetry.
- Separate mathematical model definitions from subsystem interconnection and numerical integration. Keep evolving simulation state explicit and model evaluation independent of solver call history.
- Keep reusable baseline models in ACES. Aircraft-specific models, datasets, tuning, and plotting belong in downstream projects unless explicitly requested.
- Do not change shared mathematics or the other language implementation merely to complete a language-specific task. If a requested change affects the shared specification, identify its consequences for both implementations and obtain direction on any out-of-scope changes.

## Documentation

- Maintain one canonical theory and notation reference. Do not duplicate theory in language-specific documentation; link to the applicable shared source.
- Update affected implementation documentation in the same change as the code. Public interfaces, dimensions, conventions, assumptions, and examples must agree with the implementation and theory.
- Keep Markdown prose paragraphs on one physical line. Preserve mathematical notation and equation layout unless correctness requires a change. Use meaningful LaTeX alignment for multiline equations; do not add sentence punctuation to display equations.
- Follow the established shared documentation build and formatting conventions. Edit canonical sources, not generated pages or build output. Build and check affected documentation when tooling is available.

## Verification

- Derive expected behavior from the theory. Prefer analytical cases, physical invariants, limiting cases, and explicit numerical tolerances. Use Julia reference comparisons as additional evidence, not as proof of mathematical correctness.
- Use shared verification cases where applicable and native tests for language-specific behavior. Compare equivalent physical quantities, not necessarily identical internal state representations.
- For stochastic parity tests, supply common realized inputs or Brownian increments when appropriate; identical random seeds across languages do not imply identical random paths.
- Run the narrowest relevant tests, then the complete affected implementation test suite. For shared theory changes, assess both implementations and run applicable verification and documentation checks.
- Report tests or builds that could not be run, failures, unresolved inconsistencies, and material assumptions. Never claim verification that was not performed.
