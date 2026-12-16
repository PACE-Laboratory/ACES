# ACES — MATLAB Implementation Instructions

These instructions apply to the MATLAB implementation under `matlab/`. Follow the project-wide instructions in `../AGENTS.md` as well.

## Purpose and sources of truth

Develop a MATLAB implementation of ACES (Aircraft Control and Estimation Simulator), preserving its mathematical foundations while adopting idiomatic MATLAB design. The Julia implementation is a reference, not a template for line-by-line translation.

Consult the following sources in order.

1. The shared `../NOTATION.md` and `../docs/theory/` files are authoritative for equations, definitions, assumptions, notation, frames, and subsystem interconnections.
2. The Julia source and tests in `../julia/` provide a reference for implementation details and numerical behavior.

Consult the relevant theory before implementing or changing mathematical behavior. If the theory and Julia implementation disagree, follow the theory and report the discrepancy. Do not silently resolve ambiguous or incomplete mathematical specifications. Keep shared theory and Julia unchanged for MATLAB-only work.

## Development philosophy

- Implement only what the current task requires. Prefer the simplest mathematically correct and useful implementation.
- Keep the eventual coupled aircraft model in mind, but do not implement future subsystems, interfaces, abstractions, or solver capabilities speculatively.
- Prefer one concrete implementation over a hierarchy when there is no present need for polymorphism. Introduce abstractions when they express a meaningful mathematical distinction or support actual interchangeable models.
- Preserve extensibility through clear interfaces and separation of concerns, not placeholder classes or generalized frameworks.
- Prefer base MATLAB; introduce toolbox dependencies only when justified and document them. Do not introduce Simulink as a core dependency.

## Architecture

- Use a single top-level MATLAB namespace, `+aces`, under `src/`. Introduce shallow subsystem namespaces (e.g., `+body`, `+aero`, `+wind`, `+control`) as needed. Keep tests and examples outside the source namespace. Keep each `CODE.md` beside the subsystem it documents.
- Use value classes for parameterized mathematical models and model composition when appropriate. Use ordinary functions for mathematical utilities, subsystem interconnection, state assembly, numerical integration, and analysis. Do not create classes merely to group functions.
- Model objects describe equations and store parameters, not evolving simulation states. Keep continuous states in numeric column vectors managed by the solver; maintain explicit state indexing as the system grows.
- Keep dynamics and output evaluation independent of the numerical solver. Expose mathematical maps directly so they can also be used for trim, linearization, estimation, and control design.
- Preserve explicit subsystem dependencies and causality. Avoid hidden state, global variables, implicit updates, and unsupported algebraic loops. Use handle classes only when reference semantics are genuinely required.
- Keep uncertainty prescriptions, realized model parameters, and time-evolving stochastic forcing conceptually distinct. When stochastic functionality is needed, use explicit randomness and do not draw random samples inside drift or output evaluations. Do not add stochastic infrastructure to deterministic tasks unnecessarily.

## MATLAB and mathematical conventions

- Use idiomatic MATLAB: ordinary numeric arrays, function handles, value semantics, and return-value functions. Do not emulate Julia multiple dispatch, static array types, or in-place mutation APIs.
- Use PascalCase for class names and lowerCamelCase for functions and methods. Use readable ASCII identifiers consistent with the theory; retain frame and coordinate subscripts where meaningful.
- Preserve units, reference frames, rotation conventions, state ordering, and sign conventions from the theory. Document input/output dimensions and conventions where they are not evident.
- Validate parameters and dimensions at appropriate boundaries. Keep frequently evaluated numerical functions free of unnecessary validation and side effects.
- Keep public interfaces small and explicit. Avoid duplicate implementations, unnecessary dependencies, premature optimization, and unrelated refactoring.

## Documentation

Use `../docs/design/` for shared architecture and modeling interfaces. The shared Zensical project publishes the MATLAB README and implementation reference. Follow the [shared build instructions](../README.md#documentation) after changes.

## Verification and task completion

- Add focused MATLAB tests for new or changed behavior. Prefer analytical checks, invariants, limiting cases, and comparisons with Julia reference outputs where applicable.
- Verify mathematical maps independently of full trajectories. For stochastic comparisons, use identical prescribed noise increments when appropriate, not merely identical seeds.
- Run relevant tests when MATLAB is available. Do not claim execution or validation that has not occurred.
- Keep documentation and examples consistent with implemented capabilities; do not describe planned capabilities as implemented.
- At task completion, summarize material changes, tests run, and unresolved assumptions, discrepancies, or blockers. Keep changes scoped to the requested task.
