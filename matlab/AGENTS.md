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
- Prefer base MATLAB; introduce toolbox dependencies only when justified and document them.
- Favor mathematical transparency. A reader familiar with the theory should be able to recognize the governing equations directly in the implementation.
- Prefer short, direct implementations of mathematical maps. Avoid unnecessary intermediate functions, wrappers, delegation, and indirection.
- Keep abstract subsystem interfaces minimal. Define only the properties and methods required for polymorphic evaluation and subsystem composition.
- Let concrete models implement their public mathematical methods directly. Avoid sealed evaluation wrappers and separate protected implementation methods unless specifically justified.
- Require explicit specification of model dimensions unless they follow unambiguously from supplied parameters.
- Avoid redundant properties, methods, and parameters. Derive quantities from existing information when practical.
- Use MATLAB's native language features and error handling wherever sufficient.
- Introduce additional complexity only when required by a concrete mathematical, numerical, or architectural need.
- When multiple implementations satisfy the requirements, prefer the one with fewer abstractions and less code, provided readability and correctness are preserved.

## Architecture

- Use a single top-level MATLAB namespace, `+aces`, under `src/`. Introduce shallow subsystem namespaces (e.g., `+rigidbody`, `+aero`, `+wind`, `+control`) as needed. Keep tests and examples outside the source namespace. Keep each `CODE.md` beside the subsystem it documents.
- Use value classes for parameterized mathematical models and model composition when appropriate. Use ordinary functions for mathematical utilities, subsystem interconnection, state assembly, numerical integration, and analysis. Do not create classes merely to group functions.
- Model objects describe equations and store parameters, not evolving simulation states. Keep continuous states in numeric column vectors managed by the solver; maintain explicit state indexing as the system grows.
- Keep dynamics and output evaluation independent of the numerical solver. Expose mathematical maps directly so they can also be used for trim, linearization, estimation, and control design.
- Preserve explicit subsystem dependencies and causality. Avoid hidden state, global variables, implicit updates, and unsupported algebraic loops. Use handle classes only when reference semantics are genuinely required.
- Keep uncertainty prescriptions, realized model parameters, and time-evolving stochastic forcing conceptually distinct. When stochastic functionality is needed, use explicit randomness and do not draw random samples inside drift or output evaluations. Do not add stochastic infrastructure to deterministic tasks unnecessarily.

## MATLAB and mathematical conventions

- Use idiomatic MATLAB: ordinary numeric arrays, function handles, value semantics, and return-value functions. Do not emulate Julia multiple dispatch, static array types, or in-place mutation APIs.
- Use PascalCase for class names and lowerCamelCase for functions and methods. Use the exact MATLAB identifiers from `../NOTATION.md` for mathematical arguments and results, including subscripts. Apply descriptive MATLAB naming to implementation details without a canonical identifier.
- Preserve units, reference frames, rotation conventions, state ordering, and sign conventions from the theory. Document input/output dimensions and conventions where they are not evident.
- Validate parameters and dimensions at appropriate boundaries. Keep frequently evaluated numerical functions free of unnecessary validation and side effects.
- Keep public interfaces small and explicit. Avoid duplicate implementations, unnecessary dependencies, premature optimization, and unrelated refactoring.

## User-Facing Model Interfaces

- Check the abstract method, concrete methods, function-handle adapter, and caller together. Preserve every mathematical input slot, including unused inputs represented by `~`. Keep the same argument names and meanings in help text, `CODE.md`, and examples.
- For example, the [wind maps](../docs/theory/wind.md#wind-model) take `(x_w, x_rb, t)`. The [rigid-body state](../NOTATION.md#rigid-body-dynamics) `x_rb` is an `n_rb`-by-1 numeric column. The struct returned by `stateView(x_rb)` is a derived value. Neither renaming the input to `bodyState` nor naming that struct `x_rb` satisfies the contract. If decoding requires attitude information unavailable to the map, report the missing dependency instead of guessing a state layout.
- Define subsystem interfaces around the mathematical contracts established by canonical ACES theory, not around particular modeling methodologies.
- Support user-defined mathematical models through function handles wherever appropriate. Users should not be required to define classes for ordinary aircraft-specific models.
- Use concrete adapter classes to expose user-supplied functions through the same internal interfaces as built-in subsystem models.
- Permit advanced users to implement custom model classes outside ACES without modifying the simulation assembly.
- Prefer composition over inheritance when combining independent mathematical models.
- Do not branch on concrete model types in simulation assembly when polymorphic evaluation is sufficient.
- Keep evolving simulation states external to model objects and require model evaluation to be free of hidden state updates and uncontrolled random sampling.
- Introduce abstract interfaces, adapters, and reusable concrete models only as required by implemented capabilities.

## Documentation

Use `../docs/design/` for shared architecture and modeling interfaces. The shared Zensical project publishes the MATLAB README and implementation reference. Follow the [shared build instructions](../README.md#documentation) after changes.

## Verification and task completion

- Keep tests concise and focused on mathematical correctness, physical invariants, dimensional consistency, and observable public behavior.
- Avoid redundant assertions, exhaustive defensive validation tests, and tests of internal implementation details.
- Prefer a small number of representative analytical cases that exercise the essential behavior of each model.
