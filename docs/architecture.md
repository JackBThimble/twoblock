
# Architecture

## Bounded contexts

### `lift-units`
Owns dimensional quantities and SI conversion helpers.

### `lift-model`
Owns serializable engineering inputs: loads, lift points, hooks, and lift plans.
The structs are intentionally data-driven rather than trait-heavy.

### `lift-geometry`
Owns geometry derived from model inputs. It may depend on `nalgebra`, but never
on Bevy or a game-physics engine.

### `lift-statics`
Owns equilibrium equations and numerical solution. Solver internals use SI
`f64` matrices; public results use typed units.

### `lift-analysis`
Owns acceptance criteria, warning generation, and the stable result envelope
consumed by UI, reports, storage, and future APIs.

### `lift-render`
Adapts domain coordinates into camera-relative Bevy `f32` coordinates. This
crate cannot be imported by any engineering crate.

### `lift-cli`
Headless composition root for smoke tests, automation, and future batch analysis.

### `lift-planner`
Bevy composition root. It selects plugins and adapters but contains no engineering
math.

## Coordinate convention

The engineering world is right-handed:

- +X: site east / model right;
- +Y: elevation / up;
- +Z: site north / model back;
- gravity: `(0, -g, 0)`.

All persisted coordinates are meters in engineering-space `f64` values.
Rendering converts them to local `f32` values only at the adapter boundary.

## Numerical policy

Every static solution must report separate residuals for force and moment.
They cannot be combined directly because they have different dimensions.
Acceptance uses normalized ratios:

- force residual / load weight;
- moment residual / (load weight × characteristic length).

## Dependency direction

Dependencies point inward toward domain and mathematics. Circular dependencies
are not permitted.
