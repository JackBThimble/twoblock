
# ADR 0001: Keep the engineering kernel independent of the renderer

- Status: Accepted
- Date: 2026-07-12

## Context

The application needs rich 3D interaction while producing reproducible crane
and rigging calculations. Bevy uses `f32` transforms and mutable ECS state,
which is appropriate for rendering but not authoritative engineering geometry.

## Decision

All authoritative geometry and mechanics live in pure Rust crates using `f64`.
Bevy receives immutable analysis snapshots through `lift-render`. No engineering
crate may depend on Bevy.

## Consequences

- headless solver tests are straightforward;
- rendering changes cannot change calculation results;
- future server, mobile, CLI, and report adapters can reuse the same kernel;
- an explicit conversion boundary is required between `f64` engineering space
  and `f32` rendering space.
