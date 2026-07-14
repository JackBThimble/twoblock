
# Roadmap

## Milestone 1 — current scaffold

- typed SI quantities;
- serializable rigid-load model;
- two-leg bridle equilibrium;
- explicit residuals and warnings;
- headless JSON CLI;
- Bevy desktop visualization;
- CI for formatting, checking, tests, and Clippy.

## Milestone 2 — practical rigging kernel

- three-point determinate lifts;
- tension-only active-set handling;
- sling-angle and capacity checks;
- spreader-beam force transfer;
- shackles and hardware deductions;
- project persistence with versioned schemas.

## Milestone 3 — indeterminate systems

- stiffness-compatible four-plus-point lifting;
- sling-length tolerances and initial slack;
- constrained optimization with Clarabel;
- sensitivity and uncertainty studies;
- infeasibility certificates.

## Milestone 4 — crane mechanics

- exact crane configuration model;
- manufacturer chart ingestion and revision tracking;
- radius, reeving, line-pull, and deduction checks;
- crawler/outrigger reactions;
- mat and ground-bearing reactions;
- tandem and three-crane load sharing.

## Milestone 5 — lift path and collision

- parameterized hoist, boom, luff, swing, telescope, and crawl operations;
- adaptive pose sampling around governing events;
- `parry3d-f64` collision and closest-point queries;
- floating-origin site rendering;
- automatic governing-pose detection.

## Milestone 6 — mobile and production hardening

- Android shell and touch controls;
- iOS shell and touch controls;
- offline SQLite projects;
- Supabase/R2 synchronization adapters;
- signed calculation records and audit history;
- report generation and independent verification suite.
