# Example Lift Projects

These files are smoke-test fixtures for the current schema v1 two-leg solver.
Every `*.json` in this directory is expected to validate and analyze.

Run the example smoke test:

```sh
cargo test -p cli --test example_projects
```

Open any example in the planner:

```sh
cargo run -p planner -- examples/my-lift.json
```

`low-headroom-warning.json` intentionally analyzes with sling-angle warnings.
