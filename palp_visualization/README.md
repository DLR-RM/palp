# palp_visualization

> ⚠️ **Fair warning: this code is 💩 — deliberately.** It grew plot by plot in
> the spirit of plot-driven development and was never meant to live longer
> than the research project it supported. Expect duplication, dead ends and
> zero API stability. Read it as lab notes, not as a library.

Python plotting utilities for [`palp_trajectory_planning`](../palp_trajectory_planning/),
in the spirit of plot-driven development (see the
[repository README](../README.md) for the accompanying paper): instead of
asserting numeric expectations, the tests of this package render the planner's
recorded outputs into plots that a researcher checks visually.

## Content

- `src/palp_visualization/readers_writers/` — readers for the bagfiles
  (trajectories, explored candidates, feature maps, plans, tf) and `.pfm` cost
  maps written by the `palp_trajectory_planning` tests, plus the path
  conventions (`paths.py`).
- `src/palp_visualization/visualizers/` — matplotlib rendering of cost maps,
  plans, full body trajectories, robot footprint and pan/tilt state.
- `src/palp_visualization/helpers/` — small geometry/message helpers, including
  a Python counterpart of the C++ tf2 helper functions.
- `test/` — the `visualize_*_test.py` files, one per C++ test scenario.

## Running

The tests read from `palp_trajectory_planning/test/data/` (both packages live
in this repository, the tests use it as working directory) and save their
plots to `palp_trajectory_planning/test/data/output/visualization/`.

Because the input bagfiles are produced by the `palp_trajectory_planning`
tests, those must run first (running both packages in one `catkin test`
invocation executes their test stages in parallel):

```bash
catkin test palp_trajectory_planning
catkin test --no-deps palp_visualization
```

or with catkin_make:

```bash
catkin_make run_tests_palp_trajectory_planning
catkin_make run_tests_palp_visualization
```

This package is testing/analysis tooling, not a library to build against — its
API may change without notice.
