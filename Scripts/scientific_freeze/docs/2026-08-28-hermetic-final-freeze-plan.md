# Hermetic Final Scientific Freeze Implementation Plan

1. Write failing unit tests for path allow-listing, contamination reporting,
   process-role matching, pre-t0 audit state transitions, atomic evidence,
   environment construction, and one-shot trial protection.
2. Implement the external pure validation library and runtime auditor under
   `workspaces/runtime-tools`, without touching the candidate checkout.
3. Implement and test the Python pre-execution interlock, logical-impostor
   fail-stop, exact target matching, two-phase identity audit, immutable release
   token, resume-side hash validation, and exact `sys.path` restoration.
4. Implement the `env -i` launcher and in-memory frozen-runner hooks that copy
   preflight/analysis evidence into the trial before master startup and supervise
   the runtime auditor.
5. Run all runtime-tools unit/fault-injection tests, candidate static contract
   tests needed to prove the hooks did not change sources, shell syntax checks,
   and a no-launch dry validation.
6. Build a new SSD Conda analysis prefix from exact known-good imported
   versions, create a hashed wheelhouse/lock, and validate imports, focused
   statistics/plot tests, and test-only PDF/PNG generation.
7. Produce a single eligibility report covering source/locks, GT/RBP, analysis,
   environment, disk, processes, ports, historical paths, and immutable prior
   evidence.  Stop with `BLOCKER` if any check fails.
8. Allocate one never-before-used trial ID and execute exactly one paper-grade
   task-aware clear-nominal-side-up smoke through the hermetic launcher.
9. Independently verify result/metrics/manifest/SHA256SUMS, paper grade,
   E2E/lift, audit ordering, provenance, SSD containment, teardown, port release,
   crash state, disk deltas, and candidate cleanliness.  Do not retry.
