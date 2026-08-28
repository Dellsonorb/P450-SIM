# Validation snapshot — 2026-08-28

Scientific candidate:

- commit: `6809c15e3919d1aa3acb6518ad61c49e4150435f`
- tree: `bde8996e938d93707da2b39c9655f8dd876f847b`
- candidate worktree: clean
- Ground and M1–M5 frozen-source audit: pass

Infrastructure qualification:

- runtime infrastructure tests: `123/123`
- frozen candidate tests reused from clean reproduction: `656/656`
- repaired evidence tests: `6/6`
- pipeline exit-status tests: `3/3`
- active runtime plugin contract: `22/22 REQUIRED`, missing `0`
- ELF/`ldd`/RPATH audit failures: `0`
- gate-held bootstrap sensor messages: `5/5`
- logical `gzserver`: `1`, duplicates `0`
- historical path hits: `0`
- runtime path-policy violations: `0`
- GT FORBIDDEN consumers: `0`
- RBP samples: `36`; frozen numerical hashes unchanged
- artifact lock: `76/76`
- teardown: owned processes `0`, occupied audited ports `0`
- paper smoke, Pilot, Formal matrix started by this repair: `false`

The sealed local readiness report is:

`/media/lu/P450_PAPER/P450-PAPER/workspaces/final-freeze-evidence/infrastructure-repair-6809c15-20260828/pre-smoke-readiness.json`

Its status is `READY_FOR_ONE_PAPER_SMOKE`. No paper-grade smoke was run in this
repair phase.

The previous failed trial remained immutable at digest:

`c9963c45fc001edca4feae03644ed961c2f40b10e3bd3fe385b31a545d67d085`

Runtime logs, shared objects, and machine-specific evidence remain on the SSD
and are intentionally not committed to source control.
