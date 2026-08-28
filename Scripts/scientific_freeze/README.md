# Final scientific-freeze infrastructure

This directory contains the infrastructure-only repair used to qualify the
frozen paper candidate:

`6809c15e3919d1aa3acb6518ad61c49e4150435f`

It does not change M1/M2/M4/M5, Ground navigation, D435 refine, MoveIt/AG95,
RBP ranking, benchmark metrics, or canonical scenarios.

## Scope

- hermetic `env -i`-style runtime construction with SSD-local mutable state;
- process identity and logical `gzserver` wrapper/payload auditing;
- runtime Gazebo/PX4/Livox plugin-contract derivation and clean-build records;
- ELF, `ldd`, RPATH/RUNPATH, and historical-path auditing;
- a mission-gate-held bootstrap that samples infrastructure without releasing
  `t0`, arming P450, navigating BUNKER, refining, picking, or lifting;
- fail-closed pre-smoke readiness aggregation;
- producer/`tee`, symlink, and frozen-adapter evidence contracts.

The local scientific root used for the recorded validation was
`/media/lu/P450_PAPER/P450-PAPER`. Runtime commands accept explicit paths, but
the frozen validation tests intentionally retain this root as part of the
audited deployment contract.

## Tests

From this directory:

```bash
PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m unittest \
  discover -s tests -p 'test_*.py' -v

PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m unittest \
  discover -s evidence/tests -p 'test_postflight_verifier_v2.py' -v

/bin/bash evidence/tests/test_pipeline_status.bash
```

`run_infrastructure_bootstrap.py` is deliberately gate-held. It has no mission
release operation. The separate paper-smoke wrapper is included only to lock
producer exit-status and artifact-verification semantics; it was not invoked
during this infrastructure-repair phase.

See [VALIDATION.md](VALIDATION.md) for the sealed validation summary and
`docs/` for the design and implementation plans.
