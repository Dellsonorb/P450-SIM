# P450-SIM Publication Plan

1. Clone the empty GitHub repository through the authenticated SSH identity.
2. Add publication-contract tests before copying sources and confirm they fail
   against the empty repository.
3. Export only tracked files from P450 commit `c4ad8f94`, excluding the unused
   AirSim prebuilt tree.
4. Export Ground commit `e3db0f95` below `Ground/` without nested Git metadata.
5. Add the project README, architecture, provenance, dependency lock, and
   reproducibility instructions.
6. Run layout, secret, size, syntax, and lightweight source tests.
7. Review the exact staged path set, commit to `main`, push over SSH, and verify
   the remote branch and commit.
