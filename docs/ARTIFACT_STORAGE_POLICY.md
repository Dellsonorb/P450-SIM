# Artifact Storage Policy

This policy keeps a paper experiment auditable without turning the Git
repository into a raw-data archive.

## Retained in Git

- scenario and baseline YAML;
- compact `summary.json`, `metrics.json` and comparison CSV/Markdown;
- manifest, provenance record and SHA-256 checksum list;
- parameter snapshots needed to interpret a result;
- a small number of representative Gazebo/RViz figures.

Existing historical acceptance evidence is retained unchanged even when it is
larger than this target policy.

## Stored outside Git

- rosbags and database recordings;
- full-trial `.tar.zst` archives;
- complete ROS logs, raw topic dumps and high-rate TF captures;
- all-frame images and per-trial screenshots from a large matrix;
- transient build, devel, install and Docker data.

Use the runner's `--artifact-root` option with a relative `--trial-dir`:

```bash
python3 Modules/paper_benchmark/scripts/run_benchmark.py \
  --scenario Modules/paper_benchmark/config/demo_scenario.yaml \
  --baselines Modules/paper_benchmark/config/baseline.yaml \
  --artifact-root /data/p450-paper-artifacts \
  --trial-dir task-aware/seed-001 --mode benchmark
```

The containment check rejects absolute trial paths and `..` escapes when an
artifact root is used. The normal manifest and `SHA256SUMS` still seal the
external trial directory.

For a formal paper release, publish immutable large archives as GitHub Release
assets or in Zenodo, record the archive SHA-256 and persistent identifier in a
small Git manifest, and never replace an archive in place. This repository does
not perform or authorize that remote upload.
