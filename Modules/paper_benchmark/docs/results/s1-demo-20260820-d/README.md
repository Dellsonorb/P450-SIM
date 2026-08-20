# S1 task-aware demo evidence

This directory is the bounded, human-readable evidence set for the single
paper-grade S1 demo. The tested publication source was commit
`de0ab0784597d122a4e32d8136584f678b024b47`; the authoritative frozen runtime
was commit `c4ad8f94349cd42c4bd3d7b4ea1151857b17b5f2`.

The directly readable files retain the canonical inputs, normalized metrics,
trial manifest, ROS graph, TF/parameter snapshots, M4/M5 audits, acceptance
record, and representative visual evidence. `full-trial.tar.zst` contains the
exact complete 33 MB trial directory, including PX4 state/logs, all ROS logs,
raw frozen-runner outputs, and the original `SHA256SUMS`.

Verify the retained evidence:

```bash
sha256sum -c RETAINED_SHA256SUMS
```

Verify every artifact from the original trial:

```bash
mkdir -p /tmp/s1-demo-verify
tar --zstd -xf full-trial.tar.zst -C /tmp/s1-demo-verify
cd /tmp/s1-demo-verify/s1-paper-benchmark-task-aware-20260820-d
sha256sum -c SHA256SUMS
```

The complete trial reports `lifecycle_terminal_state=COMPLETE`,
`execution_grade.paper_grade=true`, successful physical retrieval, and clean
process/port teardown.
