# Paper experiment scenarios

- `pilot/` is the **development** split. It may be used for runner debugging
  and targeted validation, but never for the reported evaluation denominator.
- `formal/` is the **evaluation** split. After the scientific-freeze commit,
  these files are immutable and must not be used to tune M4, RBP, perception,
  or any Ground threshold.

Both splits contain one configuration for each canonical family (`O0T0`,
`O1T0`, `O0T1`, `O1T1`, `T2`). `O1T0` uses an elevated, lateral sightline
screen and no traversal-role geometry, so visual occlusion is not implemented
by blocking the direct BUNKER corridor. `O1T1` contains distinct sightline and
task-space objects. The `expected_scientific_property` field describes only
scene geometry; the schema rejects expected algorithm outcomes.

These files are configurations only. They have not been executed as paper
trials in this freeze task.
