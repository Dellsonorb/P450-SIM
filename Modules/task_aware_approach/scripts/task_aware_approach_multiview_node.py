#!/usr/bin/env python3
"""M5 Step 3 adapter using the real padded BUNKER self footprint.

The frozen M5 Step 2 node and :class:`AerialEvidenceEvaluator` remain
unchanged.  Multi-view coverage makes the stationary robot itself visible;
this adapter excludes exactly the same padded footprint already used by the
Ground path safety sweep, then leaves every non-self cell to the unchanged
aerial hard gate and scoring logic.
"""

import importlib.util
from pathlib import Path

import rospy


def _load_frozen_node_class():
    source = Path(__file__).resolve().with_name("task_aware_approach_node.py")
    spec = importlib.util.spec_from_file_location(
        "m5_step2_frozen_task_aware_approach_node", str(source)
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.TaskAwareApproachNode


class MultiViewTaskAwareApproachNode(_load_frozen_node_class()):
    """Change only the evaluator's known-self geometry input."""

    def _evaluate_aerial_path(self, path, brick_pose, expected_task_center,
                              wait_for_pair=False):
        snapshot = (self._wait_aerial_snapshot(expected_task_center)
                    if wait_for_pair else
                    self._fresh_aerial_snapshot(expected_task_center))
        transform = self._aerial_plan_transform(snapshot)
        return self.aerial_evaluator.evaluate(
            snapshot=snapshot,
            path=path,
            padded_footprint=self.footprint,
            planar_transform=transform,
            linear_step=self.target_sweep_linear_step,
            angular_step=self.target_sweep_angular_step,
            task_center_error=snapshot.task_center_error,
            transform_stamp_ns=snapshot.stamp_ns,
            target_pose=brick_pose,
            target_size=(self.brick_length, self.brick_width),
            self_footprint=self.footprint,
        )


if __name__ == "__main__":
    rospy.init_node("task_aware_approach")
    MultiViewTaskAwareApproachNode()
    rospy.spin()
