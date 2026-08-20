# Rear-goal Heading Gate Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Preserve BUNKER reverse capability while forcing a deterministic initial in-place turn for goals farther than 0.5 m and more than 100 degrees behind the current heading.

**Architecture:** Keep ROS Melodic `move_base` and `DWAPlannerROS` unchanged as planners. Remap DWA velocity output to `/navigation/raw_cmd_vel`, then place a required ROS node in front of `/cmd_vel`; a pure-Python state machine either passes DWA through unchanged or temporarily emits zero-linear shortest-direction rotation until bearing is below 30 degrees.

**Tech Stack:** Ubuntu 18.04 container, ROS Melodic, `move_base`, `dwa_local_planner`, `rospy`, `tf`, Gazebo 9, Python 2/3-compatible unit tests.

---

## File structure

- Create `src/bunker_aubo_project/bunker_navigation/src/bunker_navigation/heading_gate.py`: pure state machine and angle/threshold calculations.
- Create `src/bunker_aubo_project/bunker_navigation/scripts/heading_gate_node.py`: ROS topic/TF adapter and watchdog publisher.
- Create `src/bunker_aubo_project/bunker_navigation/test/test_heading_gate.py`: pure behaviour tests.
- Modify `src/bunker_aubo_project/bunker_navigation/launch/navigation_demo.launch`: raw command remap, required gate node, configurable parameters.
- Modify `src/bunker_aubo_project/bunker_navigation/CMakeLists.txt`: install the node and run its tests.
- Modify `src/bunker_aubo_project/bunker_navigation/package.xml`: declare `std_msgs` dependency.
- Modify `src/bunker_aubo_project/bunker_navigation/test/test_configuration.py`: assert command ownership, reverse preservation, and required lifecycle.
- Modify `src/bunker_aubo_project/bunker_navigation/config/navigation_scenarios.yaml`: add distant and nearby rear goals.
- Modify `src/bunker_aubo_project/bunker_navigation/launch/navigation_trial.launch`: pass expected gate behaviour to the monitor.
- Modify `src/bunker_aubo_project/bunker_navigation/scripts/navigation_trial_monitor.py`: record gate transitions and command evidence.
- Modify `src/bunker_aubo_project/bunker_navigation/scripts/run_navigation_matrix.py`: pass scenario expectations and require the expanded matrix.

### Task 1: Pure heading-gate state machine

**Files:**
- Create: `src/bunker_aubo_project/bunker_navigation/test/test_heading_gate.py`
- Create: `src/bunker_aubo_project/bunker_navigation/src/bunker_navigation/heading_gate.py`
- Modify: `src/bunker_aubo_project/bunker_navigation/CMakeLists.txt`

- [ ] **Step 1: Write failing threshold, direction, release, bypass, timeout, and watchdog tests**

```python
#!/usr/bin/env python
from __future__ import division
import math
import unittest

from bunker_navigation.heading_gate import HeadingGate


class HeadingGateTest(unittest.TestCase):
    def gate(self):
        return HeadingGate(math.radians(100), math.radians(30), 0.5,
                           1.5, 0.25, 0.8, 15.0, 0.5)

    def test_distant_rear_goal_aligns_in_shortest_direction(self):
        gate = self.gate()
        gate.set_goal((-1.0, 0.2), (0.0, 0.0, 0.0), 1.0)
        command = gate.command((0.0, 0.0, 0.0), (-0.2, 0.1), 1.1, 1.1)
        self.assertEqual(gate.state, HeadingGate.ALIGNING)
        self.assertEqual(command[0], 0.0)
        self.assertGreater(command[1], 0.0)
        self.assertLessEqual(command[1], 0.8)

    def test_release_below_30_degrees_passes_raw_reverse(self):
        gate = self.gate()
        gate.set_goal((-1.0, 0.2), (0.0, 0.0, 0.0), 1.0)
        command = gate.command((0.0, 0.0, math.radians(160)),
                               (-0.2, -0.1), 2.0, 2.0)
        self.assertEqual(gate.state, HeadingGate.PASS_THROUGH)
        self.assertEqual(command, (-0.2, -0.1))

    def test_near_rear_goal_bypasses_and_retains_reverse(self):
        gate = self.gate()
        gate.set_goal((-0.4, 0.0), (0.0, 0.0, 0.0), 1.0)
        self.assertEqual(gate.state, HeadingGate.PASS_THROUGH)
        self.assertEqual(gate.command((0.0, 0.0, 0.0), (-0.15, 0.2),
                                      1.1, 1.1), (-0.15, 0.2))

    def test_stale_raw_command_and_timeout_stop(self):
        gate = self.gate()
        gate.set_goal((-1.0, 0.0), (0.0, 0.0, 0.0), 1.0)
        self.assertEqual(gate.command((0.0, 0.0, 0.0), (-0.2, 0.0),
                                      2.0, 1.0), (0.0, 0.0))
        self.assertEqual(gate.command((0.0, 0.0, 0.0), (-0.2, 0.0),
                                      16.1, 16.1), (0.0, 0.0))
        self.assertEqual(gate.state, HeadingGate.FAILED)

    def test_clear_returns_idle_zero(self):
        gate = self.gate()
        gate.set_goal((-1.0, 0.0), (0.0, 0.0, 0.0), 1.0)
        gate.clear()
        self.assertEqual(gate.state, HeadingGate.IDLE)
        self.assertEqual(gate.command((0, 0, 0), (0.2, 0), 1.1, 1.1),
                         (0.0, 0.0))


if __name__ == '__main__':
    unittest.main()
```

- [ ] **Step 2: Register and run the test to prove RED**

Add beneath the existing nosetests in `CMakeLists.txt`:

```cmake
catkin_add_nosetests(test/test_heading_gate.py)
```

Run:

```bash
docker run --rm -v /home/lu/bunker_aubo_ws:/ws -w /ws bunker-aubo:melodic bash -lc \
  'source /opt/ros/melodic/setup.bash; source /ws/vendor_ws/devel/setup.bash; \
   source /ws/devel/setup.bash; python -m unittest \
   src/bunker_aubo_project/bunker_navigation/test/test_heading_gate.py'
```

Expected: import failure for `bunker_navigation.heading_gate`.

- [ ] **Step 3: Implement the minimal pure state machine**

```python
"""Pure initial-heading gate; no ROS imports."""
from __future__ import division
import math


def normalize_angle(value):
    return (float(value) + math.pi) % (2.0 * math.pi) - math.pi


class HeadingGate(object):
    IDLE = 'IDLE'
    ALIGNING = 'ALIGNING'
    PASS_THROUGH = 'PASS_THROUGH'
    FAILED = 'FAILED'

    def __init__(self, entry_bearing, release_bearing, minimum_distance,
                 angular_gain, minimum_angular_speed, maximum_angular_speed,
                 alignment_timeout, command_watchdog):
        self.entry_bearing = float(entry_bearing)
        self.release_bearing = float(release_bearing)
        self.minimum_distance = float(minimum_distance)
        self.angular_gain = float(angular_gain)
        self.minimum_angular_speed = float(minimum_angular_speed)
        self.maximum_angular_speed = float(maximum_angular_speed)
        self.alignment_timeout = float(alignment_timeout)
        self.command_watchdog = float(command_watchdog)
        if not 0.0 < self.release_bearing < self.entry_bearing <= math.pi:
            raise ValueError('bearing thresholds must satisfy 0 < release < entry <= pi')
        self.clear()

    def _geometry(self, goal, robot):
        dx = goal[0] - robot[0]
        dy = goal[1] - robot[1]
        return math.hypot(dx, dy), normalize_angle(math.atan2(dy, dx) - robot[2])

    def set_goal(self, goal_xy, robot_pose, now):
        self.goal = (float(goal_xy[0]), float(goal_xy[1]))
        self.started = float(now)
        distance, bearing = self._geometry(self.goal, robot_pose)
        self.state = (self.ALIGNING if distance > self.minimum_distance and
                      abs(bearing) > self.entry_bearing else self.PASS_THROUGH)

    def clear(self):
        self.goal = None
        self.started = None
        self.state = self.IDLE

    def fail(self):
        self.state = self.FAILED

    def command(self, robot_pose, raw_command, now, raw_stamp):
        if self.state in (self.IDLE, self.FAILED):
            return (0.0, 0.0)
        if float(now) - float(raw_stamp) > self.command_watchdog:
            return (0.0, 0.0)
        if self.state == self.ALIGNING:
            if float(now) - self.started > self.alignment_timeout:
                self.fail()
                return (0.0, 0.0)
            unused_distance, bearing = self._geometry(self.goal, robot_pose)
            if abs(bearing) < self.release_bearing:
                self.state = self.PASS_THROUGH
                return raw_command
            speed = min(self.maximum_angular_speed,
                        max(self.minimum_angular_speed,
                            self.angular_gain * abs(bearing)))
            return (0.0, math.copysign(speed, bearing))
        return raw_command
```

- [ ] **Step 4: Run tests to prove GREEN**

Run the Step 2 command. Expected: `Ran 5 tests ... OK`.

- [ ] **Step 5: Commit the pure component**

```bash
git add src/bunker_aubo_project/bunker_navigation/{CMakeLists.txt,src/bunker_navigation/heading_gate.py,test/test_heading_gate.py}
git commit -m 'feat: add rear-goal heading gate state machine'
```

### Task 2: ROS adapter and navigation command wiring

**Files:**
- Create: `src/bunker_aubo_project/bunker_navigation/scripts/heading_gate_node.py`
- Modify: `src/bunker_aubo_project/bunker_navigation/launch/navigation_demo.launch`
- Modify: `src/bunker_aubo_project/bunker_navigation/CMakeLists.txt`
- Modify: `src/bunker_aubo_project/bunker_navigation/package.xml`
- Modify: `src/bunker_aubo_project/bunker_navigation/test/test_configuration.py`

- [ ] **Step 1: Write failing launch/dependency tests**

Add to `test_configuration.py`:

```python
def test_heading_gate_owns_cmd_vel_and_preserves_reverse(self):
    root = ET.fromstring(self.read('launch/navigation_demo.launch'))
    move_base = root.find(".//node[@type='move_base']")
    remaps = move_base.findall("remap[@from='cmd_vel']")
    self.assertEqual([item.attrib['to'] for item in remaps],
                     ['/navigation/raw_cmd_vel'])
    gate = root.find(".//node[@type='heading_gate_node.py']")
    self.assertIsNotNone(gate)
    self.assertEqual(gate.attrib.get('required'), 'true')
    with open(os.path.join(PACKAGE, 'config', 'local_planner.yaml')) as stream:
        local = yaml.safe_load(stream)['DWAPlannerROS']
    self.assertLess(local['min_vel_x'], 0.0)

def test_heading_gate_runtime_dependencies_are_declared(self):
    package = ET.parse(os.path.join(PACKAGE, 'package.xml')).getroot()
    exec_dependencies = [item.text for item in package.findall('exec_depend')]
    self.assertIn('std_msgs', exec_dependencies)
    cmake = self.read('CMakeLists.txt')
    self.assertIn('scripts/heading_gate_node.py', cmake)
```

- [ ] **Step 2: Run configuration tests to prove RED**

Run:

```bash
python -m unittest src/bunker_aubo_project/bunker_navigation/test/test_configuration.py
```

Expected: missing remap/node/dependency failures.

- [ ] **Step 3: Create the ROS adapter**

Create `scripts/heading_gate_node.py` with a locked `HeadingGateNode` that:

```python
#!/usr/bin/env python
from __future__ import division
import math
import threading

import rospy
import tf
from actionlib_msgs.msg import GoalID
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from bunker_navigation.heading_gate import HeadingGate


class HeadingGateNode(object):
    def __init__(self):
        degree = math.pi / 180.0
        self.gate = HeadingGate(
            rospy.get_param('~entry_bearing_deg', 100.0) * degree,
            rospy.get_param('~release_bearing_deg', 30.0) * degree,
            rospy.get_param('~minimum_distance', 0.5),
            rospy.get_param('~angular_gain', 1.5),
            rospy.get_param('~minimum_angular_speed', 0.25),
            rospy.get_param('~maximum_angular_speed', 0.8),
            rospy.get_param('~alignment_timeout', 15.0),
            rospy.get_param('~command_watchdog', 0.5))
        self.lock = threading.RLock()
        self.listener = tf.TransformListener()
        self.robot_pose = None
        self.raw_command = (0.0, 0.0)
        self.raw_stamp = float('-inf')
        self.publisher = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        self.state_publisher = rospy.Publisher('~state', String, queue_size=1,
                                               latch=True)
        rospy.Subscriber('/odom', Odometry, self.odom_callback, queue_size=1)
        rospy.Subscriber('/navigation/raw_cmd_vel', Twist,
                         self.raw_callback, queue_size=1)
        rospy.Subscriber('/move_base/current_goal', PoseStamped,
                         self.goal_callback, queue_size=1)
        rospy.Subscriber('/move_base/cancel', GoalID,
                         self.cancel_callback, queue_size=1)
        rospy.Timer(rospy.Duration(0.05), self.tick)

    @staticmethod
    def yaw(orientation):
        return tf.transformations.euler_from_quaternion(
            (orientation.x, orientation.y, orientation.z, orientation.w))[2]

    def odom_callback(self, message):
        with self.lock:
            pose = message.pose.pose
            self.robot_pose = (pose.position.x, pose.position.y,
                               self.yaw(pose.orientation))

    def raw_callback(self, message):
        with self.lock:
            self.raw_command = (message.linear.x, message.angular.z)
            self.raw_stamp = rospy.Time.now().to_sec()

    def goal_callback(self, message):
        try:
            goal = self.listener.transformPose('odom', message)
            with self.lock:
                if self.robot_pose is None:
                    self.gate.fail()
                else:
                    self.gate.set_goal((goal.pose.position.x,
                                        goal.pose.position.y),
                                       self.robot_pose,
                                       rospy.Time.now().to_sec())
        except (tf.LookupException, tf.ConnectivityException,
                tf.ExtrapolationException):
            with self.lock:
                self.gate.fail()

    def cancel_callback(self, unused_message):
        with self.lock:
            self.gate.clear()

    def tick(self, unused_event):
        output = Twist()
        with self.lock:
            if self.robot_pose is not None:
                linear, angular = self.gate.command(
                    self.robot_pose, self.raw_command,
                    rospy.Time.now().to_sec(), self.raw_stamp)
                output.linear.x = linear
                output.angular.z = angular
            state = self.gate.state
        self.publisher.publish(output)
        self.state_publisher.publish(String(data=state))


if __name__ == '__main__':
    rospy.init_node('heading_gate')
    HeadingGateNode()
    rospy.spin()
```

- [ ] **Step 4: Wire the node and dependencies**

Inside the `move_base` node in `navigation_demo.launch`, add:

```xml
<remap from="cmd_vel" to="/navigation/raw_cmd_vel"/>
```

Before `move_base`, add:

```xml
<node name="heading_gate" pkg="bunker_navigation" type="heading_gate_node.py"
      required="true" output="screen">
  <param name="entry_bearing_deg" value="100.0"/>
  <param name="release_bearing_deg" value="30.0"/>
  <param name="minimum_distance" value="0.5"/>
  <param name="angular_gain" value="1.5"/>
  <param name="minimum_angular_speed" value="0.25"/>
  <param name="maximum_angular_speed" value="0.8"/>
  <param name="alignment_timeout" value="15.0"/>
  <param name="command_watchdog" value="0.5"/>
</node>
```

Add `scripts/heading_gate_node.py` to `catkin_install_python`, add `std_msgs` to
`find_package(catkin REQUIRED COMPONENTS ...)`, and add matching
`build_depend`/`exec_depend` entries in `package.xml`.

- [ ] **Step 5: Build and run all unit/configuration tests**

```bash
docker run --rm -v /home/lu/bunker_aubo_ws:/ws -w /ws bunker-aubo:melodic bash -lc \
  'source /opt/ros/melodic/setup.bash; ./scripts/build_workspace.sh; \
   source /ws/vendor_ws/devel/setup.bash; source /ws/devel/setup.bash; \
   python -m unittest discover -s \
   src/bunker_aubo_project/bunker_navigation/test -p "test_*.py"'
```

Expected: build exit 0 and all tests `OK`.

- [ ] **Step 6: Commit ROS wiring**

```bash
git add src/bunker_aubo_project/bunker_navigation/{CMakeLists.txt,package.xml,launch/navigation_demo.launch,scripts/heading_gate_node.py,test/test_configuration.py}
git commit -m 'feat: gate distant rear navigation goals with initial turn'
```

### Task 3: Auditable rear-goal Gazebo validation

**Files:**
- Modify: `src/bunker_aubo_project/bunker_navigation/config/navigation_scenarios.yaml`
- Modify: `src/bunker_aubo_project/bunker_navigation/launch/navigation_trial.launch`
- Modify: `src/bunker_aubo_project/bunker_navigation/scripts/navigation_trial_monitor.py`
- Modify: `src/bunker_aubo_project/bunker_navigation/scripts/run_navigation_matrix.py`
- Modify: `src/bunker_aubo_project/bunker_navigation/test/test_configuration.py`

- [ ] **Step 1: Write failing matrix coverage assertions**

Extend `test_matrix_has_multiple_unique_approach_poses`:

```python
self.assertGreaterEqual(len(scenarios), 14)
self.assertGreaterEqual(sum(bool(item.get('expect_heading_gate'))
                            for item in scenarios), 3)
self.assertTrue(any(item.get('id') == 'near_rear_reverse_allowed' and
                    not item.get('expect_heading_gate')
                    for item in scenarios))
```

Change the runner assertion to `MINIMUM_TRIALS = 14` and update the existing
configuration test to expect that exact text.

- [ ] **Step 2: Run configuration tests to prove RED**

Run the configuration-test command from Task 2 Step 2. Expected: scenario
count/coverage and runner minimum failures.

- [ ] **Step 3: Add rear scenarios with explicit expectations**

Append to `navigation_scenarios.yaml`:

```yaml
  - {id: rear_left_gate, x: -1.00, y: 0.25, yaw: 2.896614, expect_heading_gate: true}
  - {id: rear_right_gate, x: -1.00, y: -0.25, yaw: -2.896614, expect_heading_gate: true}
  - {id: rear_straight_gate, x: -1.10, y: 0.00, yaw: 3.141593, expect_heading_gate: true}
  - {id: near_rear_reverse_allowed, x: -0.40, y: 0.00, yaw: 3.141593, expect_heading_gate: false}
```

- [ ] **Step 4: Capture gate evidence in each trial**

Add an `expect_heading_gate` launch argument/monitor parameter. In
`navigation_trial_monitor.py`, subscribe to `/heading_gate/state` and
`/cmd_vel`, append timestamped samples after `send_goal`, and store:

```python
'heading_gate_expected': self.expect_heading_gate,
'heading_gate_seen': 'ALIGNING' in self.gate_states,
'alignment_max_linear': max([abs(item['linear']) for item in
                             self.command_samples
                             if item['state'] == 'ALIGNING'] or [0.0]),
'alignment_first_angular': next((item['angular'] for item in
                                 self.command_samples
                                 if item['state'] == 'ALIGNING'), 0.0),
'gate_state_sequence': self.gate_states,
```

For expected-gate trials, set `success=false` and
`failure_type='heading_gate_not_observed'` unless `ALIGNING` was seen and
`alignment_max_linear <= 1e-6`. Pass `expect_heading_gate` from each YAML item
through `run_navigation_matrix.py`, and set `MINIMUM_TRIALS = 14`.

- [ ] **Step 5: Run unit/configuration tests to prove GREEN**

Run the Task 2 Step 5 command. Expected: build exit 0 and all tests `OK`.

- [ ] **Step 6: Run the complete isolated Gazebo matrix**

```bash
cd /home/lu/bunker_aubo_ws
python3 src/bunker_aubo_project/bunker_navigation/scripts/run_navigation_matrix.py \
  --timeout 100 \
  --output-dir docs/results/bunker_navigation/rear_goal_heading_gate
```

Expected: 14/14 navigation successes; all three distant rear cases show
`heading_gate_seen=true` and zero alignment linear speed; the nearby rear case
shows `heading_gate_seen=false`; every trial has zero stopped speed and
preserved upper-body TF.

- [ ] **Step 7: Commit validation changes and evidence**

```bash
git add src/bunker_aubo_project/bunker_navigation/{config/navigation_scenarios.yaml,launch/navigation_trial.launch,scripts/navigation_trial_monitor.py,scripts/run_navigation_matrix.py,test/test_configuration.py} docs/results/bunker_navigation/rear_goal_heading_gate
git commit -m 'test: validate rear-goal initial heading alignment'
```

### Task 4: Interactive 2D Nav Goal demonstration and final verification

**Files:**
- Generate: `docs/results/bunker_navigation/rear_goal_heading_gate/`

- [ ] **Step 1: Launch a clean GUI demo**

```bash
docker run -d --rm --name bunker_nav_demo --gpus all \
  -e DISPLAY=:0 -e QT_X11_NO_MITSHM=1 -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e DBUS_FATAL_WARNINGS=0 -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v /home/lu/bunker_aubo_ws:/ws -w /ws bunker-aubo:melodic bash -lc \
  'source /opt/ros/melodic/setup.bash; source /ws/vendor_ws/devel/setup.bash; \
   source /ws/devel/setup.bash; roslaunch bunker_navigation \
   navigation_demo.launch gui:=true rviz:=true'
```

- [ ] **Step 2: Send one distant rear-left 2D goal and inspect the command trace**

Publish `(-1.0, 0.25, 166 degrees)` on `/move_base_simple/goal`, record
`/heading_gate/state`, `/navigation/raw_cmd_vel`, and `/cmd_vel`, and verify the
filtered trace first contains `linear.x=0` with positive angular velocity,
then transitions to `PASS_THROUGH` before forward translation.

- [ ] **Step 3: Verify the physical assembly after motion**

Query Gazebo `base_link`, `wrist_3_link`, and both outer knuckles before/after.
Require roll/pitch below `1e-9 rad`, relative transform drift below `1e-9`, and
terminal linear/angular speeds below `1e-9`.

- [ ] **Step 4: Run final build/tests and check repository state**

```bash
docker exec bunker_nav_demo bash -lc \
  'source /opt/ros/melodic/setup.bash; source /ws/vendor_ws/devel/setup.bash; \
   source /ws/devel/setup.bash; cd /ws; python -m unittest discover \
   -s src/bunker_aubo_project/bunker_navigation/test -p "test_*.py"; \
   cmake --build /ws/build --target bunker_planar_drive_plugin -- -j4'
git diff --check
git status --short
```

Expected: tests `OK`, plugin build 100%, no whitespace errors, and only
intentional evidence changes remain before the final commit.
