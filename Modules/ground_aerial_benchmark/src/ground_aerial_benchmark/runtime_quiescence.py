"""Exact registrations that must disappear between Ground runtime phases."""

import xml.etree.ElementTree as ET


SEARCH_RUNTIME_NODES = (
    "/spawn_bunker_aubo",
    "/controller_spawner",
    "/robot_state_publisher",
    "/move_group",
    "/brick_rgbd_perception",
    "/coarse_brick_pose_estimator",
    "/initial_discovery",
)

SEARCH_RUNTIME_SERVICES = (
    "/controller_manager/list_controllers",
    "/controller_manager/load_controller",
    "/controller_manager/switch_controller",
    "/controller_manager/unload_controller",
    "/d435_color/set_parameters",
    "/d435_depth/set_parameters",
)

SEARCH_CAMERA_NAMES = {
    "d435_color_controller": "m3_search_d435_color",
    "d435_depth_controller": "m3_search_d435_depth",
}


def disable_controlled_subtree_gravity(root, controlled_joint_names):
    """Disable gravity below selected joints in the search-only URDF.

    Gazebo can advance the model before ros_control has loaded its position
    controllers.  The stationary-search compatibility model therefore keeps
    the arm subtree at its declared spawn configuration during that short
    interval.  Joint dynamics and trajectory execution remain enabled.
    """
    links = {item.get("name") for item in root.findall("link")}
    joints = {item.get("name"): item for item in root.findall("joint")}
    children = {}
    for joint in joints.values():
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            continue
        children.setdefault(parent.get("link"), set()).add(child.get("link"))

    roots = []
    for name in controlled_joint_names:
        joint = joints.get(name)
        if joint is None:
            raise ValueError("controlled joint missing: {}".format(name))
        child = joint.find("child")
        if child is None or child.get("link") not in links:
            raise ValueError("controlled joint child missing: {}".format(name))
        roots.append(child.get("link"))

    disabled = set()
    pending = list(roots)
    while pending:
        link = pending.pop()
        if link in disabled:
            continue
        if link not in links:
            raise ValueError("descendant link missing: {}".format(link))
        disabled.add(link)
        pending.extend(children.get(link, ()))

    gazebo_by_reference = {
        item.get("reference"): item for item in root.findall("gazebo")
        if item.get("reference")
    }
    for link in sorted(disabled):
        gazebo = gazebo_by_reference.get(link)
        if gazebo is None:
            gazebo = ET.Element("gazebo", {"reference": link})
            root.append(gazebo)
        gravity = gazebo.find("gravity")
        if gravity is None:
            gravity = ET.SubElement(gazebo, "gravity")
        gravity.text = "false"
    return tuple(sorted(disabled))


def namespace_search_camera_plugins(root):
    """Isolate Gazebo's persistent dynamic-reconfigure service names.

    Gazebo 11 removes the sensor with its model but retains the camera
    plugin's dynamic-reconfigure registration until gzserver exits.  Only the
    private cameraName is changed; the frozen RGB-D topics and frames remain
    byte-for-byte identical for Ground Discovery.
    """
    found = set()
    for plugin in root.iter("plugin"):
        name = plugin.get("name")
        if name not in SEARCH_CAMERA_NAMES:
            continue
        camera_name = plugin.find("cameraName")
        if camera_name is None:
            raise ValueError("{} cameraName missing".format(name))
        camera_name.text = SEARCH_CAMERA_NAMES[name]
        found.add(name)
    missing = set(SEARCH_CAMERA_NAMES) - found
    if missing:
        raise ValueError("search camera plugins missing: {}".format(
            ",".join(sorted(missing))))
    return root


def remaining_search_runtime(model_present, nodes, services):
    """Return only stale registrations that collide with the next runtime."""
    remaining = []
    if model_present:
        remaining.append("model:bunker_aubo")
    node_set = set(nodes)
    service_set = set(services)
    remaining.extend("node:" + name for name in SEARCH_RUNTIME_NODES
                     if name in node_set)
    remaining.extend("service:" + name for name in SEARCH_RUNTIME_SERVICES
                     if name in service_set)
    return remaining
