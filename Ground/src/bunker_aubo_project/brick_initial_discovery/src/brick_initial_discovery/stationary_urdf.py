from __future__ import division


def normalize_ground_odom(root):
    joints = dict((joint.attrib.get('name'), joint)
                  for joint in root.findall('joint'))
    required = ('world_to_odom', 'odom_to_base')
    if not all(name in joints and joints[name].find('origin') is not None
               for name in required):
        raise ValueError('stationary URDF lacks world/odom/base fixed joints')
    joints['world_to_odom'].find('origin').attrib['xyz'] = '0 0 0'
    joints['odom_to_base'].find('origin').attrib['xyz'] = '0 0 0.36'
    return root
