from __future__ import division

import json


def set_configuration_command(timeout, model_name, description_parameter,
                              joint_names, positions):
    request = {
        'model_name': str(model_name),
        'urdf_param_name': str(description_parameter),
        'joint_names': [str(name) for name in joint_names],
        'joint_positions': [float(value) for value in positions],
    }
    return [
        'timeout', '--signal=TERM', '--kill-after=1s',
        '{:.3f}s'.format(max(0.1, float(timeout))),
        'rosservice', 'call', '/gazebo/set_model_configuration',
        json.dumps(request, separators=(',', ':')),
    ]
