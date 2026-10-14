"""Validated configuration shared by ROS and offline replay."""
import math
from copy import deepcopy

DEFAULTS = dict(
    map_frame='world', base_frame='rexrov2/base_link', sensor_frame='blueview_p900_link',
    declared_frame='blueview_p900_forward_sonar_optical_link',
    profile='nps-ray-range-major-uint8-v1', odom_twist_frame='world',
    odom_topic='/rexrov2/pose_gt', sonar_topic='/rexrov2/blueview_p900/sonar_image_raw',
    cmd_topic='/rexrov2/cmd_vel', max_odom_age=0.2, max_sonar_age=0.3,
    max_cross_source_skew=0.2, decision_period=0.1, clock_stall_wall=2.0,
    queue_capacity=128, writer_capacity=32, max_direction_blocks=512,
    max_beams=512, max_ranges=4096, motion_allowed=False,
    physical_status='UNMEASURED', map_space_id='enu-initial-v1')


def validate_config(values):
    if set(values)-set(DEFAULTS):
        raise ValueError('UNKNOWN_PARAMETERS: '+str(sorted(set(values)-set(DEFAULTS))))
    result = deepcopy(DEFAULTS)
    result.update(values)
    for key in ('max_odom_age','max_sonar_age','max_cross_source_skew',
                'decision_period','clock_stall_wall'):
        value = result[key]
        if isinstance(value, bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or value <= 0:
            raise ValueError('INVALID_PARAMETER: '+key)
        result[key] = float(value)
    for key in ('queue_capacity','writer_capacity','max_direction_blocks','max_beams','max_ranges'):
        if type(result[key]) is not int or result[key] <= 0:
            raise ValueError('INVALID_PARAMETER: '+key)
    for key in ('map_frame','base_frame','sensor_frame','declared_frame','profile','odom_twist_frame',
                'odom_topic','sonar_topic','cmd_topic','physical_status','map_space_id'):
        if not isinstance(result[key],str) or not result[key].strip():
            raise ValueError('INVALID_PARAMETER: '+key)
    if result['map_frame'] != 'world' or result['odom_twist_frame'] != 'world':
        raise ValueError('NED_UNSUPPORTED')
    if result['profile'] != DEFAULTS['profile']:
        raise ValueError('SONAR_PROFILE_UNSUPPORTED')
    if result['motion_allowed'] is not False:
        raise ValueError('PHASE0_NO_MOTION')
    return result
