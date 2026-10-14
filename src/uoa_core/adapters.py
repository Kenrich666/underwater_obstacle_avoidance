"""Message adapters with explicit audited frame conventions (no ROS imports)."""
import math
from .runtime import decode_sonar


def vector(v):
    return [v.x,v.y,v.z]


def state_from_message(msg,parameters):
    p,q=msg.pose.pose.position,msg.pose.pose.orientation
    v,w=vector(msg.twist.twist.linear),vector(msg.twist.twist.angular)
    position,quat=vector(p),[q.x,q.y,q.z,q.w]
    if msg.header.frame_id!=parameters['map_frame'] or msg.child_frame_id!=parameters['base_frame']:
        raise ValueError('ODOM_FRAME_UNSUPPORTED')
    if not all(math.isfinite(x) for x in position+quat+v+w):
        raise ValueError('ODOM_NONFINITE')
    if abs(sum(x*x for x in quat)-1)>1e-4:
        raise ValueError('ODOM_QUATERNION_INVALID')
    x,y,z,t=quat
    rotation=[[1-2*(y*y+z*z),2*(x*y-z*t),2*(x*z+y*t)],
              [2*(x*y+z*t),1-2*(x*x+z*z),2*(y*z-x*t)],
              [2*(x*z-y*t),2*(y*z+x*t),1-2*(x*x+y*y)]]
    body=[sum(rotation[j][i]*v[j] for j in range(3)) for i in range(3)]
    yaw=math.atan2(rotation[1][0],rotation[0][0])
    return dict(position=position,quaternion=quat,world_linear=v,world_angular=w,
                body_linear=body,yaw=yaw,horizontal_forward=v[0]*math.cos(yaw)+v[1]*math.sin(yaw),
                horizontal_lateral=-v[0]*math.sin(yaw)+v[1]*math.cos(yaw),
                velocity_convention='world_from_audited_PoseGTROSPlugin')


def sonar_from_message(msg,parameters):
    if msg.header.frame_id!=parameters['declared_frame']:
        raise ValueError('SONAR_FRAME_UNSUPPORTED')
    count=msg.image.beam_count
    if count<=0 or count>parameters['max_beams'] or len(msg.ranges)>parameters['max_ranges']:
        raise ValueError('SONAR_RESOURCE_LIMIT')
    if len(msg.beam_directions)>count*parameters['max_direction_blocks']:
        raise ValueError('SONAR_ACCUMULATION_LIMIT')
    return decode_sonar(count,[vector(d) for d in msg.beam_directions],msg.ranges,msg.image.data,msg.image.dtype)


def goal_from_message(msg):
    return dict(goal_id=msg.goal_id,frame_id=msg.header.frame_id,center_xy=[msg.x,msg.y],
                r_success=msg.r_success,r_arrival=msg.r_arrival,require_heading=msg.require_heading,
                heading=msg.heading if msg.require_heading else None,
                heading_tolerance=msg.heading_tolerance if msg.require_heading else None,
                issued_time=msg.header.stamp.to_sec(),source='phase0_goal',active=True)
