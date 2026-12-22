#pragma once
#include "robot_state.h"
namespace wrench_control {
struct SafetyDecision {bool linear=false,angular=false;double stopping=0,closing=0,lateral=0;};
inline SafetyDecision assess(const RobotState& s,const tf::Vector3& goal,const tf::Quaternion& attitude,const Config& c,const DynamicsModel& model){
    SafetyDecision d;auto error=goal-s.position;double distance=error.length();auto axis=distance>1e-9?error/distance:tf::Vector3(0,0,0);
    d.closing=s.velocity_world.dot(axis);d.lateral=(s.velocity_world-axis*d.closing).length();
    double speed=std::max(0.0,d.closing)+s.velocity_uncertainty;
    d.stopping=speed*speed/(2*model.safe_braking)+speed*model.force_response_delay+c.stop_margin+s.position_uncertainty;
    d.linear=(d.closing>0.04&&d.stopping>1.08*distance)||s.velocity_world.length()>c.speed+0.015||
        (distance<0.25&&d.lateral>0.06)||(distance<0.4&&d.closing < -0.04);
    double angle=rotationVector(s.attitude.inverse()*attitude).length(),w=s.angular_velocity_body.length();
    d.angular=w>c.rate+0.02||(w>0.08&&w*w/(2*model.angular_braking)+w*model.torque_response_delay>1.1*angle);
    return d;
}
}
