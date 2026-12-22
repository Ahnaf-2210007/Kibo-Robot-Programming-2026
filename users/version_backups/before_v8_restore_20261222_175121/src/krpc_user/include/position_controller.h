#pragma once
#include "synchronized_trajectory.h"
namespace wrench_control {
struct ForceRequest {tf::Vector3 feedforward{0,0,0},feedback{0,0,0},world{0,0,0};};
inline ForceRequest positionControl(const RobotState& s,const LinearReference& r,const Config& c,double terminal_blend){
    ForceRequest f;double kp=c.position_gain*(1-terminal_blend)+0.50*terminal_blend;
    double kv=c.velocity_gain*(1+0.25*terminal_blend);
    f.feedforward=r.acceleration*c.mass;f.feedback=((r.position-s.position)*kp+(r.velocity-s.velocity_world)*kv)*c.mass;
    f.world=f.feedforward+f.feedback;return f;
}
}
