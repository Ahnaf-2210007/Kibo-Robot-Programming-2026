#pragma once
#include "synchronized_trajectory.h"
namespace wrench_control {
inline tf::Vector3 attitudeControl(const RobotState& s,const AngularReference& r,const Config& c,const DynamicsModel& model){
    auto error=rotationVector(s.attitude.inverse()*r.attitude);
    auto omega=tf::quatRotate(s.attitude.inverse(),r.velocity_world);
    auto alpha=tf::quatRotate(s.attitude.inverse(),r.acceleration_world);
    auto desired=bounded(omega+error*c.attitude_gain,c.rate);
    auto torque=(desired-s.angular_velocity_body)*c.rate_gain;
    if(c.inertia_verified){auto w=s.angular_velocity_body;tf::Vector3 iw(c.inertia.x()*w.x(),c.inertia.y()*w.y(),c.inertia.z()*w.z());torque+=tf::Vector3(c.inertia.x()*alpha.x(),c.inertia.y()*alpha.y(),c.inertia.z()*alpha.z())+w.cross(iw);}
    else if(model.angular_feedforward_gain>0)torque+=bounded(alpha*model.angular_feedforward_gain,c.torque*0.35);
    return torque;
}
}
