#pragma once
#include "synchronized_trajectory.h"
namespace wrench_control {
inline double approachRadius(const RobotState& s,const DynamicsModel& m,double scoring_radius){
    double v=s.velocity_world.length()+2*s.velocity_uncertainty;
    return std::max(0.04,std::min(0.30,v*v/(2*m.safe_braking)+v*m.force_response_delay+2*s.position_uncertainty+std::min(0.03,scoring_radius*0.25)));
}
inline void terminalReference(Reference& r,const RobotState& s,const tf::Vector3& goal,const tf::Quaternion& attitude,const Config& c,bool final_goal){
    auto error=goal-s.position;double distance=error.length();
    double cap=std::min(final_goal?0.045:c.approach_speed,std::sqrt(2*c.braking*distance));
    r.linear.position=goal;r.linear.velocity=bounded(error*(final_goal?0.45:0.55),cap);r.linear.acceleration=tf::Vector3(0,0,0);
    r.angular.attitude=attitude;r.angular.velocity_world=tf::Vector3(0,0,0);r.angular.acceleration_world=tf::Vector3(0,0,0);
}
}
