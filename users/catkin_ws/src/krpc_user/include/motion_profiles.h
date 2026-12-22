#pragma once
#include "robot_state.h"
namespace wrench_control {
inline Config activeProfile(const Config& verified,const RobotState& s,double distance,double torque_fraction=0){
    Config c=verified;
    (void)distance;
    if(!c.profile_verified||!c.boundary_verified||!s.valid||s.confidence<.7||s.navigation_age>.15){
        c.speed=std::min(.18,c.speed);c.acceleration=std::min(.025,c.acceleration);c.braking=std::min(.015,c.braking);
    }
    // Braking keeps its hard reservation; acceleration gets the remaining budget.
    if(c.profile_verified)c.acceleration=std::min(c.acceleration,
        c.force*std::max(.05,1-std::max(0.0,std::min(1.0,torque_fraction)))/c.mass);
    return c;
}
inline const char* profileName(const Config& c){return c.speed>.2001?"fast":c.speed>.1801?"balanced_or_intermediate":"conservative";}
}
