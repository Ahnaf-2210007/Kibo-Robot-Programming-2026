#pragma once
#include "robot_state.h"
namespace wrench_control {
struct Allocation {tf::Vector3 force{0,0,0},torque{0,0,0};double force_fraction=0,torque_fraction=0;};
inline Allocation allocate(const tf::Vector3& force,const tf::Vector3& torque,double wf,double wt,const Config& c){
    const double raw_force=force.length()/c.force,raw_torque=torque.length()/c.torque;
    // Bound each actuator request before sharing the joint budget. Unachievable
    // position feedback must not crowd out all attitude correction.
    double rf=std::min(1.0,raw_force),rt=std::min(1.0,raw_torque),x=rf,y=rt;
    // Weighted projection on x+y<=1, x,y>=0 in normalized wrench coordinates.
    // Within each block preserving direction minimizes Euclidean vector error.
    wf=std::max(0.01,wf);wt=std::max(0.01,wt);
    if(rf+rt>1){double low=0,high=std::max(wf*rf,wt*rt);for(int i=0;i<50;++i){double mid=(low+high)/2;double sum=std::max(0.0,rf-mid/wf)+std::max(0.0,rt-mid/wt);if(sum>1)low=mid;else high=mid;}
        x=std::max(0.0,rf-high/wf);y=std::max(0.0,rt-high/wt);}
    return {raw_force>1e-12?force*(x/raw_force):force,raw_torque>1e-12?torque*(y/raw_torque):torque,x,y};
}
}
