#pragma once
#include "robot_state.h"
namespace wrench_control {
struct Allocation {tf::Vector3 force{0,0,0},torque{0,0,0};double force_fraction=0,torque_fraction=0;};
inline Allocation allocate(const tf::Vector3& force,const tf::Vector3& torque,double wf,double wt,const Config& c){
    double rf=force.length()/c.force,rt=torque.length()/c.torque,x=rf,y=rt;
    // Weighted projection on x+y<=1, x,y>=0 in normalized wrench coordinates.
    // Within each block preserving direction minimizes Euclidean vector error.
    wf=std::max(0.01,wf);wt=std::max(0.01,wt);
    if(rf+rt>1){double low=0,high=std::max(wf*rf,wt*rt);for(int i=0;i<50;++i){double mid=(low+high)/2;double sum=std::max(0.0,rf-mid/wf)+std::max(0.0,rt-mid/wt);if(sum>1)low=mid;else high=mid;}
        x=std::max(0.0,rf-high/wf);y=std::max(0.0,rt-high/wt);}
    return {rf>1e-12?force*(x/rf):force,rt>1e-12?torque*(y/rt):torque,x,y};
}
}
