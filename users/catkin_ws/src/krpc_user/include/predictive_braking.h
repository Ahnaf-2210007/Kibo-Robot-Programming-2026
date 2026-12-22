#pragma once
#include "stopping_envelope.h"
namespace wrench_control {
struct BrakingRequirement {
    tf::Vector3 axis_body{0,0,0};
    double safe_speed=0,closing=0,delay=0,required_force=0,reserved_force=0;
    bool active=false,feasible=true;
};
inline BrakingRequirement brakingRequirement(const RobotState& s,const tf::Vector3& target,
        const tf::Vector3& previous_force_world,const Config& c,const DynamicsModel& model,bool enabled){
    BrakingRequirement b;const auto delta=target-s.position;const double distance=delta.length();
    if(!enabled||distance<1e-8)return b;
    const auto axis=delta/distance;b.axis_body=tf::quatRotate(s.attitude.inverse(),axis);
    const double measured=s.velocity_world.dot(axis);

    b.closing=measured+std::max(0.0,s.velocity_uncertainty);
    const double deceleration=std::max(.001,std::min(c.braking,model.safe_braking));
    // Include the normal slew reversal in the envelope. Mandatory braking may
    // bypass software slew, but never the physical response delay or wrench cap.
    const double reversal=std::max(0.0,previous_force_world.dot(axis)+model.effective_mass*deceleration)/.30;
    b.delay=std::max(c.delay,model.force_response_delay)+std::max(0.0,s.navigation_age)+reversal;
    const auto result=stoppingEnvelope(distance,measured,s.position_uncertainty,s.velocity_uncertainty,
        b.delay,deceleration,c.stop_margin,model.effective_mass,c.force);
    b.safe_speed=result.safe_speed;b.active=result.active;b.feasible=result.feasible;
    b.required_force=result.required_force;b.reserved_force=result.reserved_force;
    return b;
}
inline void reserveBraking(tf::Vector3& force,tf::Vector3& torque,const BrakingRequirement& b,
                           const tf::Vector3& velocity_body,const Config& c){
    if(!b.active)return;
    // Keep at least the mandatory inward-axis deceleration. Lateral correction
    // may damp velocity, but must not inject energy during mandatory braking.
    const double reserved=std::min(c.force,std::max(b.reserved_force,-force.dot(b.axis_body)));
    auto lateral=force-b.axis_body*force.dot(b.axis_body);
    const auto lateral_velocity=velocity_body-b.axis_body*velocity_body.dot(b.axis_body);
    if(lateral.dot(lateral_velocity)>0&&lateral_velocity.length2()>1e-12)
        lateral-=lateral_velocity*(lateral.dot(lateral_velocity)/lateral_velocity.length2());
    lateral=bounded(lateral,std::sqrt(std::max(0.0,c.force*c.force-reserved*reserved)));
    force=-b.axis_body*reserved+lateral;
    torque=bounded(torque,c.torque*std::max(0.0,1-force.length()/c.force));
}
inline bool brakingSatisfied(const tf::Vector3& force,const tf::Vector3& torque,
                              const BrakingRequirement& b,const Config& c){
    return !b.active||(-force.dot(b.axis_body)+1e-9>=b.reserved_force&&
        force.length()/c.force+torque.length()/c.torque<=1+1e-9);
}
}
