#pragma once
#include "attitude_trajectory.h"
namespace wrench_control {
struct Reference {LinearReference linear;AngularReference angular;double elapsed=0,duration=0;};
class SynchronizedTrajectory {
    LinearTrajectory linear_;AttitudeTrajectory angular_;double start_=0,duration_=0;
public:
    unsigned generation=0;
    void plan(const RobotState& state,const tf::Vector3& target,const tf::Quaternion& attitude,double now,const Config& c,const DynamicsModel& model){
                double angular_gain=model.angular_feedforward_gain>0?model.angular_feedforward_gain:c.rate_gain*model.torque_response_delay;
        if(c.inertia_verified)angular_gain=std::max(c.inertia.x(),std::max(c.inertia.y(),c.inertia.z()));
        linear_.plan(state,target,c,model,std::min(0.8*model.safe_braking,0.35*c.force/model.effective_mass));
        angular_.plan(state,attitude,c,model,std::min(0.8*model.angular_braking,0.30*c.torque/std::max(1e-6,angular_gain)));
        duration_=std::max(linear_.minimum_time,angular_.minimum_time);
        // Finite grid checks a command-model budget with 15% feedback reserve.
        // This is not physical fan feasibility or a continuous-time proof.
        for(int iteration=0;iteration<24;++iteration){
            linear_.stretch(duration_);angular_.stretch(duration_);double worst=0;
            for(int i=0;i<=48;++i){double t=duration_*i/48.0;auto l=linear_.sample(t);auto a=angular_.sample(t);
                double force=model.effective_mass*l.acceleration.length();
                double torque=model.angular_feedforward_gain>0?model.angular_feedforward_gain*a.acceleration_world.length():c.rate_gain*(model.torque_response_delay*a.acceleration_world.length()+0.01);
                if(c.inertia_verified){
                    auto alpha=tf::quatRotate(a.attitude.inverse(),a.acceleration_world),w=tf::quatRotate(a.attitude.inverse(),a.velocity_world);
                    tf::Vector3 iw(c.inertia.x()*w.x(),c.inertia.y()*w.y(),c.inertia.z()*w.z());
                    torque=(tf::Vector3(c.inertia.x()*alpha.x(),c.inertia.y()*alpha.y(),c.inertia.z()*alpha.z())+w.cross(iw)).length();
                }
                worst=std::max(worst,force/c.force+torque/c.torque);
            }
            if(worst<=0.85)break;
            if(iteration==23)throw std::runtime_error("Synchronized command-budget search infeasible");
            duration_=std::max(0.10,duration_*1.08);
        }
        start_=now;++generation;
    }
    Reference sample(double now)const{double t=std::max(0.0,now-start_);return {linear_.sample(t),angular_.sample(t),t,duration_};}
    template<class Envelope>bool clear(const Envelope& envelope,double uncertainty)const{
        if(!envelope.enabled)return true;
        auto inflated=envelope;inflated.clearance+=uncertainty;
        tf::Vector3 previous=linear_.sample(0).position;
        for(int i=1;i<=64;++i){auto current=linear_.sample(duration_*i/64.0).position;if(!inflated.segmentFree(previous,current))return false;previous=current;}
        return true;
    }
    double duration()const{return duration_;}
};
}
