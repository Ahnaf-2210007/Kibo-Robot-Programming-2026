#pragma once
#include "robot_state.h"
#include <deque>
#include <array>
namespace wrench_control {
class DynamicsEstimator {
    struct Stats {unsigned n=0;double mean=0,m2=0;void add(double x){++n;double d=x-mean;mean+=d/n;m2+=d*(x-mean);}double sigma()const{return n>1?std::sqrt(m2/(n-1)):1;}};
    struct Command {double t;tf::Vector3 force,torque;bool eligible;};
    std::deque<Command> commands_;
    std::array<Stats,6> brakes_;
    Stats accelerations_,mass_,angular_,angular_accelerations_,angular_brakes_;
    double last_=0;
    static int direction(const tf::Vector3& v){int k=0;for(int i=1;i<3;++i)if(std::abs(v[i])>std::abs(v[k]))k=i;return 2*k+(v[k]<0);}
public:
    void record(double t,const tf::Vector3& force_world,const tf::Vector3& torque_body,bool eligible){commands_.push_back({t,force_world,torque_body,eligible});while(commands_.size()>300)commands_.pop_front();}
    void update(const RobotState& s,const Config& c){
        if(!c.adaptive_braking||!s.valid||s.confidence<0.80||s.timestamp-last_<0.10)return;last_=s.timestamp;
        // Align to command history using fixed conservative response + estimator delay.
        // No unidentifiable delay is automatically learned from closed-loop data.
        const double wanted=s.timestamp-c.delay-0.5*c.estimator_window-c.estimator_filter;
        const Command* chosen=nullptr;
        for(const auto& cmd:commands_)if(cmd.t<=wanted)chosen=&cmd;else break;
        if(!chosen||wanted-chosen->t>0.12||!chosen->eligible)return;
        double f=chosen->force.length(),v=s.velocity_world.length();
        if(f>0.60*c.force&&chosen->torque.length()<0.35*c.torque&&v>0.035){
            tf::Vector3 direction_v=s.velocity_world/v;
            double a=s.acceleration_world.dot(direction_v),fp=chosen->force.dot(direction_v);
            if(std::abs(fp)>0.90*f&&std::abs(a)>0.003&&std::abs(a)<0.08&&a*fp>0){
                double m=std::abs(fp/a);if(m>0.5*c.mass&&m<2*c.mass)mass_.add(m);
                if(fp<0)brakes_[direction(tf::quatRotate(s.attitude.inverse(),direction_v))].add(-a);
                else accelerations_.add(a);
            }
        }
        double torque=chosen->torque.length(),aa=s.angular_acceleration_body.length();
        if(s.angular_velocity_body.length()<0.15&&torque>0.25*c.torque&&f<0.25*c.force&&aa>0.02&&aa<0.8&&chosen->torque.dot(s.angular_acceleration_body)>0.95*torque*aa)
        {
            angular_.add(std::min(0.05,torque/aa));
            double w=s.angular_velocity_body.length();
            if(w>0.05){auto axis=s.angular_velocity_body/w;double along=s.angular_acceleration_body.dot(axis);
                if(chosen->torque.dot(axis)>0.9*torque&&along>0)angular_accelerations_.add(along);
                if(chosen->torque.dot(axis)<-0.9*torque&&along<0)angular_brakes_.add(-along);
            }
        }
    }
    DynamicsModel model(const tf::Vector3& direction_body,const Config& c)const{
        DynamicsModel m;m.effective_mass=c.mass;m.acceleration=c.acceleration;m.braking_acceleration=c.braking;m.safe_braking=c.braking;
        m.angular_acceleration=c.angular_acceleration;m.angular_braking=c.angular_braking;m.force_response_delay=c.delay;m.torque_response_delay=c.delay;
        if(!c.adaptive_braking)return m;
        const auto& b=brakes_[direction(direction_body)];
        m.braking_samples=b.n;m.acceleration_samples=accelerations_.n;m.angular_samples=angular_.n;
        m.braking_sigma=b.n>1?b.sigma():0;m.confidence=std::min(1.0,b.n/40.0);
        if(mass_.n>=30)m.effective_mass=std::max(0.8*c.mass,std::min(1.2*c.mass,mass_.mean));
        if(accelerations_.n>=30)m.acceleration=std::max(0.012,std::min(c.force/c.mass*0.75,accelerations_.mean));
        if(c.adaptive_braking&&b.n>=30){
            m.braking_acceleration=std::max(0.008,std::min(0.030,b.mean));
            // Observed deceleration, not force-normalized ideal capability. A lower
            // response can reduce the safe estimate; increases require 30 samples.
            m.safe_braking=std::max(0.008,std::min(0.025,b.mean-2.5*b.sigma()));
        }
        if(angular_.n>=40&&angular_.sigma()<0.25*angular_.mean)m.angular_feedforward_gain=angular_.mean;
        if(angular_accelerations_.n>=40)m.angular_acceleration=std::max(0.025,std::min(c.angular_acceleration,angular_accelerations_.mean));
        if(c.adaptive_braking&&angular_brakes_.n>=40)m.angular_braking=std::max(0.02,std::min(c.angular_braking,angular_brakes_.mean-2.5*angular_brakes_.sigma()));
        return m;
    }
};
}
