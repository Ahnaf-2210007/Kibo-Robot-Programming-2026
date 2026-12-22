#pragma once
#include "robot_state.h"
#include <deque>
namespace wrench_control {
class StateEstimator {
    RobotState state_;
    unsigned samples_=0;
    double residual_velocity_=0.006;
    tf::Vector3 last_position_{0,0,0};
    struct RotationSample {double time;tf::Quaternion attitude;};
    std::deque<RotationSample> rotations_;
    void seed(const tf::Vector3& p,const tf::Quaternion& q,double t){
        state_=RobotState{};state_.position=p;state_.attitude=q;state_.timestamp=t;
        last_position_=p;samples_=1;residual_velocity_=0.006;
        rotations_.clear();rotations_.push_back({t,q});
    }
public:
    const RobotState& state()const{return state_;}
    bool update(const tf::Vector3& p,const tf::Quaternion& q,double t,const Config& c,
                const tf::Vector3& nav_v,const tf::Vector3& nav_w,bool verified){
        for(int i=0;i<3;++i)if(!std::isfinite(p[i])){state_.valid=false;return false;}
        if(!std::isfinite(q.x())||!std::isfinite(q.y())||!std::isfinite(q.z())||!std::isfinite(q.w())||
           q.x()*q.x()+q.y()*q.y()+q.z()*q.z()+q.w()*q.w()<1e-12){state_.valid=false;return false;}
        if(!std::isfinite(t)|| (samples_ && t<=state_.timestamp))return false;
        if(!samples_){seed(p,q,t);return true;}
        double dt=t-state_.timestamp;
        if(dt>0.30){state_.valid=false;samples_=0;seed(p,q,t);return true;}
        const auto dp=p-last_position_;
        auto dq=rotationVector(q*state_.attitude.inverse());
        if(dp.length()/dt>1.0||dq.length()/dt>3.0){seed(p,q,t);return false;}
        const auto oldv=state_.velocity_world,oldw=tf::quatRotate(state_.attitude,state_.angular_velocity_body);
        const auto predicted=state_.position+oldv*dt;
        const auto innovation=p-predicted;
        // Alpha-beta correction: bounded velocity innovation avoids differentiated
        // single-sample noise driving the terminal controller.
        const double alpha=1-std::exp(-dt/c.estimator_filter);
        const double beta=alpha*alpha/(2-alpha);
        auto v=oldv+bounded(innovation*(beta/dt),0.02);
        rotations_.push_back({t,q});
        while(rotations_.size()>2 && t-rotations_[1].time>=0.06)rotations_.pop_front();
        const double angular_dt=t-rotations_.front().time;
        const auto measured_w=rotationVector(q*rotations_.front().attitude.inverse())/angular_dt;
        const double angular_alpha=1-std::exp(-dt/0.025);
        auto w=oldw+(measured_w-oldw)*angular_alpha;
        if(verified&&c.navigation_verified&&(v-nav_v).length()<0.06&&(w-nav_w).length()<0.15){v=0.4*v+0.6*nav_v;w=0.4*w+0.6*nav_w;state_.fused=true;}
        else state_.fused=false;
        const double ab=dt/(0.18+dt);
        state_.acceleration_world=state_.acceleration_world*(1-ab)+(v-oldv)*(ab/dt);
        state_.angular_acceleration_body=state_.angular_acceleration_body*(1-ab)+tf::quatRotate(q.inverse(),w-oldw)*(ab/dt);
        state_.position=predicted+innovation*alpha;state_.attitude=q;
        state_.velocity_world=v;state_.angular_velocity_body=tf::quatRotate(q.inverse(),w);
        state_.timestamp=t;last_position_=p;
        state_.position_uncertainty=std::max(0.003,std::min(0.03,0.85*state_.position_uncertainty+0.15*innovation.length()));
        residual_velocity_=0.90*residual_velocity_+0.10*std::min(0.08,innovation.length()/c.estimator_window);
        state_.velocity_uncertainty=std::max(0.004,std::min(0.03,residual_velocity_));
        state_.valid=++samples_>=5;
        state_.confidence=state_.valid?std::max(0.0,1-state_.velocity_uncertainty/0.08):0;
        return true;
    }
};
}
