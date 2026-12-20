#pragma once
#include "robot_state.h"
#include <deque>
namespace wrench_control {
class StateEstimator {
    struct Observation {double t;tf::Vector3 p;tf::Quaternion q;};
    std::deque<Observation> history_;
    RobotState state_;
    unsigned samples_=0;
public:
    const RobotState& state()const{return state_;}
    bool update(const tf::Vector3& p,const tf::Quaternion& q,double t,const Config& c,
                const tf::Vector3& nav_v,const tf::Vector3& nav_w,bool verified) {
        if(!std::isfinite(t)||(!history_.empty()&&t<=state_.timestamp))return false;
        double dt=history_.empty()?0:t-state_.timestamp;
        if(dt>0.30){history_.clear();samples_=0;state_.valid=false;}
        if(!history_.empty()&&((p-history_.back().p).length()/dt>1.0||rotationVector(q*history_.back().q.inverse()).length()/dt>3.0)) {
            history_.clear();samples_=0;state_.valid=false;state_.confidence=0;
            history_.push_back({t,p,q});state_.timestamp=t;return false;
        }
        auto previous_attitude=state_.attitude;
        history_.push_back({t,p,q});state_.position=p;state_.attitude=q;state_.timestamp=t;state_.fused=false;
        while(history_.size()>2&&t-history_[1].t>c.estimator_window)history_.pop_front();
        if(history_.size()<2){state_.valid=false;return true;}
        auto base=history_.front();double mean=0,denom=0;tf::Vector3 pv(0,0,0),wv(0,0,0);
        for(const auto& h:history_)mean+=h.t-base.t;mean/=history_.size();
        for(const auto& h:history_){double x=h.t-base.t-mean;denom+=x*x;pv+=(h.p-base.p)*x;wv+=rotationVector(h.q*base.q.inverse())*x;}
        if(denom<1e-10)return true;
        tf::Vector3 v=pv/denom,w=wv/denom;
        double residual=0;
        for(const auto& h:history_)residual=std::max(residual,static_cast<double>((h.p-base.p-v*(h.t-base.t)).length()));
        state_.position_uncertainty=std::max(0.003,std::min(0.03,residual));
        state_.velocity_uncertainty=std::max(0.004,std::min(0.05,residual/std::max(0.05,t-base.t)));
        if(verified&&c.navigation_verified&&(v-nav_v).length()<0.06&&(w-nav_w).length()<0.15){v=0.35*v+0.65*nav_v;w=0.35*w+0.65*nav_w;state_.fused=true;}
        tf::Vector3 old_v=state_.velocity_world,old_w=tf::quatRotate(previous_attitude,state_.angular_velocity_body);
        double blend=dt/(c.estimator_filter+dt);
        state_.velocity_world=old_v*(1-blend)+v*blend;
        tf::Vector3 angular=old_w*(1-blend)+w*blend;
        state_.angular_velocity_body=tf::quatRotate(q.inverse(),angular);
        if(dt>0&&samples_>3){
            const double ab=dt/(0.18+dt);
            state_.acceleration_world=state_.acceleration_world*(1-ab)+(state_.velocity_world-old_v)*(ab/dt);
            state_.angular_acceleration_body=state_.angular_acceleration_body*(1-ab)+tf::quatRotate(q.inverse(),angular-old_w)*(ab/dt);
        }
        ++samples_;state_.valid=samples_>=5;
        state_.confidence=state_.valid?std::max(0.0,1-state_.velocity_uncertainty/0.08):0;
        return true;
    }
};
}
