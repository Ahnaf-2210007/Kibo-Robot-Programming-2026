#pragma once
#include "trajectory_generator.h"
#include "rotation_coordinator.h"
#include <array>
namespace wrench_control {
class RouteTimeModel {
    std::array<double,3> scale_{{1.15,1.15,1.15}},variance_{{4,4,4}};
public:
    static int kind(double tp,double tq){return tp>2*tq?0:(tq>2*tp?1:2);}
    static double base(double d,double angle,const Config& c,int* bucket=nullptr){
        ScalarProfile p,q;p.plan(d,c.speed,c.acceleration,c.braking);q.plan(angle,c.rate,c.angular_acceleration,c.angular_braking);
        if(bucket)*bucket=kind(p.duration,q.duration);
        // Same measured-state duration model as allocation, at rest for future edges.
        const auto t=arrival(d,0,angle,0,c);
        return std::max(t.linear,t.angular)+0.10*std::min(t.linear,t.angular);
    }
    double expected(double d,double a,const Config& c,double overhead)const{int k;double t=base(d,a,c,&k);return scale_[k]*t+overhead;}
    double reserve(double d,double a,const Config& c,double overhead)const{int k; base(d,a,c,&k);return expected(d,a,c,overhead)+2*std::sqrt(variance_[k])+1;}
    void learn(double d,double a,const Config& c,double overhead,double seconds,bool clean){
        int k;double raw=base(d,a,c,&k);if(!clean||raw<2||!std::isfinite(seconds))return;
        double error=seconds-(scale_[k]*raw+overhead);variance_[k]=std::min(64.0,0.8*variance_[k]+0.2*error*error);
        scale_[k]=0.8*scale_[k]+0.2*std::max(0.7,std::min(2.0,(seconds-overhead)/raw));
    }
};
}
