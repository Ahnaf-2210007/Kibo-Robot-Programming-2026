#pragma once
#include "trajectory_generator.h"
namespace wrench_control {
struct AngularReference {tf::Quaternion attitude{0,0,0,1};tf::Vector3 velocity_world{0,0,0},acceleration_world{0,0,0};bool braking=false,terminal=false;};
class AttitudeTrajectory {
    tf::Quaternion origin_{0,0,0,1},handoff_{0,0,0,1};tf::Vector3 omega_{0,0,0},axis_{0,0,0};
    ScalarProfile profile_;double prefix_=0,total_=0;
public:
    double minimum_time=0;
    void plan(const RobotState& s,const tf::Quaternion& goal,const Config& c,const DynamicsModel& m,double handoff_acceleration){
        origin_=s.attitude;omega_=tf::quatRotate(s.attitude,s.angular_velocity_body);prefix_=omega_.length()/handoff_acceleration;
        handoff_=rotation(omega_*(0.5*prefix_))*origin_;
        tf::Vector3 relative=rotationVector(goal*handoff_.inverse());double angle=relative.length();axis_=angle>1e-9?relative/angle:tf::Vector3(0,0,0);
        profile_.plan(angle,c.rate,m.angular_acceleration,m.angular_braking);minimum_time=prefix_+profile_.duration;total_=minimum_time;
    }
    void stretch(double t){total_=std::max(t,minimum_time);}
    AngularReference sample(double t)const{
        AngularReference r;
        if(t<prefix_&&prefix_>1e-6){r.acceleration_world=-omega_/prefix_;r.velocity_world=omega_+r.acceleration_world*t;r.attitude=rotation(omega_*t+r.acceleration_world*(0.5*t*t))*origin_;r.braking=true;return r;}
        double x,v,a;profile_.sample(t-prefix_,total_-prefix_,x,v,a,r.braking);
        r.attitude=rotation(axis_*x)*handoff_;r.velocity_world=axis_*v;r.acceleration_world=axis_*a;r.terminal=t>=total_;return r;
    }
};
}
