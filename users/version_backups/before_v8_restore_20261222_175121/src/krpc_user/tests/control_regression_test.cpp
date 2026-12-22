#include "../include/wrench_control.h"
#include "../include/pose_route.h"
#include <cassert>
#include <iostream>
#include <random>
using namespace wrench_control;
void estimatorTests(){
    Config c;StateEstimator e;tf::Vector3 zero(0,0,0);std::mt19937 rng(9);std::normal_distribution<double> noise(0,0.0008);
    for(int i=0;i<500;++i){double t=i*.02;tf::Vector3 p(.08*t+noise(rng),noise(rng),noise(rng));
        auto q=rotation(tf::Vector3(0,0,.12*t));if(i%2)q=tf::Quaternion(-q.x(),-q.y(),-q.z(),-q.w());
        assert(e.update(p,q,t,c,zero,zero,false));}
    assert(e.state().valid);
    assert((e.state().velocity_world-tf::Vector3(.08,0,0)).length()<.012);
    assert((e.state().angular_velocity_body-tf::Vector3(0,0,.12)).length()<.003);
    assert(e.state().velocity_uncertainty<.02);
    auto before=e.state().timestamp;assert(!e.update(zero,tf::Quaternion(0,0,0,1),before,c,zero,zero,false));
    assert(e.update(zero,tf::Quaternion(0,0,0,1),before+1,c,zero,zero,false));
    assert(!e.state().valid&&e.state().velocity_world.length()==0&&e.state().angular_velocity_body.length()==0);
}
void closedLoop(double inertia,double delay,bool transit){
    Config c;Controller ctl;flight_envelope::Envelope envelope;tf::Vector3 p(transit?.7:.025,0,0),v(0,0,0),w(transit?0:.045,transit?0:-.06,transit?0:.02),zero(0,0,0);
    auto q=rotation(tf::Vector3(transit?.4:.05,transit?-.3:-.04,transit?1.2:.03));const tf::Quaternion target(0,0,0,1);
    struct Command{tf::Vector3 f,t;};std::deque<Command> commands(static_cast<int>(delay/.02)+1,{zero,zero});
    std::mt19937 rng(42);std::normal_distribution<double> noise(0,0.0008),angle_noise(0,0.00015);
    double tail_w=0,tail_p=0,qualified=-1,stable_since=-1;unsigned generation=0;
    const int steps=transit?3000:2000;
    for(int i=0;i<steps;++i){
        const double t=i*.02;
        auto measured=p+tf::Vector3(noise(rng),noise(rng),noise(rng));
        auto measured_q=q*rotation(tf::Vector3(angle_noise(rng),angle_noise(rng),angle_noise(rng)));
        ctl.observe(measured,measured_q,t,c,zero,zero,false);
        const auto out=ctl.command(measured,measured_q,zero,target,c,t,false,false,false,false,.05,envelope);
        assert(out.force_budget+out.torque_budget<=1+1e-9);
        commands.push_back({tf::quatRotate(q,out.force),out.torque});auto cmd=commands.front();commands.pop_front();
        v+=cmd.f*(.02/c.mass);p+=v*.02;w+=cmd.t*(.02/inertia);q=q*rotation(w*.02);q.normalize();
        if(p.length()<.03&&v.length()<.02&&rotationVector(q).length()<.10&&w.length()<.03){
            if(stable_since<0)stable_since=t;
            if(qualified<0&&t-stable_since>=1.2)qualified=t;
        }else stable_since=-1;
        if(i>steps-100){tail_w=std::max(tail_w,w.length());tail_p=std::max(tail_p,p.length());}
        generation=out.generation;
    }
    std::cout<<"closed_loop inertia="<<inertia<<" delay="<<delay<<" transit="<<transit<<" first_stable="<<qualified<<" tail_position="<<tail_p<<" tail_rate="<<tail_w<<std::endl;
    assert(tail_p<.025&&tail_w<.015&&qualified>=0&&qualified<(transit?35:12));
    // Emergency damping must not generate trajectories or nonzero motion references.
    for(int i=0;i<20;++i){const auto out=ctl.command(p,q,zero,target,c,steps*.02+i*.02,false,false,false,true,.05,envelope);
        assert(out.generation==generation&&out.reference.length()==0&&out.reference_angular.length()==0);}
}
void terminalAndRoutingTests(){
    Config c;Controller ctl;tf::Vector3 zero(0,0,0),p(.02,0,0);tf::Quaternion q(0,0,0,1);flight_envelope::Envelope envelope;
    for(int i=0;i<20;++i)ctl.observe(p,q,i*.02,c,zero,zero,false);
    auto out=ctl.command(p,q,zero,q,c,.4,false,false,false,false,.05,envelope);
    assert(out.reference.length()==0&&out.reference_acceleration.length()==0&&out.reference_angular.length()==0);
    assert(out.force.length()<.01&&out.stopping<.001);
    ctl.newTarget();out=ctl.command(p,q,zero,q,c,.42,false,false,false,true,.05,envelope);assert(out.generation==1);
    std::vector<int> groups{0,1,2};std::vector<std::vector<double>> cost(5,std::vector<double>(5,1));
    cost[3][0]=std::numeric_limits<double>::infinity();
    auto route=bestPoseRoute(groups,3,cost);assert(route.front()!=0&&route.size()==3);
    cost[3][0]=1;assert(bestPoseRoute(groups,3,cost).size()==3);
}
int main(){
    estimatorTests();terminalAndRoutingTests();
    for(double inertia:{.01,.02,.03})for(double delay:{.10,.30}){closedLoop(inertia,delay,false);closedLoop(inertia,delay,true);}
    std::cout<<"Control regression tests passed (simplified plant; not Gazebo).\n";
}
