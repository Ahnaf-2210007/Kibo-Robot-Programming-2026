#include "../include/wrench_control.h"
#include <cassert>
#include <deque>
#include <iostream>
using namespace wrench_control;
void reservationTests(){
    Config c;DynamicsModel model;RobotState s;s.valid=true;s.position_uncertainty=.002;s.velocity_uncertainty=.003;
    s.velocity_world=tf::Vector3(.08,0,0);
    auto b=brakingRequirement(s,tf::Vector3(.10,0,0),tf::Vector3(.08,0,0),c,model,true);
    assert(b.active&&b.required_force>0&&b.safe_speed<.08); // well below global .205 overspeed
    tf::Vector3 force(.10,.04,0),torque(0,0,.006);
    reserveBraking(force,torque,b,s.velocity_world,c);
    assert(brakingSatisfied(force,torque,b,c)&&force.dot(s.velocity_world)<=0);
    assert(force.length()/c.force+torque.length()/c.torque<=1+1e-9);
    // A late, physically impossible stop is explicitly uncertified, but bounded.
    b=brakingRequirement(s,tf::Vector3(.01,0,0),tf::Vector3(.12,0,0),c,model,true);
    assert(b.active&&!b.feasible&&b.reserved_force==c.force);
    force=tf::Vector3(.12,0,0);torque=tf::Vector3(0,0,.006);
    reserveBraking(force,torque,b,s.velocity_world,c);
    assert(brakingSatisfied(force,torque,b,c)&&torque.length()<1e-9);
    // A later slew limiter can corrupt the reservation; the final guard repairs it.
    force=tf::Vector3(.10,0,0);assert(!brakingSatisfied(force,torque,b,c));
    reserveBraking(force,torque,b,s.velocity_world,c);assert(brakingSatisfied(force,torque,b,c));
    auto q=rotation(tf::Vector3(.5,.2,1));s.attitude=q;
    b=brakingRequirement(s,tf::Vector3(.10,0,0),tf::Vector3(0,0,0),c,model,true);
    force=tf::quatRotate(q.inverse(),tf::Vector3(.1,.03,0));torque=tf::Vector3(.003,0,0);
    reserveBraking(force,torque,b,tf::quatRotate(q.inverse(),s.velocity_world),c);
    assert(brakingSatisfied(force,torque,b,c)&&tf::quatRotate(q,force).dot(s.velocity_world)<=1e-9);
    s.attitude=tf::Quaternion(0,0,0,1);s.velocity_world=tf::Vector3(-.08,0,0);
    assert(!brakingRequirement(s,tf::Vector3(.10,0,0),force,c,model,true).active);
    assert(!brakingRequirement(s,tf::Vector3(0,0,0),force,c,model,true).active);
    s.velocity_world=tf::Vector3(.08,0,0);
    assert(!brakingRequirement(s,tf::Vector3(.10,0,0),force,c,model,false).active);
    // Navigation staleness and forward force reversal reduce the safe envelope.
    auto fresh=brakingRequirement(s,tf::Vector3(.6,0,0),tf::Vector3(0,0,0),c,model,true);
    s.navigation_age=.15;
    auto stale=brakingRequirement(s,tf::Vector3(.6,0,0),tf::Vector3(.1,0,0),c,model,true);
    assert(stale.delay>fresh.delay&&stale.safe_speed<fresh.safe_speed);
}
void localClosingTest(){
    Config c;Controller ctl;flight_envelope::Envelope env;tf::Vector3 zero(0,0,0);tf::Quaternion q(0,0,0,1);
    for(int i=0;i<30;++i)ctl.observe(tf::Vector3(.08*i*.02,0,0),q,i*.02,c,zero,zero,false);
    const auto p=ctl.state().position;
    auto out=ctl.command(p,q,p+tf::Vector3(.08,0,0),rotation(tf::Vector3(0,0,1)),c,.60,false,false,false,false,.04,env);
    assert(ctl.velocity().length()<c.speed&&out.braking.active&&out.braking_verified);
    assert(out.mode==Mode::Brake&&out.delivered_braking+1e-9>=out.braking.reserved_force);
    auto emergency=ctl.command(p,q,p+tf::Vector3(.08,0,0),q,c,.62,false,false,false,true,.04,env);
    assert(!emergency.braking.active&&emergency.reference.length()==0);
}
void coupledStop(double distance,double delay,double inertia){
    Config c;Controller ctl;flight_envelope::Envelope env;
    tf::Vector3 p(0,0,0),v(0,0,0),w(0,0,0),zero(0,0,0),target(distance,0,0);
    tf::Quaternion q(0,0,0,1),goal=rotation(tf::Vector3(.6,-.4,2.4));
    struct Command{tf::Vector3 force,torque;};
    std::deque<Command> commands(static_cast<int>(delay/.02)+1,{zero,zero});
    double min_signed=distance,qualified=-1,stable=-1;int mandatory=0;
    for(int i=0;i<5000;++i){
        double t=i*.02;ctl.observe(p,q,t,c,zero,zero,false);
        auto out=ctl.command(p,q,target,goal,c,t,false,false,false,false,.04,env);
        assert(out.force_budget+out.torque_budget<=1+1e-9);
        if(out.braking.active){++mandatory;assert(out.braking_verified);assert(out.delivered_braking+1e-9>=out.braking.reserved_force);assert(out.linear_power<=1e-8);}
        commands.push_back({tf::quatRotate(q,out.force),out.torque});auto cmd=commands.front();commands.pop_front();
        v+=cmd.force*(.02/c.mass);p+=v*.02;w+=cmd.torque*(.02/inertia);q=q*rotation(w*.02);q.normalize();
        min_signed=std::min(min_signed,distance-p.x());
        if((target-p).length()<.03&&v.length()<.02&&rotationVector(q.inverse()*goal).length()<.10&&w.length()<.03){
            if(stable<0)stable=t;if(t-stable>=1.2){qualified=t;break;}
        }else stable=-1;
    }
    std::cout<<"predictive distance="<<distance<<" delay="<<delay<<" inertia="<<inertia<<" qualified="<<qualified<<" overshoot="<<std::max(0.0,-min_signed)<<" mandatory_samples="<<mandatory<<std::endl;
    assert(mandatory>0&&min_signed>-.05&&qualified>0&&qualified<70);
}
void boundedRecoveryTest(){
    TerminalCapture capture;Config c;RobotState state;state.position=tf::Vector3(.05,0,0);
    tf::Vector3 target(0,0,0);
    capture.control(state,target,c,.04,false,false,0,.02);
    assert(capture.control(state,target,c,.04,false,false,1.6,.02).stalled);
    assert(!capture.control(state,target,c,.04,false,false,4.2,.02).stalled);
    capture.reset();assert(!capture.control(state,target,c,.04,false,false,5,.02).stalled);
}
int main(){boundedRecoveryTest();reservationTests();localClosingTest();for(double distance:{.777,2.928,4.769})for(double delay:{.1,.3})for(double inertia:{.01,.03})coupledStop(distance,delay,inertia);}
