#include "../include/wrench_control.h"
#include "../include/mission_budget.h"
#include <cassert>
#include <iostream>
#include <deque>
using namespace wrench_control;
void budgets(){
    using mission_policy::allocate;
    assert(!allocate(40,0,8,1.5,2,22,75).feasible);
    assert(!allocate(40,0,8,1.5,2,13.879,75).feasible);
    assert(!allocate(40,0,8,1.5,2,-.121,75).feasible);
    const auto impossible=allocate(40,0,8,1.5,2,22,75);
    const auto reachable=allocate(3,0,8,1.5,2,22,75);
    assert(mission_policy::shortestFeasible({impossible,reachable})==1);
    assert(mission_policy::shortestFeasible({impossible,impossible})==-1);
    auto b=allocate(40,0,8,1.5,2,70,75);
    assert(b.feasible&&b.motion>=40&&b.total<=70);
    auto redirect=allocate(40,10,8,1.5,2,60,75);assert(!redirect.feasible);
    b=allocate(40,10,8,1.5,2,80,75);assert(b.feasible&&b.motion>=50);
    assert(!allocate(INFINITY,0,8,1.5,2,100,75).feasible);
    mission_policy::RetryLedger ledger;
    assert(ledger.eligible(6,0,2));ledger.failed(6,0,2);
    assert(!ledger.eligible(6,0,1));assert(!ledger.eligible(6,1,2));
    assert(ledger.eligible(6,1,1));ledger.failed(6,1,1);
    assert(!ledger.eligible(6,2,.1));
    assert(ledger.eligible(4,2,1)); // A failed CP never blocks a different feasible CP.
    // A grossly infeasible whole route does not shrink an affordable current leg.
    const double available=175,goal_reserve=35;
    b=allocate(40,0,8,1.5,2,available-goal_reserve,75);
    assert(b.feasible&&b.motion>=40);
    for(double remaining:{7.0,10.0,13.0})assert(!allocate(40,0,8,1.5,2,remaining,75).feasible);
}
void capture(double start,double bias,double deadband,double delay,double limit=.04){
    Config c;Controller ctl;flight_envelope::Envelope envelope;
    tf::Vector3 p(start,0,0),v(0,0,0),zero(0,0,0);tf::Quaternion q(0,0,0,1);
    std::deque<tf::Vector3> queue(static_cast<int>(delay/.02)+1,zero);
    double qualified=-1,since=-1,tail=0;bool capture_seen=false;bool judge=false;
    for(int i=0;i<3000;++i){double t=i*.02;ctl.observe(p,q,t,c,zero,zero,false);ctl.setGeometryValid(p.length()<limit);
        auto out=ctl.command(p,q,zero,q,c,t,limit<.04,judge,false,false,limit,envelope);
        capture_seen=capture_seen||out.capturing;
        assert(out.force_budget+out.torque_budget<1+1e-9&&out.torque.length()<1e-9);
        assert(out.capture_integral.length()<=.025+1e-9);
        queue.push_back(out.force);auto force=queue.front();queue.pop_front();
        for(int k=0;k<3;++k)if(std::abs(force[k])<deadband)force[k]=0;
        force+=tf::Vector3(bias,0,0);v+=force*(.02/c.mass);p+=v*.02;
        if(p.length()<.75*limit&&v.length()<.02){if(since<0)since=t;if(t-since>=1.2&&qualified<0){qualified=t;judge=true;}}
        else since=-1;
        if(judge&&t-qualified<=1.0)assert(p.length()<limit&&v.length()<.02);
        // Simulated judge holds for one second; then resume normal feedback.
        if(judge&&t-qualified>1.0)judge=false;
        if(i>2800)tail=std::max(tail,p.length());
    }
    std::cout<<"capture start="<<start<<" bias="<<bias<<" deadband="<<deadband<<" delay="<<delay<<" limit="<<limit<<" qualified="<<qualified<<" tail="<<tail<<std::endl;
    assert(capture_seen&&qualified>=0&&qualified<20&&tail<limit);
}
void independentAngularCorrection(){
    Config c;Controller ctl;flight_envelope::Envelope map;tf::Vector3 zero(0,0,0);tf::Quaternion q;
    for(int i=0;i<30;++i){double t=i*.02;q=rotation(tf::Vector3(0,0,.1*t));ctl.observe(zero,q,t,c,zero,zero,false);}
    auto out=ctl.command(zero,q,zero,q,c,.60,false,false,false,false,.04,map);
    assert(out.force.length()<1e-8&&out.torque.length()>0);
}
void phaseAndWindup(){
    Config c;RobotState s;s.valid=true;s.position=tf::Vector3(.05,0,0);
    TerminalCapture capture;
    auto out=capture.control(s,tf::Vector3(0,0,0),c,.04,false,false,0,.02);
    assert(out.capturing&&out.velocity.x()<0&&out.force.x()<-.03);
    capture.antiWindup(out.force,tf::Vector3(0,0,0),-s.position);assert(capture.integral().length()==0);
    out=capture.control(s,tf::Vector3(0,0,0),c,.04,false,false,3,.02);assert(out.stalled);
    s.position=tf::Vector3(.02,0,0);out=capture.control(s,tf::Vector3(0,0,0),c,.04,true,false,4,.02);
    assert(!out.capturing&&out.velocity.length()==0);
    auto saved=capture.integral();out=capture.control(s,tf::Vector3(0,0,0),c,.04,true,true,4.1,.02);
    assert(!out.capturing&&(capture.integral()-saved).length()==0);
    capture.reset();assert(capture.integral().length()==0);
}
int main(){budgets();phaseAndWindup();independentAngularCorrection();
    for(double start:{.045,.05})for(double delay:{.1,.3}){
        capture(start,.016,0,delay);capture(start,0,.018,delay);
    }
    capture(.05,.016,0,.30,.03);capture(.05,0,.018,.30,.03);
    std::cout<<"Stabilization regression tests passed (hypothetical disturbances, not Gazebo).\n";
}
