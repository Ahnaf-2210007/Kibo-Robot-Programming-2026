#pragma once
#include "robot_state.h"
namespace wrench_control {
enum class Mode {Initialize,Accelerate,Cruise,Brake,Approach,Capture,Hold,Judge,Recover,Emergency};
inline const char* modeName(Mode m){switch(m){case Mode::Initialize:return "INITIALIZE";case Mode::Accelerate:return "ACCELERATE";case Mode::Cruise:return "CRUISE";case Mode::Brake:return "BRAKE";case Mode::Approach:return "APPROACH";case Mode::Capture:return "CAPTURE";case Mode::Hold:return "HOLD";case Mode::Judge:return "JUDGE";case Mode::Recover:return "RECOVER";default:return "EMERGENCY";}}
class StateMachine {
    Mode mode_=Mode::Initialize;double since_=-1;unsigned count_=0;const char* reason_="startup";
public:
    void update(Mode desired,double now,double dwell,bool safety,const char* reason){if(desired!=mode_&&(safety||since_<0||now-since_>=dwell)){mode_=desired;since_=now;reason_=reason;++count_;}}
    Mode mode()const{return mode_;}unsigned transitions()const{return count_;}const char* reason()const{return reason_;}
};
}
