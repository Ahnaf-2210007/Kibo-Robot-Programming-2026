#pragma once
#include <algorithm>
#include <cmath>
#include <map>
#include <vector>
namespace mission_policy {
struct LegBudget {
    bool feasible=false;
    double required=0,total=0,motion=0,capture=0,judge=0;
};
inline LegBudget allocate(double expected_motion,double redirect,double capture,double judge,
                          double margin,double available,double motion_timeout){
    LegBudget b;
    for(double x:{expected_motion,redirect,capture,judge,margin,motion_timeout})
        if(!std::isfinite(x)||x<0)return b;
    b.motion=expected_motion+redirect;b.capture=capture;b.judge=judge;
    b.required=b.motion+capture+judge+margin;
    if(!std::isfinite(available)||available<b.required||motion_timeout<b.motion||b.required<=0)return b;
    b.total=std::min(available,std::min(motion_timeout,b.motion*1.4+3)+capture+judge+margin);
    b.motion=b.total-capture-judge-margin;
    b.feasible=b.motion>=expected_motion+redirect&&b.motion>=0;
    return b;
}
inline int shortestFeasible(const std::vector<LegBudget>& budgets){
    int selected=-1;
    for(size_t i=0;i<budgets.size();++i)
        if(budgets[i].feasible&&(selected<0||budgets[i].required<budgets[selected].required))selected=static_cast<int>(i);
    return selected;
}
struct Attempt {unsigned failures=0,progress_epoch=0;double distance=0;};
class RetryLedger {
    std::map<int,Attempt> failed_;
public:
    bool eligible(int id,unsigned completed,double distance)const{
        auto it=failed_.find(id);if(it==failed_.end())return true;
        const auto& f=it->second;
        // One reconsideration only, after a scored checkpoint and a materially
        // different approach. Never clear the entire failed set and cycle.
        return f.failures<2&&completed>f.progress_epoch&&distance<f.distance*.75;
    }
    void failed(int id,unsigned completed,double distance){auto& f=failed_[id];++f.failures;f.progress_epoch=completed;f.distance=distance;}
    unsigned failures(int id)const{auto it=failed_.find(id);return it==failed_.end()?0:it->second.failures;}
};
}
