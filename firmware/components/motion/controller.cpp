#include "geom.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace mr6 {
namespace {
constexpr std::size_t max_instructions = 256;
constexpr std::size_t max_executed = 4096;
constexpr int max_id = 999;
constexpr double wait_input_seconds = 300;
constexpr double max_dt = 0.050;
struct Law { double velocity, acceleration, jerk; };
Law law(Profile profile) noexcept {
    return profile==Profile::SCurve?Law{1.875,5.773502692,60}:Law{4./3,16./3,0};
}
double fraction(Profile p,double u) noexcept {
    u=std::clamp(u,0.,1.);
    if(p==Profile::SCurve) return ((6*u-15)*u+10)*u*u*u; // quintic, zero endpoint v/a
    constexpr double r=.25,k=1/(1-r);
    if(u<r)return k*u*u/(2*r);
    if(u>1-r)return 1-k*(1-u)*(1-u)/(2*r);
    return k*(u-r/2);
}
double duration(Axes dq, Profile p, const Config& cfg,double factor) {
    const auto l=law(p);
    double t=.04;
    for(unsigned i=0;i<6;++i) {
        const double v=cfg[i].deg_s*factor;
        const double a=v*2, j=v*8; // conservative provisional 0.5 s velocity ramp; calibrate on bench
        const double d=std::abs(dq[i]);
        t=std::max({t,d*l.velocity/v,std::sqrt(d*l.acceleration/a)});
        if(p==Profile::SCurve)t=std::max(t,std::cbrt(d*l.jerk/j));
    }
    return t;
}

struct Cubic {
    double a,b,c,d;
    double value(double t) const {return ((a*t+b)*t+c)*t+d;}
    double dq(double t) const {return (3*a*t+2*b)*t+c;}
    double max_dq() const {
        double out=std::max(std::abs(dq(0)),std::abs(dq(1)));
        if(std::abs(a)>1e-14) {
            const double t=-b/(3*a);
            if(t>0&&t<1)out=std::max(out,std::abs(dq(t)));
        }
        return out;
    }
    double max_ddq() const {return std::max(std::abs(2*b),std::abs(6*a+2*b));}
};
double tangent(const std::vector<Axes>& path,std::size_t i,std::size_t j) {
    if(i==0)return path[1][j]-path[0][j];
    if(i==path.size()-1)return path[i][j]-path[i-1][j];
    const double k=path[i][j]-path[i-1][j],l=path[i+1][j]-path[i][j];
    return k*l<=0?0:2*k*l/(k+l); // monotone uniform Hermite tangent
}
Cubic cubic(const std::vector<Axes>& path,std::size_t i,std::size_t j) {
    const double a=path[i][j],b=path[i+1][j];
    const double m=tangent(path,i,j),n=tangent(path,i+1,j);
    return {2*a-2*b+m+n,-3*a+3*b-2*m-n,m,a};
}
Axes sample(const std::vector<Axes>& path,double s) {
    if(s<=0)return path.front();
    if(s>=1)return path.back();
    const double u=s*(path.size()-1);
    const std::size_t i=std::min(static_cast<std::size_t>(u),path.size()-2);
    Axes q{};
    for(std::size_t j=0;j<q.size();++j) {
        const double a=path[i][j],b=path[i+1][j];
        q[j]=std::clamp(cubic(path,i,j).value(u-i),std::min(a,b),std::max(a,b));
    }
    return q;
}

bool space(char c){return c==' '||c=='\t'||c=='\r';}
char upper(char c){return c>='a'&&c<='z'?static_cast<char>(c-'a'+'A'):c;}
struct Lex {
    std::string_view s;
    void trim(){while(!s.empty()&&space(s.front()))s.remove_prefix(1);}
    bool word(std::string_view w) {
        trim();
        if(s.size()<w.size())return false;
        for(std::size_t i=0;i<w.size();++i)if(upper(s[i])!=upper(w[i]))return false;
        s.remove_prefix(w.size());return true;
    }
    bool separator(){return !s.empty()&&space(s.front());}
    bool end(){trim();return s.empty();}
    bool positive_int(int& n) {
        trim();
        std::size_t i=0;
        n=0;
        while(i<s.size()&&s[i]>='0'&&s[i]<='9') {
            n=n*10+(s[i]-'0');++i;
            if(n>max_id)return false;
        }
        if(i==0||n<1)return false;
        s.remove_prefix(i);return true;
    }
    bool bracket(std::string_view prefix,int& n) {
        return word(prefix)&&word("[")&&positive_int(n)&&word("]");
    }
    bool number(double& x,double ceiling) {
        trim();std::size_t i=0;
        x=0;
        while(i<s.size()&&s[i]>='0'&&s[i]<='9') {
            x=x*10+(s[i]-'0');++i;
            if(x>ceiling)return false;
        }
        bool digit=i!=0;
        if(i<s.size()&&s[i]=='.') {
            ++i;double scale=.1;
            while(i<s.size()&&s[i]>='0'&&s[i]<='9') {
                digit=true;
                x+=(s[i]-'0')*scale;scale*=.1;++i;
            }
        }
        if(!digit||x>ceiling)return false;
        s.remove_prefix(i);return true;
    }
    bool level(bool& high) {
        if(word("ON")){high=true;return true;}
        if(word("OFF")){high=false;return true;}
        return false;
    }
};
}

bool Controller::configure(const Config& cfg,std::string& why) {
    if(state_!=State::Idle){why="CONFIG_REQUIRES_IDLE";return false;}
    if(!valid_config(cfg)||!within_limits(cfg,q_)){why="BAD_CONFIG_OR_CURRENT_AXES";return false;}
    for(const auto& it:points_)if(!within_limits(cfg,it.second)){why="CONFIG_EXCLUDES_EXISTING_TEACH_POINT";return false;}
    cfg_=cfg;why.clear();return true;
}
bool Controller::reset_position(const Axes& q,std::string& why) {
    if(state_!=State::Idle){why="RESET_REQUIRES_IDLE";return false;}
    if(!within_limits(cfg_,q)){why="JOINT_LIMIT";return false;}
    q_=q;why.clear();return true;
}
bool Controller::load(std::string_view code,const Points& points,std::string& why) {
    if(state_!=State::Idle){why="LOAD_REQUIRES_IDLE";return false;}
    if(code.size()>24576||points.size()>256){why="PROGRAM_TOO_LARGE";return false;}
    for(const auto& it:points)
        if(it.first<1||it.first>max_id||!within_limits(cfg_,it.second)){
            why="INVALID_TEACH_POINT "+std::to_string(it.first);return false;
        }
    std::vector<Instruction> compiled;
    std::map<int,std::size_t> labels;
    std::size_t line_no=0;
    bool has_end=false;
    while(!code.empty()){
        ++line_no;
        const auto nl=code.find('\n');
        auto line=code.substr(0,nl);
        if(nl==std::string_view::npos)code={};else code.remove_prefix(nl+1);
        line=line.substr(0,line.find_first_of("#;"));
        Lex lex{line};
        if(lex.end())continue;
        const auto fail=[&](std::string_view err){why="L"+std::to_string(line_no)+" "+std::string(err);return false;};
        if(line.size()>150||compiled.size()>=max_instructions)return fail("PROGRAM_TOO_LARGE");
        Instruction c{};
        c.line=line_no;
        if(lex.word("JMP")){
            c.op=Op::Jump;
            if(!lex.separator()||!lex.bracket("LBL",c.arg)||!lex.end())return fail("EXPECTED_JMP_LBL");
        } else if(lex.word("J")){
            c.op=Op::J;
            if(!lex.separator()||!lex.bracket("P",c.arg)||!lex.separator()||
               !lex.number(c.value,100)||c.value<1||!lex.word("%")||!lex.separator()||
               !lex.word("FINE")||!lex.end()) return fail("EXPECTED_J_POINT_PERCENT_FINE");
            if(points.find(c.arg)==points.end())return fail("MISSING_TEACH_POINT");
        } else if(lex.s.front()=='L'||lex.s.front()=='l') {
            if(lex.word("LBL")){
                c.op=Op::Label;
                if(!lex.word("[")||!lex.positive_int(c.arg)||!lex.word("]")||!lex.end())
                    return fail("EXPECTED_LABEL");
                if(!labels.emplace(c.arg,compiled.size()).second)return fail("DUPLICATE_LABEL");
            } else {
                c.op=Op::L;
                if(!lex.word("L")||!lex.separator()||
                   !lex.bracket("P",c.arg)||!lex.separator()||
                   !lex.number(c.value,150)||c.value<1||!lex.word("MM/S")||!lex.separator()||
                   !lex.word("FINE")||!lex.end())return fail("EXPECTED_L_POINT_MM_PER_S_FINE");
                if(points.find(c.arg)==points.end())return fail("MISSING_TEACH_POINT");
            }
        } else if(lex.word("WAIT")){
            if(!lex.separator())return fail("EXPECTED_WAIT_ARG");
            auto arg=lex;
            if(arg.bracket("DI",c.arg)){
                c.op=Op::WaitIn;
                if(c.arg>16||!arg.word("=")||!arg.level(c.level)||!arg.end())
                    return fail("INVALID_DI_WAIT");
            } else {
                c.op=Op::Wait;
                if(!lex.number(c.value,600)||!lex.end())return fail("INVALID_WAIT_SECONDS");
            }
        } else if(lex.bracket("DO",c.arg)){
            c.op=Op::Out;
            if(c.arg>16||!lex.word("=")||!lex.level(c.level)||!lex.end())
                return fail("INVALID_DO");
        } else if(lex.word("END")&&lex.end()){
            c.op=Op::End;has_end=true;
        } else {
            return fail("UNKNOWN_INSTRUCTION");
        }
        compiled.push_back(c);
    }
    if(!has_end){why="MISSING_END";return false;}
    for(const auto& c:compiled)if(c.op==Op::Jump&&labels.find(c.arg)==labels.end()){
        why="L"+std::to_string(c.line)+" MISSING_JUMP_LABEL";return false;
    }
    program_=std::move(compiled);
    labels_=std::move(labels);
    points_=points;
    why.clear();return true;
}
bool Controller::start(bool step,std::string& why) {
    if(state_==State::Paused&&in_program_){
        step_=step;state_=State::Running;why.clear();return true;
    }
    if(state_!=State::Idle||program_.empty()){why="START_REQUIRES_IDLE_AND_VALID_PROGRAM";return false;}
    step_=step;in_program_=true;state_=State::Running;
    wait_remaining_=-1;wait_input_elapsed_=0;outputs_=0;pc_=0;executed_=0;
    why.clear();return true;
}
bool Controller::pause() noexcept {
    if(state_!=State::Running)return false;
    state_=State::Paused;
    return true;
}
bool Controller::resume() noexcept {
    if(state_!=State::Paused)return false;
    step_=false;state_=State::Running;
    return true;
}
void Controller::stop() noexcept {
    plan_.q.clear();plan_.time=0;plan_.seconds=0;in_program_=false;step_=false;
    wait_remaining_=-1;wait_input_elapsed_=0;outputs_=0;pc_=0;executed_=0;
    state_=State::Idle;error_.clear();
}
std::size_t Controller::line() const noexcept {
    return in_program_&&pc_<program_.size()?program_[pc_].line:0;
}
void Controller::set_override(double percent) noexcept {
    if(std::isfinite(percent))override_=std::clamp(percent,0.,100.)/100.;
}
bool Controller::jog_joint(const Axes& q,double percent,std::string& why) {
    if(state_!=State::Idle){why="JOG_REQUIRES_IDLE";return false;}
    if(!joint_plan(q,percent,why))return false;
    state_=State::Running;in_program_=false;
    return true;
}
bool Controller::jog_pose(const Pose& p,double mm_s,std::string& why) {
    if(state_!=State::Idle){why="JOG_REQUIRES_IDLE";return false;}
    for(double v:p)if(!std::isfinite(v)||std::abs(v)>10000){why="INVALID_POSE";return false;}
    if(!linear_plan(p,mm_s,why))return false;
    state_=State::Running;in_program_=false;
    return true;
}
bool Controller::joint_plan(const Axes& q,double percent,std::string& why) {
    if(!within_limits(cfg_,q)){why="JOINT_LIMIT";return false;}
    if(!std::isfinite(percent)||percent<1||percent>100){why="INVALID_J_SPEED_PERCENT";return false;}
    Axes diff{};
    for(unsigned i=0;i<6;++i)diff[i]=q[i]-q_[i];
    plan_.q={q_,q};
    plan_.seconds=duration(diff,profile_,cfg_,percent/100);
    plan_.profile=profile_;plan_.time=0;applied_override_=override_;
    why.clear();return true;
}
bool Controller::linear_plan(const Pose& p,double mm_s,std::string& why) {
    if(!std::isfinite(mm_s)||mm_s<1||mm_s>150){why="INVALID_L_SPEED_MM_S";return false;}
    const auto start=geo::frame(cfg_,q_),target=geo::from_pose(p);
    const double distance=geo::separation(start,target),rot=geo::rotation_deg(start,target);
    Axes first{};
    if(!geo::inverse(cfg_,start,q_,first,why,check_,check_ctx_)){
        if(why!="LINE_PREFLIGHT_ABORTED")why="LINE_START_"+why;
        return false;
    }
    const int start_branch=geo::branch(cfg_,q_);
    if(start_branch==0){why="LINE_START_IK_SINGULAR_OR_ILL_CONDITIONED";return false;}
    auto intervals=static_cast<std::size_t>(std::max({4.,std::ceil(distance/1.8),std::ceil(rot/1.8)}));
    if(intervals>Plan::MaxIntervals){why="LINE_TOO_LONG_SPLIT_MOVE";return false;}
    for(;;intervals=std::min(intervals*2,Plan::MaxIntervals)) {
        std::vector<Axes> path;path.reserve(intervals+1);path.push_back(q_);
        for(std::size_t i=1;i<=intervals;++i) {
            Axes solution{};
            const auto step=geo::lerp(start,target,double(i)/intervals);
            if(!geo::inverse(cfg_,step,path.back(),solution,why,check_,check_ctx_)){
                if(why!="LINE_PREFLIGHT_ABORTED")why="LINE_AT_KNOT_"+std::to_string(i)+" "+why;
                return false;
            }
            for(unsigned j=0;j<6;++j)if(std::abs(solution[j]-path.back()[j])>9) {
                why="LINE_IK_BRANCH_OR_SINGULAR";return false;
            }
            path.push_back(solution);
        }
        double peak_cart_step=distance,peak_cart_rot=rot;
        bool mismatch=false;
        for(std::size_t i=0;i<intervals&&!mismatch;++i) {
            if(check_&&!check_(check_ctx_)){why="LINE_PREFLIGHT_ABORTED";return false;}
            auto previous=geo::frame(cfg_,path[i]);
            for(unsigned quarter=1;quarter<=4;++quarter) {
                const double s=(i+quarter*.25)/intervals;
                const auto q=sample(path,s);
                if(geo::branch(cfg_,q)!=start_branch){why="LINE_IK_BRANCH_OR_SINGULAR";return false;}
                const auto f=geo::frame(cfg_,q);
                const auto expected=geo::lerp(start,target,s);
                if(geo::separation(f,expected)>.40||geo::rotation_deg(f,expected)>.30){mismatch=true;break;}
                peak_cart_step=std::max(peak_cart_step,geo::separation(previous,f)*intervals*4);
                peak_cart_rot=std::max(peak_cart_rot,geo::rotation_deg(previous,f)*intervals*4);
                previous=f;
            }
        }
        if(mismatch) {
            if(intervals==Plan::MaxIntervals) {why="LINE_INTERPOLATION_TOLERANCE";return false;}
            continue;
        }

        const auto l=law(profile_);
        // Use measured path variation per sampled quarter plus 10% reserve.
        // Spatial continuous error & actual loaded servo speed are not asserted by this check.
        double t=std::max({.04,1.10*peak_cart_step*l.velocity/mm_s,1.10*peak_cart_rot*l.velocity/45.});
        for(std::size_t i=0;i<intervals;++i)for(unsigned j=0;j<6;++j) {
            const auto c=cubic(path,i,j);
            const auto v=c.max_dq()*intervals;
            const auto acc=c.max_ddq()*intervals*intervals;
            t=std::max(t,v*l.velocity/cfg_[j].deg_s);
            t=std::max(t,std::sqrt((acc*l.velocity*l.velocity+v*l.acceleration)/(2*cfg_[j].deg_s)));
        }
        if(check_&&!check_(check_ctx_)){why="LINE_PREFLIGHT_ABORTED";return false;}
        plan_.q=std::move(path);plan_.seconds=t;plan_.profile=profile_;plan_.time=0;applied_override_=override_;
        why.clear();return true;
    }
}
void Controller::finish_instruction(std::size_t next) noexcept {
    pc_=next;wait_remaining_=-1;wait_input_elapsed_=0;
    ++executed_;
    if(step_)state_=State::Paused;
}
void Controller::fault(std::string_view why) {
    // Retain offending line for diagnostics; discard queued targets and outputs.
    plan_.q.clear();plan_.time=0;plan_.seconds=0;outputs_=0;
    state_=State::Fault;error_=why;
}
void Controller::tick(double dt,uint32_t di) {
    if(state_!=State::Running||!std::isfinite(dt)||dt<=0)return;
    dt=std::min(dt,max_dt);
    if(!plan_.q.empty()) {
        if(override_==0.) {
            applied_override_=0.; // immediate hold; software stop and hard cutoff are separate
        } else {
            // Absolute acceleration/jerk bounds are for constant override.
            applied_override_+=std::clamp(override_-applied_override_,-dt,dt);
        }
        plan_.time+=dt*applied_override_;
        if(plan_.time>=plan_.seconds){
            q_=plan_.q.back();plan_.q.clear();
            if(in_program_)finish_instruction(pc_+1);
            else state_=State::Idle;
        } else {
            q_=sample(plan_.q,fraction(plan_.profile,plan_.time/plan_.seconds));
        }
        return;
    }
    if(!in_program_) {state_=State::Idle;return;}
    if(executed_>=max_executed){fault("PROGRAM_INSTRUCTION_BUDGET");return;}
    if(pc_>=program_.size()){fault("PROGRAM_NO_REACHABLE_END");return;}
    const auto c=program_[pc_];
    std::string why;
    switch(c.op) {
        case Op::J:
        case Op::L: {
            const auto point=points_.find(c.arg);
            if(point==points_.end()){fault("MISSING_TEACH_POINT");break;}
            const bool ok=c.op==Op::J
                ?joint_plan(point->second,c.value,why)
                :linear_plan(fk(cfg_,point->second),c.value,why);
            if(!ok)fault(why);
            break;
        }
        case Op::Wait:
            if(wait_remaining_<0)wait_remaining_=c.value;
            wait_remaining_-=dt;
            if(wait_remaining_<=1e-9)finish_instruction(pc_+1);
            break;
        case Op::Out: {
            const auto bit=uint32_t{1}<<(c.arg-1);
            if(c.level)outputs_|=bit;else outputs_&=~bit;
            finish_instruction(pc_+1);break;
        }
        case Op::WaitIn:
            wait_input_elapsed_+=dt;
            if((((di>>(c.arg-1))&1)!=0)==c.level)finish_instruction(pc_+1);
            else if(wait_input_elapsed_>=wait_input_seconds)fault("WAIT_DI_TIMEOUT");
            break;
        case Op::Jump: {
            const auto label=labels_.find(c.arg);
            if(label==labels_.end())fault("MISSING_JUMP_LABEL");
            else finish_instruction(label->second);
            break;
        }
        case Op::Label: finish_instruction(pc_+1);break;
        case Op::End:
            state_=State::Idle;in_program_=false;step_=false;
            wait_remaining_=-1;wait_input_elapsed_=0;outputs_=0;
            break;
    }
}

}
