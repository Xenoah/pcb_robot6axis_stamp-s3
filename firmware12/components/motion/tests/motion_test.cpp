#include "motion.hpp"
#include "../geom.hpp"

#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <random>
#include <string>
#include <string_view>

namespace {
using namespace mr6;
int checks=0;
#define CHECK(x) do{++checks;if(!(x)){std::cerr<<"FAILED "<<__LINE__<<" " #x<<"\n";std::exit(1);}}while(0)
constexpr double ms=.010;
bool close(double a,double b,double tol=1e-6){return std::abs(a-b)<tol;}
bool equal(Axes a,Axes b,double tol=1e-7){for(int i=0;i<6;++i)if(!close(a[i],b[i],tol))return false;return true;}
void to_stop(Controller& c,uint32_t di=0,int limit=10000) {
    for(int i=0;i<limit&&c.state()==Controller::State::Running;++i)c.tick(ms,di);
    if(c.state()==Controller::State::Running){std::cerr<<"still running at line "<<c.line()<<"\n";std::exit(1);}
}
double seg_error(const Pose& a,const Pose& b,const Pose& p){
    double dot=0,sq=0;
    for(int i=0;i<3;++i){dot+=(p[i]-a[i])*(b[i]-a[i]);sq+=std::pow(b[i]-a[i],2);}
    const double s=sq>0?std::clamp(dot/sq,0.,1.):0;
    double dist=0;
    for(int i=0;i<3;++i)dist+=std::pow(p[i]-(a[i]+s*(b[i]-a[i])),2);
    return std::sqrt(dist);
}
void test_kinematics() {
    const auto cfg=default_config();
    CHECK(valid_config(cfg));
    Axes zero{},angle{4,8,10,3,-2,5},out{};
    auto f=mr6::geo::frame(cfg,angle);
    auto from_rpy=mr6::geo::from_pose(fk(cfg,angle));
    CHECK(mr6::geo::separation(f,from_rpy)<1e-9);
    CHECK(mr6::geo::rotation_deg(f,from_rpy)<1e-8);
    std::string e;
    CHECK(ik(cfg,fk(cfg,angle),zero,out,e));
    CHECK(equal(angle,out,.22));
    CHECK(e.empty());
    auto pitch90=mr6::geo::from_pose({0,0,0,30,90,45});
    CHECK(mr6::geo::rotation_deg(pitch90,mr6::geo::from_pose(mr6::geo::to_pose(pitch90)))<1e-8);
    const Pose p{1,2,3,0,0,90};
    auto world=offset_pose(p,0,5,false);
    auto tool=offset_pose(p,0,5,true);
    CHECK(close(world[0],6)&&close(world[1],2));
    CHECK(close(tool[0],1)&&close(tool[1],7));
    auto roll_tool=offset_pose(p,3,25,true);
    CHECK(close(roll_tool[3],25)&&close(roll_tool[4],0)&&close(roll_tool[5],90));
    auto roll_base=offset_pose(p,3,25,false);
    CHECK(close(roll_base[3],0)&&close(roll_base[4],-25)&&close(roll_base[5],90));

    auto rev=cfg;rev[1].direction=-1.;
    Axes seeded{-1,2,3,4,5,6},goal{1,4,4,4,5,6};
    CHECK(ik(rev,fk(rev,goal),seeded,out,e)&&equal(goal,out,.24));
    rev[0].direction=0;
    CHECK(!ik(rev,fk(cfg,goal),seeded,out,e));
    const Axes singular{0,0,0,0,-25,0};
    CHECK(!ik(cfg,fk(cfg,singular),singular,out,e));
    CHECK(e.find("SINGULAR")!=std::string::npos);
    CHECK(!ik(cfg,{9999,0,0,0,0,0},zero,out,e)&&e=="IK_OUT_OF_REACH");
    CHECK(!ik(cfg,{std::nan(""),0,0,0,0,0},zero,out,e));
    auto seed_bad=zero; seed_bad[4]=-500;
    CHECK(!ik(cfg,fk(cfg,angle),seed_bad,out,e));

    std::mt19937 rng(20261211);
    std::uniform_real_distribution<double> target(-10,10),delta(-4,4);
    for(int n=0;n<100;++n) {
        for(int j=0;j<6;++j){goal[j]=target(rng);seeded[j]=goal[j]+delta(rng);}
        CHECK(ik(cfg,fk(cfg,goal),seeded,out,e));
        CHECK(mr6::geo::separation(mr6::geo::frame(cfg,goal),mr6::geo::frame(cfg,out))<=.061);
        CHECK(mr6::geo::rotation_deg(mr6::geo::frame(cfg,goal),mr6::geo::frame(cfg,out))<=.061);
    }
}

void test_joint() {
    std::string e;
    for(Profile law:{Profile::Trapezoid,Profile::SCurve}) {
        Controller m;m.set_profile(law);
        const Axes end{32,-15,5,-22,3,40};
        CHECK(!m.jog_joint({60.01,0,0,0,0,0},100,e));
        CHECK(!m.jog_joint(end,std::nan(""),e));
        CHECK(m.jog_joint(end,30,e));
        CHECK(!m.reset_position(Axes{},e));
        const auto cfg=m.config();
        Axes last=m.axes();
        for(int t=0;t<1300&&m.state()==Controller::State::Running;++t){
            m.tick(ms,0);
            for(unsigned j=0;j<6;++j){
                CHECK(std::abs(m.axes()[j]-last[j]) <= cfg[j].deg_s*.3*ms+1e-8);
                CHECK(m.axes()[j]>=std::min(0.,end[j])-1e-9);
                CHECK(m.axes()[j]<=std::max(0.,end[j])+1e-9);
            }
            last=m.axes();
        }
        CHECK(m.state()==Controller::State::Idle&&equal(m.axes(),end));
        CHECK(m.jog_joint(Axes{},100,e));
        for(int i=0;i<15;++i)m.tick(ms,0);
        auto mid=m.axes();
        CHECK(m.pause());
        for(int i=0;i<100;++i)m.tick(ms,0);
        CHECK(equal(m.axes(),mid));
        CHECK(m.resume());
        m.set_override(0);
        for(int i=0;i<100;++i)m.tick(ms,0);
        CHECK(equal(m.axes(),mid));
        m.set_override(30);
        auto c=mid;
        m.tick(3,0); // catch-up is bounded to max_dt
        CHECK(std::abs(m.axes()[0]-c[0])<=cfg[0].deg_s*.3*.05);
        m.stop();
        CHECK(!m.resume());
        CHECK(m.state()==Controller::State::Idle);
    }
}

void test_linear() {
    for(Profile law:{Profile::Trapezoid,Profile::SCurve}) {
        Controller m;m.set_profile(law);
        std::string e;
        const auto a=m.pose(),b=fk(m.config(),{5,7,8,3,7,-4});
        const auto start_time=std::chrono::steady_clock::now();
        CHECK(m.jog_pose(b,15,e));
        const auto elapsed=std::chrono::duration<double,std::milli>(
            std::chrono::steady_clock::now()-start_time).count();
        double worst=0,max_v=0,max_tcp_v=0;auto last=m.axes();auto last_p=m.pose();
        for(int t=0;t<3000&&m.state()==Controller::State::Running;++t) {
            m.tick(ms,0);
            const auto p=m.pose();
            worst=std::max(worst,seg_error(a,b,p));
            max_tcp_v=std::max(max_tcp_v,mr6::geo::separation(mr6::geo::from_pose(p),mr6::geo::from_pose(last_p))/ms);
            for(unsigned j=0;j<6;++j)max_v=std::max(max_v,std::abs(m.axes()[j]-last[j])/ms/m.config()[j].deg_s);
            last=m.axes();last_p=p;
        }
        CHECK(m.state()==Controller::State::Idle);
        CHECK(worst<=.41);
        CHECK(max_v<=1.001);
        CHECK(max_tcp_v<=15.001);
        CHECK(geo::separation(geo::from_pose(b),geo::from_pose(m.pose()))<.061);
        CHECK(geo::rotation_deg(geo::from_pose(b),geo::from_pose(m.pose()))<.061);
        const Axes old=m.axes();
        CHECK(!m.jog_pose({9999,0,0,0,0,0},10,e));
        CHECK(equal(m.axes(),old)&&m.state()==Controller::State::Idle);
        const Axes singular{0,0,0,0,-25,0};
        CHECK(m.reset_position(singular,e));
        CHECK(!m.jog_pose(b,25,e));
        CHECK(e.find("SINGULAR")!=std::string::npos);
        CHECK(equal(m.axes(),singular));
        std::cout<<"LIN "<<profile_name(law)<<": observed commanded cross-track "<<worst<<" mm, max Cartesian "<<max_tcp_v<<" mm/s; host preflight "<<elapsed<<" ms\n";
    }
}

void test_path_edges() {
    Controller m;std::string e;
    auto cfg=m.config();
    const Axes q0{},q1{0.5,0,0,0,0,0};
    // Choose a base offset that puts the test pose just below +180 deg yaw.
    const double yaw=fk(cfg,q0)[5];
    cfg[0].offset=179.75-yaw;
    CHECK(m.configure(cfg,e));
    const auto start=m.pose(),end=fk(cfg,q1);
    CHECK(start[5]>179.5&&end[5]<-179.5);
    CHECK(close(geo::rotation_deg(geo::from_pose(start),geo::from_pose(end)),.5,.0001));
    auto old=geo::from_pose(start);
    const auto start_time=std::chrono::steady_clock::now();
    CHECK(m.jog_pose(end,10,e));
    const auto ms_plan=std::chrono::duration<double,std::milli>(
        std::chrono::steady_clock::now()-start_time).count();
    bool wrapped=false; double worst_pose_step=0;
    auto before=m.axes();
    for(int t=0;t<800&&m.state()==Controller::State::Running;++t){
        const auto prev=m.pose()[5];
        m.tick(ms,0);
        const auto p=m.pose();
        wrapped|=prev>170&&p[5]<-170;
        auto next=geo::from_pose(p);
        worst_pose_step=std::max(worst_pose_step,geo::rotation_deg(old,next));
        old=next;
        for(unsigned i=0;i<6;++i)CHECK(std::abs(m.axes()[i]-before[i])<=cfg[i].deg_s*ms+1e-7);
        before=m.axes();
    }
    CHECK(wrapped&&worst_pose_step<.28);
    CHECK(m.state()==Controller::State::Idle&&equal(m.axes(),q1,.22));

    const Axes real_start{0,0,0,0,-21,0};
    const Axes across{0,0,0,0,-29,0};
    CHECK(m.reset_position(real_start,e));
    // Standard DH wrist q5=0 is commanded -25 deg; crossing q5=0 partway
    // through this path must reject or return a genuinely continuous path
    // that obeys the configured singular threshold. This fixture is rejected.
    CHECK(!m.jog_pose(fk(cfg,across),12,e));
    CHECK(e.find("SINGULAR")!=std::string::npos||e.find("NO_CONVERGENCE")!=std::string::npos);
    CHECK(m.state()==Controller::State::Idle&&equal(m.axes(),real_start));

    CHECK(m.reset_position(q0,e));
    int checks_before_cancel=4;
    auto predicate=[](void* p){return --*static_cast<int*>(p)>0;};
    m.set_preflight_guard(predicate,&checks_before_cancel);
    CHECK(!m.jog_pose(end,10,e)&&e=="LINE_PREFLIGHT_ABORTED");
    CHECK(m.state()==Controller::State::Idle&&equal(m.axes(),q0));
    m.set_preflight_guard(nullptr);
    std::cout<<"Yaw wrap: largest command-pose step "<<worst_pose_step
             <<" deg; host preflight "<<ms_plan<<" ms (not ESP timing)\n";
}

void test_interpreter() {
    std::string e;
    Controller m;
    Points points{{1,{4,5,6,-2,3,1}}, {2,{7,8,9,1,2,3}}};
    const std::string good="# comment\n  j p[1] 30% fine\nwait .10 \nDo[1] = oN\n WAIT  DI[16]=ON\nJMP LBL[7]\nDO[4]=ON # skipped\n  LBL[7]\n L P[2] 30mm/s FINE\nWAIT DI[2]=OFF\nDO[1]=OFF\nEND\n";
    CHECK(m.load(good,points,e));
    CHECK(!m.load("J P[3] 30% FINE\nEND",points,e));
    CHECK(e.find("MISSING_TEACH_POINT")!=std::string::npos);
    CHECK(!m.load("LBL[1]\nLBL[1]\nEND",points,e));
    CHECK(!m.load("JMP LBL[2]\nEND",points,e));
    CHECK(!m.load("WAIT 601\nEND",points,e));
    CHECK(!m.load(" L P[2] 55mm/x FINE\nEND",points,e));
    CHECK(!m.load(" L P[2] 0mm/s FINE\nEND",points,e));
    CHECK(!m.load("J P[2] 101% FINE\nEND",points,e));
    CHECK(!m.load("WAIT 1e9\nEND",points,e));
    CHECK(!m.load("WAIT DI[17]=ON\nEND",points,e));
    CHECK(!m.load("DO[17]=ON\nEND",points,e));
    CHECK(!m.load("WAIT 1.0\n",points,e));
    CHECK(!m.load("END xyz\n",points,e));
    CHECK(!m.load("J P[1] 50% CNT\nEND",points,e));
    CHECK(!m.load("J P[1] 50% FINE\nEND",{{1,{61,0,0,0,0,0}}},e));
    CHECK(m.start(true,e)&&m.line()==2);
    to_stop(m);
    CHECK(m.state()==Controller::State::Paused&&m.line()==3);
    CHECK(equal(m.axes(),points[1]));
    CHECK(m.start(true,e));
    to_stop(m);
    CHECK(m.state()==Controller::State::Paused&&m.line()==4);
    CHECK(m.start(true,e));m.tick(ms,0);
    CHECK(m.state()==Controller::State::Paused&&m.line()==5&&m.outputs()==1);
    CHECK(m.resume());
    for(int i=0;i<120;++i)m.tick(ms,0);
    CHECK(m.state()==Controller::State::Running&&m.line()==5&&m.outputs()==1);
    m.tick(ms,uint32_t{1}<<15);
    CHECK(m.line()==6);
    m.tick(ms,0);
    CHECK(m.line()==8&&m.outputs()==1);
    to_stop(m);
    CHECK(m.state()==Controller::State::Idle&&m.outputs()==0&&m.line()==0);
    CHECK(geo::separation(geo::from_pose(m.pose()),geo::from_pose(fk(m.config(),points[2])))<.061);

    CHECK(m.load("DO[1]=ON\nLBL[3]\nJMP LBL[3]\nEND",{},e));
    CHECK(m.start(false,e));
    to_stop(m,0,4200);
    CHECK(m.state()==Controller::State::Fault&&m.error()=="PROGRAM_INSTRUCTION_BUDGET"&&m.outputs()==0);
    CHECK(!m.resume());
    m.stop();
    CHECK(m.state()==Controller::State::Idle&&m.line()==0&&m.error().empty());
    CHECK(m.load("DO[3]=ON\nWAIT DI[1]=ON\nEND",{},e)&&m.start(false,e));
    to_stop(m,0,31000);
    CHECK(m.error()=="WAIT_DI_TIMEOUT"&&m.outputs()==0);
    m.stop();
    CHECK(m.load("DO[1]=ON\nWAIT 15.0\nEND",{},e)&&m.start(false,e));
    m.tick(ms,0);CHECK(m.outputs()==1);m.stop();CHECK(m.outputs()==0&&!m.resume());
}
}

int main() {
    test_kinematics();
    test_joint();
    test_linear();
    test_path_edges();
    test_interpreter();
    std::cout<<"passed "<<checks<<" assertions (simulation only)\n";
}
