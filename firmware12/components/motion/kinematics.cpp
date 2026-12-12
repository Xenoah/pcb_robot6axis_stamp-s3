#include "geom.hpp"

#include <algorithm>
#include <cmath>

namespace mr6 {
Config default_config() noexcept {
    return {{
        {0,90,70,0,-60,60,45,1},
        {85,0,0,-35,-60,60,45,1},
        {65,0,0,55,-60,60,45,1},
        {0,90,28,0,-60,60,60,1},
        {0,-90,0,25,-60,60,60,1},
        {0,0,38,0,-60,60,60,1},
    }};
}
bool valid_config(const Config& cfg) noexcept {
    for (const auto& a : cfg) {
        if (!std::isfinite(a.a)||!std::isfinite(a.d)||!std::isfinite(a.alpha)||
            !std::isfinite(a.offset)||!std::isfinite(a.min)||!std::isfinite(a.max)||
            !std::isfinite(a.deg_s)||std::abs(a.a)>1000||std::abs(a.d)>1000||
            std::abs(a.alpha)>360||std::abs(a.offset)>360||a.min < -180||
            a.max>180||a.min>=a.max||a.deg_s<1||a.deg_s>360||
            (a.direction!=1&&a.direction!=-1)) return false;
    }
    return true;
}
bool within_limits(const Config& cfg, const Axes& q) noexcept {
    for (unsigned i=0;i<6;++i)
        if (!std::isfinite(q[i])||q[i]<cfg[i].min||q[i]>cfg[i].max) return false;
    return true;
}
Pose fk(const Config& cfg,const Axes& q) noexcept { return geo::to_pose(geo::frame(cfg,q)); }
bool ik(const Config& cfg,const Pose& target,const Axes& seed,Axes& solution,std::string& error) {
    for (double v:target) if (!std::isfinite(v)||std::abs(v)>10000) { error="IK_INVALID_TARGET";return false; }
    return geo::inverse(cfg,geo::from_pose(target),seed,solution,error);
}
const char* profile_name(Profile profile) noexcept { return profile==Profile::SCurve ? "S_CURVE" : "TRAPEZOID"; }
}

namespace mr6::geo {
namespace {
constexpr R identity{{{1,0,0},{0,1,0},{0,0,1}}};
using Mat6 = std::array<Axes,6>;
constexpr double rot_weight = 65.; // mm-equivalent/rad: comparable position and orientation residuals
V add(V a,const V& b) { for(int i=0;i<3;++i)a[i]+=b[i];return a; }
V sub(V a,const V& b) { for(int i=0;i<3;++i)a[i]-=b[i];return a; }
V mul(V a,double s) { for(auto& x:a)x*=s;return a; }
double dot(const V& a,const V& b) { return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]; }
V cross(const V&a,const V&b) { return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]}; }
V mv(const R& a,const V& b) { return {dot(a[0],b),dot(a[1],b),dot(a[2],b)}; }
R mm(const R& a,const R& b) {
    R c{};
    for(int i=0;i<3;++i)for(int j=0;j<3;++j)for(int k=0;k<3;++k)c[i][j]+=a[i][k]*b[k][j];
    return c;
}
R tr(const R& a) { return {{{a[0][0],a[1][0],a[2][0]},{a[0][1],a[1][1],a[2][1]},{a[0][2],a[1][2],a[2][2]}}}; }
Quat normalize(Quat q) {
    double sum=0;
    for(auto x:q)sum+=x*x;
    if (sum<1e-20) return {1,0,0,0};
    for(auto&x:q)x/=std::sqrt(sum);
    return q;
}
R qrot(Quat q) {
    q=normalize(q);
    const double w=q[0],x=q[1],y=q[2],z=q[3];
    return {{{1-2*y*y-2*z*z,2*(x*y-z*w),2*(x*z+y*w)},
              {2*(x*y+z*w),1-2*x*x-2*z*z,2*(y*z-x*w)},
              {2*(x*z-y*w),2*(y*z+x*w),1-2*x*x-2*y*y}}};
}
V rot_vec(const R& a,const R& b) {
    auto q=to_quat(mm(a,tr(b)));
    if(q[0]<0)for(auto&x:q)x=-x;
    const double l=std::sqrt(q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
    const double k=l>1e-12?2*std::atan2(l,q[0])/l:2;
    return {k*q[1],k*q[2],k*q[3]};
}
double residual(const Frame& target,const Frame& actual,Axes& e) {
    const auto p=sub(target.p,actual.p);
    const auto r=mul(rot_vec(target.r,actual.r),rot_weight);
    e={p[0],p[1],p[2],r[0],r[1],r[2]};
    double sum=0;
    for(auto v:e)sum+=v*v;
    return sum;
}
Frame eval(const Config& cfg,const Axes& q,Mat6* jac) {
    Frame t{{0,0,0},identity};
    std::array<V,6> joint_p{},joint_z{};
    for(int i=0;i<6;++i) {
        const auto& j=cfg[i];
        const auto th=(q[i]*j.direction+j.offset)*rad;
        const auto al=j.alpha*rad;
        const double c=std::cos(th),s=std::sin(th),ca=std::cos(al),sa=std::sin(al);
        joint_p[i]=t.p;
        joint_z[i]={t.r[0][2],t.r[1][2],t.r[2][2]};
        t.p=add(t.p,mv(t.r,{j.a*c,j.a*s,j.d}));
        t.r=mm(t.r,{{{c,-s*ca,s*sa},{s,c*ca,-c*sa},{0,sa,ca}}});
    }
    if(jac) {
        for(int i=0;i<6;++i) {
            const auto p=mul(cross(joint_z[i],sub(t.p,joint_p[i])),cfg[i].direction);
            const auto r=mul(joint_z[i],rot_weight*cfg[i].direction);
            for(int j=0;j<3;++j){(*jac)[j][i]=p[j];(*jac)[j+3][i]=r[j];}
        }
    }
    return t;
}
bool solve(Mat6 m,Axes b,Axes& x,double* condition=nullptr,int* sign=nullptr) {
    double lo=1e30,hi=0;int orientation=1;
    for(int i=0;i<6;++i) {
        int row=i;
        for(int j=i+1;j<6;++j) if(std::abs(m[j][i])>std::abs(m[row][i]))row=j;
        if(i!=row){std::swap(m[i],m[row]);std::swap(b[i],b[row]);orientation=-orientation;}
        if(m[i][i]<0)orientation=-orientation;
        const double p=std::abs(m[i][i]);
        if(!std::isfinite(p)||p<1e-10){if(condition)*condition=0;return false;}
        lo=std::min(lo,p);hi=std::max(hi,p);
        for(int j=i+1;j<6;++j){
            const double f=m[j][i]/m[i][i];
            for(int k=i+1;k<6;++k)m[j][k]-=f*m[i][k];
            b[j]-=f*b[i];
        }
    }
    for(int i=5;i>=0;--i){
        double z=b[i];
        for(int j=i+1;j<6;++j)z-=m[i][j]*x[j];
        x[i]=z/m[i][i];
        if(!std::isfinite(x[i]))return false;
    }
    if(condition)*condition=lo/hi; // pivot ratio heuristic, not a calibrated condition number
    if(sign)*sign=orientation;
    return true;
}
}

Frame frame(const Config& cfg,const Axes& q) noexcept { return eval(cfg,q,nullptr); }
int branch(const Config& cfg,const Axes& q) noexcept {
    Mat6 jac{};eval(cfg,q,&jac);
    Axes tmp{};
    double pivot=0;
    int sign=0;
    return solve(jac,Axes{},tmp,&pivot,&sign)&&pivot>=0.0015 ? sign : 0;
}
Frame offset_frame(Frame f,int axis,double delta,bool tool) noexcept {
    if(axis<0||axis>5||!std::isfinite(delta))return f;
    if(axis<3){
        V movement{};movement[axis]=delta;
        f.p=add(f.p,tool?mv(f.r,movement):movement);
    } else {
        Pose e{};e[axis]=delta;
        const auto rotation=from_pose(e).r;
        f.r=tool?mm(f.r,rotation):mm(rotation,f.r);
    }
    return f;
}
Frame from_pose(const Pose& q) noexcept {
    const double r=q[3]*rad,p=q[4]*rad,y=q[5]*rad;
    const double cr=std::cos(r),sr=std::sin(r),cp=std::cos(p),sp=std::sin(p),cy=std::cos(y),sy=std::sin(y);
    return {{q[0],q[1],q[2]},{{{cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr},
                               {sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr},
                               {-sp,cp*sr,cp*cr}}}};
}
Pose to_pose(const Frame& f) noexcept {
    const auto&m=f.r;
    const double p=std::asin(std::clamp(-m[2][0],-1.,1.));
    const bool gimbal=std::abs(std::cos(p))<1e-8;
    const double r=gimbal?0:std::atan2(m[2][1],m[2][2]);
    const double y=gimbal?std::atan2(-m[0][1],m[1][1]):std::atan2(m[1][0],m[0][0]);
    return {f.p[0],f.p[1],f.p[2],r/rad,p/rad,y/rad};
}
Quat to_quat(const R& m) noexcept {
    const double trc=m[0][0]+m[1][1]+m[2][2];
    if(trc>0) {
        const double s=2*std::sqrt(trc+1);
        return normalize({s/4,(m[2][1]-m[1][2])/s,(m[0][2]-m[2][0])/s,(m[1][0]-m[0][1])/s});
    }
    unsigned i=0;
    if(m[1][1]>m[i][i])i=1;
    if(m[2][2]>m[i][i])i=2;
    const unsigned j=(i+1)%3,k=(i+2)%3;
    const double s=2*std::sqrt(std::max(1e-24,1+m[i][i]-m[j][j]-m[k][k]));
    Quat q{};
    q[0]=(m[k][j]-m[j][k])/s;q[i+1]=s/4;q[j+1]=(m[j][i]+m[i][j])/s;q[k+1]=(m[k][i]+m[i][k])/s;
    return normalize(q);
}
double separation(const Frame& a,const Frame& b) noexcept { const auto d=sub(a.p,b.p);return std::sqrt(dot(d,d)); }
double rotation_deg(const Frame& a,const Frame& b) noexcept { const auto r=rot_vec(a.r,b.r);return std::sqrt(dot(r,r))/rad; }
Frame lerp(const Frame& a,const Frame& b,double s) noexcept {
    auto x=to_quat(a.r),y=to_quat(b.r);
    double cos=0;
    for(unsigned i=0;i<4;++i)cos+=x[i]*y[i];
    if(cos<0){cos=-cos;for(auto& v:y)v=-v;}
    double wa=1-s,wb=s;
    if(cos<0.9995){
        const double th=std::acos(std::clamp(cos,0.,1.)),sen=std::sin(th);
        wa=std::sin((1-s)*th)/sen;wb=std::sin(s*th)/sen;
    }
    for(unsigned i=0;i<4;++i)x[i]=wa*x[i]+wb*y[i];
    return {add(a.p,mul(sub(b.p,a.p),s)),qrot(x)};
}
bool inverse(const Config& cfg,const Frame& target,const Axes& seed,Axes& solution,std::string& why,PreflightGuard check,void* ctx) {
    if(!valid_config(cfg)||!within_limits(cfg,seed)){why="IK_INVALID_SEED_OR_CONFIG";return false;}
    double reach=0;
    for(const auto& a:cfg)reach+=std::hypot(a.a,a.d);
    if(std::sqrt(dot(target.p,target.p))>reach+0.09){why="IK_OUT_OF_REACH";return false;}
    Axes q=seed;
    double damping=0.35;
    for(int iter=0;iter<60;++iter) {
        if(check&&!check(ctx)){why="LINE_PREFLIGHT_ABORTED";return false;}
        Mat6 jac{};
        const auto t=eval(cfg,q,&jac);
        Axes e{};
        const double before=residual(target,t,e);
        if(separation(target,t)<=0.06&&rotation_deg(target,t)<=0.06) {
            Axes tmp{};
            double pivot=0;
            if(!solve(jac,Axes{},tmp,&pivot)||pivot<0.0015){
                why="IK_SINGULAR_OR_ILL_CONDITIONED";return false;
            }
            why.clear();solution=q;return true;
        }
        Mat6 h{};
        Axes b{},dq{};
        for(int i=0;i<6;++i)for(int j=0;j<6;++j){
            b[i]+=jac[j][i]*e[j];
            for(int k=0;k<6;++k)h[i][k]+=jac[j][i]*jac[j][k];
        }
        for(int i=0;i<6;++i)h[i][i]+=damping*damping;
        if(!solve(h,b,dq)){why="IK_SINGULAR_OR_ILL_CONDITIONED";return false;}
        double maxabs=0;
        for(double v:dq)maxabs=std::max(maxabs,std::abs(v));
        bool moved=false;
        double gain=std::min(1.,12.*rad/std::max(maxabs,1e-9));
        for(int ls=0;ls<11;++ls,gain*=0.5) {
            Axes test{};
            for(int i=0;i<6;++i)test[i]=std::clamp(q[i]+gain*dq[i]/rad,cfg[i].min,cfg[i].max);
            Axes temp{};
            if(residual(target,eval(cfg,test,nullptr),temp)+1e-11<before){
                q=test;moved=true;break;
            }
        }
        if(!moved){damping*=3;if(damping>10)break;}
        else damping=std::max(0.35,damping*0.6);
    }
    why="IK_OUTSIDE_LIMITS_OR_NO_CONVERGENCE";
    return false;
}
}

namespace mr6 {
Pose offset_pose(const Pose& p,int axis,double delta,bool tool) noexcept {
    return geo::to_pose(geo::offset_frame(geo::from_pose(p),axis,delta,tool));
}
}
