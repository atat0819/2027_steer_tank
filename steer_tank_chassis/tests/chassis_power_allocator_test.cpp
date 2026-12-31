#include <cassert>
#include <cmath>
#include <cstdio>
#include <random>
#include "user/core/Alg/PowerControl/ChassisPowerAllocator.hpp"
#include "user/core/Alg/ChassisCalculation/SwerveForceControl.hpp"
#include "task_power_coefficients.hpp"

using Allocator = ALG::PowerControl::ChassisPowerAllocator;
using Controller = Alg::CalculationBase::SwerveForceControl;

static void near(float actual, float expected, float tolerance = 0.001f)
{
    assert(std::isfinite(actual));
    if (std::fabs(actual - expected) > tolerance)
    {
        std::fprintf(stderr,"actual=%g expected=%g\n", actual, expected);
        assert(false);
    }
}

static float power(const float current[4], const float speed[4], const float k[6])
{
    float sum = 0;
    for (unsigned i = 0; i < 4; ++i)
        sum += k[0] + k[1]*current[i] + k[2]*std::fabs(speed[i]) +
               k[3]*current[i]*speed[i] + k[4]*current[i]*current[i] + k[5]*speed[i]*speed[i];
    return sum;
}

// Independent feasibility oracle at a fixed t. Minimize power over the interval
// of admissible base currents instead of searching the allocator's candidate edges.
static bool feasible_at(double t, const float demand[4], const float reserve[4],
                        const float speed[4], const float k[6], double budget, double limit)
{
    double lo=0,hi=t,a=0,b=0;
    for (int i=0;i<4;++i) {
        const double d=demand[i]-reserve[i], x=t*reserve[i];
        if (d==0) { if (std::fabs(x)>limit) return false; }
        else {
            const double center=-x/d, half=limit/std::fabs(d);
            lo=std::max(lo,center-half);
            hi=std::min(hi,center+half);
        }
        a+=k[4]*d*d;
        b+=d*(k[1]+static_cast<double>(k[3])*speed[i]+2*k[4]*x);
    }
    if (lo>hi) return false;
    const double s=a>0 ? std::clamp(-.5*b/a,lo,hi) : (b>0 ? lo : hi);
    double p=0;
    for (int i=0;i<4;++i) {
        const double current=s*(demand[i]-reserve[i])+t*reserve[i], w=speed[i];
        p+=k[0]+k[1]*current+k[2]*std::fabs(w)+k[3]*current*w+k[4]*current*current+k[5]*w*w;
    }
    return p<=budget;
}

static void check(const Allocator &a, const float demand[4],
                  const float speed[4], const float k[6], float budget)
{
    assert(a.scale>=0 && a.scale<=1);
    for (unsigned i = 0; i < 4; ++i)
    {
        near(a.current[i], a.scale*demand[i]);
        assert(std::fabs(a.current[i]) <= 20.0001f);
    }
    near(a.predicted_power, power(a.current, speed, k), 0.003f);
    if (a.feasible) assert(a.predicted_power <= budget + 0.005f);
}

// Real wheel axes in the chassis frame, before the four drive motor sign changes.
static float yaw_moment(const float amps[4], const float angle[4])
{
    float moment = 0;
    for (int i=0; i<4; ++i)
    {
        const float x = (i<2 ? 1.f : -1.f)*Controller::HALF_LENGTH;
        const float y = (i==0 || i==3 ? 1.f : -1.f)*Controller::HALF_WIDTH;
        moment += (x*std::sin(angle[i])-y*std::cos(angle[i])) * amps[i];
    }
    return moment * Controller::WHEEL_TORQUE_PER_AMP / Controller::WHEEL_RADIUS;
}

static void check_turn_planner()
{
    Controller control;
    const float step = KEYBOARD_SPEED_RAMP_STEP, limit = MOUSE_TURN_WHEEL_SPEED_M_S;
    for (const float x : {-CHASSIS_MAX_VX_M_S, 0.f, CHASSIS_MAX_VX_M_S})
    for (const float y : {-MAX_VY_M_S, 0.f, MAX_VY_M_S})
    for (const float w : {-MAX_WZ_RAD_S, -0.3f, 0.3f, MAX_WZ_RAD_S})
    {
        float previous[] = {x,y}, target[3], angle[4]={}, heading[4], speed[4];
        for (int tick=0; tick<800; ++tick)
        {
            target[0]=x; target[1]=y; target[2]=w;
            control.PlanTurnTranslation(target, tick<400, limit, step);
            for (int i=0; i<2; ++i)
            {
                assert(std::fabs(target[i]-previous[i]) <= step+1.e-6f);
                previous[i]=target[i];
            }
            near(target[0]*y, target[1]*x);
            near(target[2],w);
            if (tick==399)
            {
                control.InverseKinematics(target,angle,heading,speed);
                float peak=0;
                for (float value:speed) peak=std::max(peak,std::fabs(value)*Controller::WHEEL_RADIUS);
                assert(peak<=limit+1.e-5f);
                if (x!=0 || y!=0) near(peak,limit);
            }
        }
        near(target[0],x); near(target[1],y);
    }
    float stop[3]={}, diagonal[]={2.5f,2.5f,2.5f};
    control.PlanTurnTranslation(diagonal,true,limit,step);
    assert(control.turn_translation_scale < 1);
    control.PlanTurnTranslation(stop,false,limit,step);
    near(control.turn_translation_scale,1);
    control.PlanTurnTranslation(diagonal,true,limit,step);
    control.Reset();
    near(control.turn_translation_scale,1);
}

// Run the firmware's complete control/allocator path, converting rotor signs only at its boundary.
struct Bench
{
    Controller c;
    Allocator a;
    float steer[4]={}, feedback[3]={}, requested[4]={}, delivered[4]={};
    float uniform_yaw=0, requested_yaw=0;

    float cycle(const float angle[4], const float speed[4], float x, float y, float w, float budget,
                bool priority=true)
    {
        float target[]={x,y,w}, demand[4], reserve[4], rotor[4], uniform[4];
        const bool turning=(x!=0 || y!=0) && w!=0;
        c.PlanTurnTranslation(target,turning,MOUSE_TURN_WHEEL_SPEED_M_S,KEYBOARD_SPEED_RAMP_STEP);
        const float limit=turning ? MOUSE_TURN_PRIORITY_A : YAW_PRIORITY_A;
        c.UpdateDrive(target,angle,speed,steer,feedback,requested,priority ? limit : 0.f);
        for (int i=0;i<4;++i)
        {
            assert(std::isfinite(requested[i]) && std::isfinite(steer[i]));
            near(requested[i],c.wheel_current[i]+c.torque_feedforward[i]/Controller::WHEEL_TORQUE_PER_AMP);
            assert(std::fabs(c.translation_amps[i])<=Controller::MAX_TRANSLATION_FF_A+.0001f);
            assert(std::fabs(c.rotation_amps[i])<=Controller::MAX_ROTATION_FF_A+.0001f);
            assert(std::fabs(c.priority_amps[i])<=limit+.0001f);
            demand[i]=drive_direction[i]*requested[i];
            reserve[i]=drive_direction[i]*c.priority_amps[i];
            rotor[i]=drive_direction[i]*speed[i]*Controller::REDUCTION_RATIO;
        }
        Allocator plain;
        plain.Allocate(demand,rotor,poly_coeffs,budget,Controller::MAX_CURRENT);
        a.Allocate(demand,rotor,poly_coeffs,budget,Controller::MAX_CURRENT,reserve);
        assert(a.feasible && power(a.current,rotor,poly_coeffs)<=budget+.005f);
        near(a.predicted_power,power(a.current,rotor,poly_coeffs),.004f);
        float raw[4];
        for(int i=0;i<4;++i) raw[i]=a.current[i]*Controller::RAW_PER_AMP;
        const float sent=Allocator::QuantizeCommands(raw,rotor,poly_coeffs,Controller::RAW_PER_AMP,
                                                       Controller::MAX_CURRENT,budget);
        assert(sent<=budget+.001f);
        for (int i=0;i<4;++i) {
            assert(std::fabs(raw[i])<=16384 && raw[i]==static_cast<int>(raw[i]));
            assert(std::fabs(raw[i]-a.current[i]*Controller::RAW_PER_AMP)<=1.0001f);
            assert(raw[i]*a.current[i]>=0);
        }
        c.ApplyAllocationScale(a.scale,a.correction_scale);
        assert(c.output_scale>=0 && c.output_scale<=c.yaw_output_scale+.0001f);
        assert(c.yaw_output_scale<=1.0001f);
        for (int i=0;i<4;++i)
        {
            assert(std::isfinite(a.current[i]) && std::fabs(a.current[i])<=Controller::MAX_CURRENT+.0001f);
            delivered[i]=drive_direction[i]*a.current[i];
            uniform[i]=drive_direction[i]*plain.current[i];
            if (plain.scale==1) near(delivered[i],requested[i]);
        }
        requested_yaw=yaw_moment(requested,angle);
        uniform_yaw=yaw_moment(uniform,angle);
        const float result=yaw_moment(delivered,angle);
        near(result,c.yaw_output_scale*requested_yaw,.001f);
        // Priority may never reverse or exceed the requested moment.
        assert(std::fabs(result)<=std::fabs(requested_yaw)+.001f);
        assert(result*requested_yaw>=-.0001f);
        return result;
    }
};

constexpr float pi=3.14159265359f;
constexpr float r=Controller::WHEEL_RADIUS;

static void check_moving_turn()
{
    for (int n=0;n<8;++n)
    for (int mask=0;mask<16;++mask)
    for (float w : {-MAX_WZ_RAD_S,-1.f,-.15f,.15f,1.f,MAX_WZ_RAD_S})
    for (float budget : {50.f,80.f,130.f})
    {
        const float heading=n*pi/4, x=std::cos(heading), y=std::sin(heading);
        const float norm=std::max(std::fabs(x),std::fabs(y));
        float angle[4], speed[4];
        for (int i=0;i<4;++i)
        {
            const bool flip=(mask&(1<<i))!=0;
            angle[i]=heading+(flip ? pi : 0.f);
            speed[i]=(flip ? -1.f : 1.f)*1.5f/r;
        }
        Bench b;
        const float mz=b.cycle(angle,speed,CHASSIS_MAX_VX_M_S*x/norm,MAX_VY_M_S*y/norm,w,budget);
        assert((mz-b.uniform_yaw)*w>0);
        float forward=0;
        for (int i=0;i<4;++i) forward+=b.delivered[i]*std::cos(angle[i]-heading);
        assert(forward>0);
        if (n==0 && mask==0 && w==MAX_WZ_RAD_S && budget==80)
            std::printf("80 W mouse turn, uniform %.3f Nm, priority %.3f Nm, model %.3f W\n",
                        b.uniform_yaw,mz,b.a.predicted_power);
    }
}

static void check_singular_steering()
{
    const float radial[4]={pi/4,-pi/4,-3*pi/4,3*pi/4};
    const float zero[4]={};
    for (bool parallel : {false,true})
    {
        float previous[4]={};
        for (int j=-500;j<=500;++j)
        {
            float angle[4];
            for (int i=0;i<4;++i)
                angle[i]=(parallel ? 0.f : radial[i])+(i%2 ? -1.f : 1.f)*j*1.e-5f;
            Bench b;
            const float mz=b.cycle(angle,zero,2.5f,0,2.5f,50.f);
            if (parallel && j==0) assert(mz>0);
            for (int i=0;i<4;++i)
            {
                if (!parallel && j==0) {
                    near(b.c.rotation_amps[i],0);
                    near(b.c.priority_amps[i],0);
                }
                if (j>-500) assert(std::fabs(previous[i]-b.delivered[i])<.004f);
                previous[i]=b.delivered[i];
            }
        }
    }
    // Nearest steering changes by pi at the boundary. It must not kick the drive motor.
    const float target[]={2.5f,0,2.5f};
    Controller c;
    float angle[4]={},steer[4],speed[4],previous[4]={};
    c.InverseKinematics(target,zero,steer,speed);
    for (int j=-20;j<=20;++j)
    {
        angle[0]=steer[0]+pi/2+j*1.e-5f;
        Bench b;
        b.cycle(angle,zero,2.5f,0,2.5f,50.f);
        for(int i=0;i<4;++i) {
            if(j>-20) assert(std::fabs(b.delivered[i]-previous[i])<.004f);
            previous[i]=b.delivered[i];
        }
        if (j==0) { near(b.c.priority_amps[0],0); near(b.c.torque_feedforward[0],0); }
    }
    // A locked wheel gets no traction feedforward or yaw reservation, even when coasting.
    Bench icr;
    const float coasting[4]={3,0,0,0};
    icr.cycle(zero,coasting,Controller::HALF_WIDTH,-Controller::HALF_LENGTH,1,80);
    assert(icr.c.steer_locked[0] && icr.delivered[0]<0);
    near(icr.c.priority_amps[0],0); near(icr.c.torque_feedforward[0],0);
    Bench brake;
    const float rolling[4]={10,-11,-12,13};
    brake.cycle(angle,rolling,0,0,0,50.f);
    for (int i=0;i<4;++i) {
        assert(brake.delivered[i]*rolling[i]<0);
        near(brake.c.priority_amps[i],0); near(brake.c.torque_feedforward[i],0);
    }
}

static void check_straight()
{
    const float zero[4]={}, startup[]={.04f/r,.08f/r,.08f/r,.04f/r};
    Bench b;
    b.cycle(zero,startup,.10f,0,0,80);
    for (float angle:b.steer) near(angle,0);
    const float faster_right[]={1.46f/r,1.54f/r,1.54f/r,1.46f/r};
    b.c.Reset();
    const float mz=b.cycle(zero,faster_right,2.5f,0,0,80);
    near(b.feedback[2],.08f/(2*Controller::HALF_WIDTH));
    assert(b.c.body_force[2]<0 && mz<b.uniform_yaw && b.uniform_yaw<0);
    near(b.a.predicted_power,80);
    std::printf("80 W straight, yaw estimate %.4f rad/s, uniform %.3f Nm, priority %.3f Nm\n",
                b.feedback[2],b.uniform_yaw,mz);

    // Collinear in all keyboard directions, with arbitrary module reversals.
    for (int n=0;n<8;++n)
    for (int mask=0;mask<16;++mask)
    {
        const float heading=n*pi/4,x=std::cos(heading),y=std::sin(heading);
        float angle[4], speed[4], flip[4];
        for (int i=0;i<4;++i) {
            flip[i]=(mask&(1<<i)) ? -1.f : 1.f;
            angle[i]=heading+(flip[i]<0 ? pi : 0.f);
            speed[i]=flip[i]*1.5f/r;
        }
        b.c.Reset();
        near(b.cycle(angle,speed,x*2.5f,y*2.5f,0,80),0);
        for (int i=0;i<4;++i) {
            near(b.c.priority_amps[i],0);
            near(flip[i]*b.delivered[i],flip[0]*b.delivered[0]);
        }
        // A physically consistent yaw perturbation appears with the same sign for every flip.
        for (int i=0;i<4;++i) {
            const float arm=(i<2 ? 1.f:-1.f)*Controller::HALF_LENGTH*y
                           -(i==0||i==3 ? 1.f:-1.f)*Controller::HALF_WIDTH*x;
            speed[i]+=flip[i]*.20f*arm/r;
        }
        assert(b.cycle(angle,speed,x*2.5f,y*2.5f,0,80)<0);
        near(b.feedback[2],.2f);
        for (int i=0;i<4;++i) near(std::sin(b.steer[i]-heading),0);
    }
    // Front/rear speed error alone is invisible to body PID. Local wheel PD still corrects it.
    const float front_fast[]={1.54f/r,1.54f/r,1.46f/r,1.46f/r};
    b.c.Reset();
    near(b.cycle(zero,front_fast,1.5f,0,0,80),0);
    for(float force:b.c.body_force) near(force,0);
    for(float p:b.c.priority_amps) near(p,0);
    assert(b.delivered[0]<0 && b.delivered[2]>0);
    // Known geometric difference during alignment must not create a spurious yaw loop.
    for (float degrees : {2.f,5.f,12.f,19.9f,20.f,45.f,90.f}) {
        const float angle[]={degrees*pi/180,pi,0,0};
        const float projected[]={1.5f*std::cos(angle[0])/r,-1.5f/r,1.5f/r,1.5f/r};
        b.c.Reset();
        b.cycle(angle,projected,1.5f,0,0,80);
        for (float value:b.c.wheel_current) near(value,0,.0001f);
        for (float value:b.c.body_error) near(value,0,.00001f);
        for (float value:b.c.torque_feedforward) near(value,0,.0001f);
        for (float value:b.c.priority_amps) near(value,0,.0001f);
        for (float value:b.delivered) near(value,0,.0001f);
    }
}

// On the tuning stand zeroing the body gains removes feedforward. The local yaw
// reserve can still change the result during power limiting, so check both cases.
static void check_wheel_only_tuning()
{
    Bench b;
    const float zero[4]={}, light[]={.47f/r,.49f/r,.49f/r,.47f/r};
    b.cycle(zero,light,.5f,0,0,80);
    assert(b.c.integral[0]>0 && b.c.integral[2]<0);
    b.c.Reset(); // The STOP branch resets the previous integral before gains change.
    for(int j=0;j<3;++j) b.c.body_kp[j]=b.c.body_ki[j]=b.c.body_kd[j]=0;
    b.cycle(zero,light,.5f,0,0,80);
    near(b.a.scale,1);
    for(int i=0;i<4;++i) {
        near(b.c.torque_feedforward[i],0);
        near(b.delivered[i],b.c.wheel_current[i]);
    }
    const float lag[]={1.46f/r,1.54f/r,1.54f/r,1.46f/r};
    const float protected_yaw=b.cycle(zero,lag,2.5f,0,0,80);
    assert(b.a.scale<1 && protected_yaw<b.uniform_yaw);
    const float plain=b.cycle(zero,lag,2.5f,0,0,80,false);
    near(plain,b.uniform_yaw);
    std::printf("Wheel only: unscaled PD matches; 80 W local yaw priority on %.3f Nm, off %.3f Nm\n",
                protected_yaw,plain);
}

static void check_uneven_drag()
{
    // Four independent rollers, fixed headings, 500 Hz zero-order hold. Nominal units only.
    auto loaded=[](bool enable_yaw_i) {
        Bench b;
        if (!enable_yaw_i) b.c.body_ki[2]=0;
        float speed[4]={},held[4]={},angle[4]={};
        for (int t=0;t<6500;++t) {
            b.cycle(angle,speed,std::min(1.f,(t+1)*KEYBOARD_SPEED_RAMP_STEP),0,0,80);
            for (int i=0;i<4;++i) {
                if(t%2==0) held[i]=b.delivered[i];
                const float load=(i==0 || i==3) ? .60f : .36f;
                speed[i]=std::max(0.f,speed[i]+.001f*(held[i]-load)/r);
            }
        }
        return r*(speed[1]-speed[0]);
    };
    const float no_i=loaded(false), with_i=loaded(true);
    std::printf("Roller model unequal loads, yaw I off %.3f mm/s, on %.3f mm/s\n",no_i*1000,with_i*1000);
    assert(no_i>.004f && std::fabs(with_i)<.0002f);
}

int main()
{
    check_straight();
    check_wheel_only_tuning();
    check_uneven_drag();
    check_turn_planner();
    check_moving_turn();
    check_singular_steering();
    Allocator a;
    const float zero[4] = {};
    const float copper[6] = {0, 0, 0, 0, 1, 0};
    // Losing fractional braking current to truncation would turn 3.8 W into 4 W.
    float brake_raw[]={-.5f,-.5f,.5f,.5f};
    const float fitted[]={1,0,0,1,0,0}, spin[]={1,1,-1,-1};
    near(Allocator::QuantizeCommands(brake_raw,spin,fitted,10,20,3.8f),3.6f);
    for (int i=0;i<4;++i) near(brake_raw[i],-spin[i]);
    const float mixed[4] = {-6,12,14,-8};
    a.Allocate(mixed,zero,copper,100,20);
    near(a.scale,std::sqrt(100.f/440.f));
    near(a.predicted_power,100);
    check(a,mixed,zero,copper,100);
    a.Allocate(mixed,zero,copper,1000,20);
    near(a.scale,1);
    check(a,mixed,zero,copper,1000);
    a.Allocate(mixed,zero,copper,10000,5);
    near(a.scale,5.f/14);
    check(a,mixed,zero,copper,10000);

    // When full priority is impossible, the best solution can lie off the segment
    // from uniform scaling to the full yaw request. Use 4 A for axis 2 here.
    const float combined[]={8,8,0,0}, reserved[]={0,8,0,0};
    a.Allocate(combined,zero,copper,16,20,reserved);
    near(a.correction_scale,.5f,.0002f);
    near(a.current[1],4,.002f);
    near(a.current[0],0,.002f);
    assert(a.feasible && a.predicted_power<=16.0001f);
    // The base may contain regenerative current that makes additional yaw feasible.
    const float regen_yaw[]={0,0,0,1,1,0}, rotor_yaw[]={-4,0,0,0};
    a.Allocate(combined,rotor_yaw,regen_yaw,12,20,reserved);
    near(a.correction_scale,.5f,.0002f);
    near(a.current[0],2.f,.1f);
    assert(a.feasible && a.predicted_power<=12.001f);


    // A double root that rounds upward to float must move back below the limit.
    const float unit[4] = {1,1,1,1};
    const float rounding_budget = .3f;
    const double boundary = std::sqrt(static_cast<double>(rounding_budget) / 4.0);
    assert(static_cast<float>(boundary) > boundary);
    a.Allocate(unit,zero,copper,rounding_budget,20);
    assert(a.feasible && a.scale <= boundary);
    near(a.scale,static_cast<float>(boundary));

    const float linear[6] = {0,1,0,0,0,0};
    a.Allocate(unit,zero,linear,2,20);
    near(a.scale,.5f);
    // A regenerative solution can have an allowed interval excluding zero.
    const float regen[6] = {10,0,0,1,1,0};
    const float braking[4] = {-10,-10,-10,-10}, speed[4] = {10,10,10,10};
    a.Allocate(braking,speed,regen,0,20);
    assert(a.feasible); near(a.scale,(1+std::sqrt(.6f))/2);
    check(a,braking,speed,regen,0);
    const float idle[6] = {10,0,0,0,1,0};
    a.Allocate(zero,zero,idle,20,20);
    assert(!a.feasible); near(a.predicted_power,40);
    for (float value : a.current) near(value,0);

    // Real swerve wheel-speed controller requests reach the allocator before uniform clipping.
    Controller control;
    const float target[3] = {3.75f, 0, 0.25f};
    const float angles[4] = {0.1f, -0.1f, 0.1f, -0.1f};
    const float meas_wheel[4] = {-1.0f, 0.5f, -0.5f, 1.0f};
    float target_angles[4] = {}, ik_wheel[4] = {};
    control.InverseKinematics(target, angles, target_angles, ik_wheel);
    float amps[4];
    control.Update(angles, target_angles, ik_wheel, meas_wheel, amps, false);
    assert(std::fabs(amps[0]) > Controller::MAX_CURRENT ||
           std::fabs(amps[1]) > Controller::MAX_CURRENT);
    const float direction[4] = {1,-1,-1,1};
    float speed_motor[4];
    for (unsigned i=0;i<4;++i)
    {
        amps[i] *= direction[i];
        speed_motor[i] = direction[i]*meas_wheel[i]*Controller::REDUCTION_RATIO;
    }
    a.Allocate(amps, speed_motor, poly_coeffs, 80, Controller::MAX_CURRENT);
    assert(a.feasible && a.scale > 0 && a.scale < 1);
    check(a, amps, speed_motor, poly_coeffs, 80);

    float correction[4]={};
    a.Allocate(mixed,zero,copper,110,20,mixed);
    near(a.correction_scale,.5f);
    near(a.predicted_power,110);
    a.Allocate(mixed,zero,copper,500,20,mixed);
    near(a.correction_scale,1);
    for(unsigned i=0;i<4;++i) near(a.current[i],mixed[i]);

    std::mt19937 random(42);
    std::uniform_real_distribution<float> current(-40,40), rotor(-600,600), budget(10,200);
    for (unsigned sample=0;sample<20000;++sample)
    {
        float demand[4],w[4];
        for(unsigned i=0;i<4;++i)
        {
            demand[i]=current(random);
            w[i]=rotor(random);
        }
        const float limit=budget(random);
        a.Allocate(demand,w,poly_coeffs,limit,20);
        if(power(zero,w,poly_coeffs)<limit-.01f) assert(a.feasible);
        check(a,demand,w,poly_coeffs,limit);
        if(a.feasible && a.scale<.999f)
        {
            float more[4];
            for(unsigned i=0;i<4;++i)
                more[i]=(a.scale+.001f)*demand[i];
            bool over_current=false;
            for(float value:more) over_current |= std::fabs(value)>20;
            assert(over_current || power(more,w,poly_coeffs)>limit-.005f);
        }
        const bool uniform_ok = a.feasible;
        const float uniform_scale = a.scale;
        for(float &value:correction) value=current(random);
        a.Allocate(demand,w,poly_coeffs,limit,20,correction);
        assert(!uniform_ok || a.feasible);
        assert(a.scale>=0 && a.scale<=a.correction_scale && a.correction_scale<=1);
        assert(a.correction_scale>=uniform_scale-.00001f);
        for(int i=0;i<4;++i) {
            near(a.current[i],a.scale*(demand[i]-correction[i])+a.correction_scale*correction[i]);
            assert(std::fabs(a.current[i])<=20.0001f);
        }
        if(a.feasible) {
            assert(power(a.current,w,poly_coeffs)<=limit+.005f);
            const double probe=a.correction_scale+.00001;
            if (probe<=1.) assert(!feasible_at(probe,demand,correction,w,poly_coeffs,limit,20));
        } else {
            for(int step=0;step<=32;++step)
                assert(!feasible_at(step/32.,demand,correction,w,poly_coeffs,limit,20));
        }
    }
    std::puts("PASS: yaw priority and uniform scaling, current/power limits, regeneration, infeasible budgets, 20000 dynamic cases");
}
