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

int main()
{
    Allocator a;
    const float zero[4] = {};
    const float copper[6] = {0, 0, 0, 0, 1, 0};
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

    // Straight travel with wheels 2/4 reversed and faster right-side feedback.
    Controller yaw;
    const float straight[4] = {0,3.14159265f,0,3.14159265f};
    const float observed[4] = {14.9f,-15.637f,15.869f,-15.145f};
    float feedback[3], cmd[3] = {2.5f,0,0}, correction[4];
    yaw.ForwardKinematics(observed, straight, feedback);
    assert(feedback[2] > 0);
    const float delta = yaw.YawRateCorrection(cmd, feedback[2], 2.5f);
    assert(delta < 0);
    cmd[2] += delta;
    yaw.InverseKinematics(cmd,straight,target_angles,ik_wheel);
    yaw.Update(straight,target_angles,ik_wheel,observed,amps,false,delta);
    for (int i=0;i<4;++i) {
        const float reverse = (i==1 || i==3) ? -1.f : 1.f;
        const float baseline = yaw.wheel_kp[i]*Controller::ShapeError(
            reverse*2.5f/Controller::WHEEL_RADIUS-observed[i],yaw.wheel_soft_zone,yaw.soft_min_scale);
        near(amps[i]-yaw.yaw_correction_amps[i],baseline);
        assert(yaw.yaw_correction_amps[i]*reverse*((i==0||i==3)?1:-1)>0);
        correction[i]=direction[i]*yaw.yaw_correction_amps[i];
        amps[i]*=direction[i];
        speed_motor[i]=direction[i]*observed[i]*Controller::REDUCTION_RATIO;
    }
    a.Allocate(amps,speed_motor,poly_coeffs,50,20,correction);
    assert(a.feasible && a.scale<.1f && a.correction_scale==1);
    near(a.predicted_power,50);
    for(int i=0;i<4;++i)
        near(a.current[i],correction[i]+a.scale*(amps[i]-correction[i]));
    std::printf("50 W case: yaw=%.4f delta=%.4f base=%.4f correction=%.4f A (FL)\n",
                feedback[2],delta,a.scale,correction[0]);
    float backwards[4];
    for (int i=0;i<4;++i) backwards[i]=-observed[i];
    yaw.ForwardKinematics(backwards,straight,feedback);
    cmd[0]=-2.5f;
    cmd[2]=0;
    const float reverse_delta=yaw.YawRateCorrection(cmd,feedback[2],2.5f);
    near(reverse_delta,-delta);
    cmd[2]=reverse_delta;
    yaw.InverseKinematics(cmd,straight,target_angles,ik_wheel);
    yaw.Update(straight,target_angles,ik_wheel,backwards,amps,false,reverse_delta);
    for(int i=0;i<4;++i) near(yaw.yaw_correction_amps[i]*direction[i],-correction[i]);
    yaw.Reset();
    for(float value:yaw.yaw_correction_amps) near(value,0);
    const float idle_cmd[3]={};
    near(yaw.YawRateCorrection(idle_cmd,1,2.5f),0);
    cmd[2]=2.48f;
    near(yaw.YawRateCorrection(cmd,0,2.5f),.02f);
    cmd[2]=0;
    near(yaw.YawRateCorrection(cmd,-2,2.5f),.15f);
    yaw.Update(straight,target_angles,ik_wheel,observed,amps);
    for(float value:yaw.yaw_correction_amps) near(value,0);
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
        if(a.feasible) assert(power(a.current,w,poly_coeffs)<=limit+.005f);
    }
    std::puts("PASS: yaw priority and uniform scaling, current/power limits, regeneration, infeasible budgets, 20000 dynamic cases");
}
