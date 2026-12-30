"""Compile the task's actual PID declarations, MIT branches and FSM protection."""
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class PitchMitVelocityTest(unittest.TestCase):
    def test_actual_control_and_protection(self):
        task = (ROOT / "RtosTask/can_send_task.cpp").read_text(encoding="utf-8-sig")
        self.assertIn("PITCH_MAX_SPEED_RAD_S = 10.0f;", task)
        kd_names = ("PITCH_REMOTE_ANGLE_ENCODER_MIT_KD", "PITCH_REMOTE_ANGLE_HI12_MIT_KD",
                    "PITCH_KEYMOUSE_ENCODER_MIT_KD", "PITCH_KEYMOUSE_HI12_MIT_KD",
                    "PITCH_REMOTE_SPEED_MIT_KD")
        for name in kd_names:
            self.assertRegex(task, rf"{name} = [0-9.]+f;")
        for name in ("pitch_angle_to_speed_encoder_pid", "pitch_keymouse_angle_to_speed_encoder_pid",
                     "pitch_remote_speed_encoder_pid"):
            self.assertNotIn(name, task)
        self.assertIn("PITCH_HI12_MIN_ANGLE_RAD = -34.97f * DEG_TO_RAD", task)
        self.assertIn("PITCH_HI12_MAX_ANGLE_RAD = +0.69f * DEG_TO_RAD", task)
        self.assertIn("pitch_gimbal_fsm_config.min_angle = PITCH_HI12_MIN_ANGLE_RAD", task)
        self.assertIn("pitch_gimbal_fsm_config.max_angle = PITCH_HI12_MAX_ANGLE_RAD", task)
        constants = "\n".join(re.findall(r"^(?:constexpr float |[ \t]*float PITCH_).*?;", task, re.M))
        pids = "\n".join(re.findall(r"^ALG::PID::PID .*?;", task, re.M))
        start = task.index("static void ResetPitchAnglePids()")
        pids += "\n" + task[start:task.index("\n}", start)+2]
        lqr_cfg_start = task.index("YawAutoLqrEso_t pitch_vision_lqr")
        lqr_cfg = task[lqr_cfg_start:task.index("float pitch_vision_vel_ref", lqr_cfg_start)]
        begin = task.index(" float pitch_mit_kd = 0.0f;")
        block = task[begin:task.index("        // UART10", begin)]
        mouse_mapping = re.search(r"pitch_input\.mouse_angle_delta = [^;]+;", task).group()
        mouse_scale = re.search(r"pitch_gimbal_fsm_config\.mouse_angle_scale = [^;]+;", task).group()
        harness = r'''
#include <cassert>
#include <cmath>
#define DT7_HPP
namespace BSP::REMOTE_CONTROL {
class RemoteController { public: enum { UP=1, DOWN=2, MIDDLE=3 }; };
}
#include "feeder_fsm/gimbal_fsm.cpp"
#include "user/core/Alg/PID/pid.hpp"
#include "YAW_Auto_Controller-main/yaw_auto_lqr_eso_controller.h"
namespace BSP::Motor::DM {
float ClampMitCommandValue(float v,float lo,float hi) { return v<lo?lo:v>hi?hi:v; }
}
CONSTANTS
float DegreesToRadians(float value) { return value * DEG_TO_RAD; }
PIDS
bool is_keymouse=false;
struct {
    float velocity=0,kd=0,ff=0;
    int frames=0;
    void ctrl_Mit(int slot,float position,float speed,float kp,float damping,float torque) {
        assert(slot==1 && position==0 && kp==0);
        ++frames;
        velocity=speed; kd=damping; ff=torque;
    }
} pitch_motor;
Class_Gimbal_FSM pitch_gimbal_fsm;
Struct_Gimbal_FSM_Config pitch_gimbal_fsm_config;
float pitch_target_angle=0,pitch_target_speed=0,pitch_current_speed=0,pitch_error=0,pitch_control_output=0;
float pitch_current_angle=-1.45f;
float pitch_limit_feedback=-1.45f;
struct { float angle_rad = -1.45f; float velocity_rads = 0.0f; float torque_nm = 0.0f; } dm4340_state[2];
bool pitch_using_encoder=true;
struct {
    bool IsActive() const { return false; }
    float omega_ref_rad_s = 0.0f;
    float GetTargetAngleInControlFrame(float, float a) const { return a; }
    float ComputePureTorqueCommand(float, float, float g) const { return g; }
} pitch_id_exc;
LQR_CFG
float pitch_vision_vel_ref=0.0f,pitch_vision_acc_ref=0.0f;
void step(bool pitch_motor_ready=true,float pitch_gravity_output=0) {
BLOCK
}
void init(unsigned status,bool mouse=false,float angle=-1.45f,bool use_encoder=true,float enc_angle=0.0f) {
    pitch_gimbal_fsm_config={};
    auto &config=pitch_gimbal_fsm_config;
    config.angle_step=0.07f*DEG_TO_RAD;
    config.speed_scale=PITCH_MAX_SPEED_RAD_S;
    MOUSE_SCALE
    config.min_angle=use_encoder ? PITCH_ENC_MIN_ANGLE_RAD : PITCH_HI12_MIN_ANGLE_RAD;
    config.max_angle=use_encoder ? PITCH_ENC_MAX_ANGLE_RAD : PITCH_HI12_MAX_ANGLE_RAD;
    config.limit_angle=1; config.limit_upper_torque=0; config.limit_target_angle=0;
    pitch_gimbal_fsm.Init(config,status);
    pitch_using_encoder=use_encoder;
    pitch_current_angle=angle;
    dm4340_state[1].angle_rad=use_encoder ? angle : enc_angle;
    dm4340_state[1].torque_nm=0.0f;
    pitch_limit_feedback=use_encoder ? dm4340_state[1].angle_rad : angle;
    pitch_gimbal_fsm.Update_Angle_Limit(pitch_limit_feedback,angle);
    ResetPitchAnglePids();
    YawAutoLqrEso_Reset(&pitch_angle_lqi,angle,0.0f);
    pitch_angle_lqi_output={};
    pitch_angle_lqi_mit_kd=0.0f;
    YawAutoLqrEso_Reset(&pitch_vision_lqr,angle,0.0f);
    pitch_vision_lqr_output={};
    pitch_vision_vel_ref=0.0f; pitch_vision_acc_ref=0.0f;
    is_keymouse=mouse;
    pitch_current_speed=0; pitch_error=0;
}
bool near(float a,float b) { return std::fabs(a-b)<0.00001f; }
int main() {
    for (int mouse_delta_y : {-100, -2, 0, 2, 100}) {
        init(GIMBAL_STATUS_ANGLE,true);
        Struct_Gimbal_Input pitch_input{};
        pitch_input.s1=pitch_input.s2=Remote::MIDDLE;
        pitch_input.is_keymouse=true;
        pitch_gimbal_fsm.Update(pitch_input,pitch_current_angle);
        MOUSE_MAPPING
        pitch_gimbal_fsm.Update(pitch_input,pitch_current_angle);
        const float delta = std::abs(mouse_delta_y)<=2 ? 0.0f : -mouse_delta_y*pitch_gimbal_fsm_config.mouse_angle_scale;
        assert(near(pitch_gimbal_fsm.Get_Target_Angle(),pitch_current_angle+delta));
    }
    // Real gains and output caps, in rad/s; outer loops remain independent.
    init(GIMBAL_STATUS_ANGLE);
    pitch_error=0.01f; step();
    assert(near(pitch_motor.velocity,0.1f));
    assert(pitch_motor.kd==PITCH_REMOTE_ANGLE_ENCODER_MIT_KD && pitch_motor.ff==0);
    assert(pitch_keymouse_angle_encoder_pid.getOutput()==0);
    init(GIMBAL_STATUS_ANGLE,true);
    pitch_error=0.01f; step();
    assert(near(pitch_motor.velocity,0.265f));
    assert(pitch_motor.kd==PITCH_KEYMOUSE_ENCODER_MIT_KD);
    assert(pitch_remote_angle_encoder_pid.getOutput()==0);
    for (bool mouse : {false,true}) {
        for (float sign : {-1.0f,1.0f}) {
            init(GIMBAL_STATUS_ANGLE,mouse);
            pitch_error=sign; step();
            assert(near(pitch_motor.velocity,sign*PITCH_MAX_SPEED_RAD_S));
            assert(pitch_motor.kd==(mouse?PITCH_KEYMOUSE_ENCODER_MIT_KD:PITCH_REMOTE_ANGLE_ENCODER_MIT_KD));
        }
    }
    // Remote velocity mode bypasses the angle PID and uses MIT velocity feedback.
    init(GIMBAL_STATUS_SPEED);
    Struct_Gimbal_Input input={};
    input.s1=Remote::MIDDLE; input.s2=Remote::DOWN; input.joystick_speed=-0.5f;
    pitch_gimbal_fsm.Update(input,-1.45f); step();
    assert(near(pitch_motor.velocity,-0.5f*PITCH_MAX_SPEED_RAD_S) && pitch_motor.kd==PITCH_REMOTE_SPEED_MIT_KD);
    assert(pitch_remote_angle_encoder_pid.getOutput()==0);
    // While enabled, STOP sends zero MIT. Motion requires an enabled drive.
    init(GIMBAL_STATUS_STOP);
    pitch_current_speed=1; step(true,2);
    assert(pitch_motor.velocity==0 && pitch_motor.kd==0 && pitch_motor.ff==0);
    init(GIMBAL_STATUS_ANGLE);
    pitch_error=1; pitch_current_speed=-1;
    const int previous_frames=pitch_motor.frames;
    step(false,2);
    assert(pitch_motor.frames==previous_frames && pitch_control_output==0);
    // Lower endpoint (encoder fallback -95.7 deg): positive target speed can still request negative braking torque.
    init(GIMBAL_STATUS_ANGLE,false,-95.7f*DEG_TO_RAD);
    pitch_error=0.01f; pitch_current_speed=1; step();
    assert(pitch_motor.kd==0 && pitch_motor.ff==0 && pitch_control_output==0);
    init(GIMBAL_STATUS_ANGLE,false,-95.7f*DEG_TO_RAD);
    pitch_error=0.01f; pitch_current_speed=-1; step();
    assert(pitch_motor.kd==0 && pitch_motor.ff>0 && pitch_control_output==pitch_motor.ff);
    // Even zero estimated torque must not leave a live MIT speed loop at the lower bound.
    init(GIMBAL_STATUS_ANGLE,false,-95.7f*DEG_TO_RAD); step();
    assert(pitch_motor.kd==0 && pitch_motor.ff==0);
    // Mechanical lowest point (encoder fallback -67.0 deg): inside (-67.1 deg) allows outward target;
    // at -67.0 deg outward target is retracted to stop runaway accumulation while positive torque stays allowed.
    init(GIMBAL_STATUS_ANGLE,false,-67.1f*DEG_TO_RAD);
    Struct_Gimbal_Input low_in={}; low_in.s1=Remote::DOWN; low_in.s2=Remote::MIDDLE; low_in.joystick_speed=1.0f;
    pitch_gimbal_fsm.Update(low_in,-67.1f*DEG_TO_RAD);
    low_in.joystick_speed=1.0f;
    pitch_gimbal_fsm.Update(low_in,-67.1f*DEG_TO_RAD);
    pitch_gimbal_fsm.Update_Angle_Limit(-67.1f*DEG_TO_RAD,-67.1f*DEG_TO_RAD);
    assert(pitch_gimbal_fsm.Take_Limit_Reset_Flag()==0 && pitch_gimbal_fsm.Get_Target_Angle()>-67.1f*DEG_TO_RAD);
    init(GIMBAL_STATUS_ANGLE,false,-67.0f*DEG_TO_RAD);
    pitch_gimbal_fsm.Update(low_in,-67.0f*DEG_TO_RAD);
    pitch_gimbal_fsm.Update(low_in,-67.0f*DEG_TO_RAD);
    pitch_gimbal_fsm.Update_Angle_Limit(-67.0f*DEG_TO_RAD,-67.0f*DEG_TO_RAD);
    assert(pitch_gimbal_fsm.Take_Limit_Reset_Flag()==1 && near(pitch_gimbal_fsm.Get_Target_Angle(),-67.0f*DEG_TO_RAD));
    pitch_current_speed=-1; step();
    assert(pitch_motor.kd==PITCH_REMOTE_ANGLE_ENCODER_MIT_KD && pitch_control_output>0);
    // HI12 online lowest point (+0.69 deg): inside (+0.59 deg) allows outward target; at +0.69 deg retracts it.
    init(GIMBAL_STATUS_ANGLE,false,0.59f*DEG_TO_RAD,false,-67.5f*DEG_TO_RAD);
    pitch_gimbal_fsm.Update(low_in,0.59f*DEG_TO_RAD);
    pitch_gimbal_fsm.Update(low_in,0.59f*DEG_TO_RAD);
    pitch_gimbal_fsm.Update_Angle_Limit(0.59f*DEG_TO_RAD,0.59f*DEG_TO_RAD);
    assert(pitch_gimbal_fsm.Take_Limit_Reset_Flag()==0 && pitch_gimbal_fsm.Get_Target_Angle()>0.59f*DEG_TO_RAD);
    init(GIMBAL_STATUS_ANGLE,false,0.69f*DEG_TO_RAD,false,-67.5f*DEG_TO_RAD);
    pitch_gimbal_fsm.Update(low_in,0.69f*DEG_TO_RAD);
    pitch_gimbal_fsm.Update(low_in,0.69f*DEG_TO_RAD);
    pitch_gimbal_fsm.Update_Angle_Limit(0.69f*DEG_TO_RAD,0.69f*DEG_TO_RAD);
    assert(pitch_gimbal_fsm.Take_Limit_Reset_Flag()==1 && near(pitch_gimbal_fsm.Get_Target_Angle(),0.69f*DEG_TO_RAD));
    // Protect combined Kd*(v_des-v_fb)+feedforward, rather than t_ff alone.
    init(GIMBAL_STATUS_ANGLE);
    pitch_current_speed=-13.0f/PITCH_REMOTE_ANGLE_ENCODER_MIT_KD; step(true,2);
    assert(near(pitch_control_output,15) && pitch_motor.kd==PITCH_REMOTE_ANGLE_ENCODER_MIT_KD && pitch_motor.ff==2);
    init(GIMBAL_STATUS_ANGLE);
    pitch_current_speed=13.0f/PITCH_REMOTE_ANGLE_ENCODER_MIT_KD; step(true,-2);
    assert(near(pitch_control_output,-15) && pitch_motor.kd==PITCH_REMOTE_ANGLE_ENCODER_MIT_KD && pitch_motor.ff==-2);
    init(GIMBAL_STATUS_ANGLE);
    pitch_current_speed=-10; step(true,20);
    assert(pitch_control_output==27 && pitch_motor.kd==0 && pitch_motor.ff==27);
    init(GIMBAL_STATUS_ANGLE);
    pitch_current_speed=10; step(true,-20);
    assert(pitch_control_output==-27 && pitch_motor.kd==0 && pitch_motor.ff==-27);
    init(GIMBAL_STATUS_ANGLE,false,-95.7f*DEG_TO_RAD);
    step(true,-2);
    assert(pitch_motor.kd==0 && pitch_motor.ff==0);
    init(GIMBAL_STATUS_ANGLE);
    step(true,2);
    assert(pitch_motor.kd==PITCH_REMOTE_ANGLE_ENCODER_MIT_KD && pitch_motor.ff==2);

    // Normal angle mode with HI12 feedback runs host-side dual-loop PID pure torque (kd=0, vel=0).
    init(GIMBAL_STATUS_ANGLE,false,0.0f,false,-84.0f*DEG_TO_RAD);
    pitch_error=0.01f; pitch_current_speed=0.1f; step(true,1.0f);
    const float expected_vref = 12.0f * 0.01f;
    const float expected_tau_pid = (10.0f + 0.015f) * (expected_vref - 0.1f) + 1.0f;
    assert(pitch_motor.kd==0 && pitch_motor.velocity==0 && near(pitch_motor.ff,expected_tau_pid));
    assert(near(pitch_target_speed,expected_vref) && pitch_angle_lqi.feedback_ready==0 && pitch_vision_lqr.feedback_ready==0);
    assert(pitch_keymouse_speed_hi12_pid.getOutput()==0);

    init(GIMBAL_STATUS_SPEED,false,0.0f,false,-84.0f*DEG_TO_RAD);
    input.s1=Remote::MIDDLE; input.s2=Remote::DOWN; input.joystick_speed=-0.5f;
    pitch_gimbal_fsm.Update(input,0.0f);
    pitch_current_speed=0.2f; step();
    assert(pitch_motor.kd==PITCH_REMOTE_SPEED_MIT_KD && near(pitch_motor.velocity,-0.5f*PITCH_MAX_SPEED_RAD_S));

    // Vision mode with HI12 healthy runs YawAutoLqrEso pure torque (Kd=0, vel=0).
    auto enter_vision = [&](float angle, float enc_angle, bool use_encoder=false) {
        init(GIMBAL_STATUS_ANGLE,false,angle,use_encoder,enc_angle);
        Struct_Gimbal_Input vi={};
        vi.s1=Remote::UP; vi.s2=Remote::UP;
        vi.vision_ready=true; vi.vision_fresh=true; vi.vision_angle=angle;
        pitch_gimbal_fsm.Update(vi,angle);
        pitch_gimbal_fsm.Update(vi,angle);
    };
    enter_vision(0.0f,-84.0f*DEG_TO_RAD,false);
    assert(pitch_vision_lqr_cfg.j_kg_m2 > 0.05f && pitch_vision_lqr_cfg.b_nms_rad > 0.0f &&
           pitch_vision_lqr_cfg.tau_coulomb_nm > 1.0f);
    pitch_vision_lqr_cfg.j_kg_m2=0.2f;
    pitch_vision_lqr_cfg.torque_slew_enable=0U;
    pitch_error=0.01f; pitch_current_speed=0.1f;
    pitch_vision_vel_ref=0.2f; pitch_vision_acc_ref=0.5f;
    step(true,1.0f); // Tick 1 after reset syncs feedback.
    assert(pitch_motor.kd==0 && pitch_motor.velocity==0 && near(pitch_motor.ff,1.0f));
    step(true,1.0f); // Tick 2 computes LQR + inertia/viscous/coulomb feedforward + gravity.
    const float expected_tau = 35.0f*0.01f + 1.3f*(0.2f-0.1f) + 0.2f*0.5f
                               + pitch_vision_lqr_cfg.b_nms_rad*0.2f
                               + pitch_vision_lqr_cfg.tau_coulomb_nm*std::tanh(0.2f/pitch_vision_lqr_cfg.coulomb_smooth_rad_s)
                               + 1.0f;
    assert(pitch_motor.kd==0 && pitch_motor.velocity==0);
    assert(near(pitch_motor.ff,expected_tau) && near(pitch_control_output,expected_tau));

    // Vision pure-torque mode respects soft limit (10 Nm), +/-27 Nm hard limit, and -96.0 deg encoder limit.
    enter_vision(0.0f,-84.0f*DEG_TO_RAD,false);
    pitch_vision_lqr_cfg.torque_slew_enable=0U;
    step();
    pitch_error=1.0f; pitch_current_speed=-25.0f; step(true,0.0f);
    assert(pitch_motor.kd==0 && pitch_motor.velocity==0 && near(pitch_motor.ff,10.0f));

    enter_vision(-34.97f*DEG_TO_RAD,-95.7f*DEG_TO_RAD,false);
    pitch_vision_lqr_cfg.torque_slew_enable=0U;
    step();
    pitch_error=-0.05f; pitch_current_speed=0.0f; step();
    assert(pitch_motor.kd==0 && pitch_motor.velocity==0 && pitch_motor.ff==0 && pitch_control_output==0);

    // Vision mode in encoder fallback uses DM internal MIT speed damping.
    enter_vision(-1.45f,-1.45f,true);
    pitch_error=0.01f; pitch_current_speed=0.0f; step();
    assert(pitch_motor.kd==PITCH_REMOTE_ANGLE_ENCODER_MIT_KD && near(pitch_motor.velocity,0.1f));

    // KeyMouse RMB held enters GIMBAL_STATUS_VISION + pitch_vision_lqr; releasing RMB returns to dual-loop PID pure torque.
    init(GIMBAL_STATUS_ANGLE,true,0.0f,false,-84.0f*DEG_TO_RAD);
    Struct_Gimbal_Input km={};
    km.s1=Remote::MIDDLE; km.s2=Remote::MIDDLE; km.is_keymouse=true;
    km.vision_ready=true; km.vision_fresh=true; km.vision_angle=0.0f; km.mouse_right_held=false;
    pitch_gimbal_fsm.Update(km,0.0f);
    assert(pitch_gimbal_fsm.Get_Now_Status_Serial()==GIMBAL_STATUS_ANGLE);
    pitch_error=0.01f; step();
    const float expected_km_tau = (5.0f + 0.012f) * (22.0f * 0.01f);
    assert(pitch_motor.kd==0 && pitch_motor.velocity==0 && near(pitch_motor.ff,expected_km_tau));
    assert(pitch_vision_lqr.feedback_ready==0 && pitch_remote_speed_hi12_pid.getOutput()==0);

    km.mouse_right_held=true;
    pitch_gimbal_fsm.Update(km,0.0f);
    pitch_gimbal_fsm.Update(km,0.0f);
    assert(pitch_gimbal_fsm.Get_Now_Status_Serial()==GIMBAL_STATUS_VISION);
    pitch_vision_lqr_cfg.torque_slew_enable=0U;
    step();
    assert(pitch_remote_speed_hi12_pid.getOutput()==0 && pitch_keymouse_speed_hi12_pid.getOutput()==0);
    pitch_error=0.01f; pitch_current_speed=0.0f; step();
    assert(pitch_motor.kd==0 && pitch_motor.velocity==0 && near(pitch_motor.ff,0.35f));

    km.mouse_right_held=false;
    pitch_gimbal_fsm.Update(km,0.0f);
    assert(pitch_gimbal_fsm.Get_Now_Status_Serial()==GIMBAL_STATUS_ANGLE);
    pitch_error=0.01f; step();
    assert(pitch_vision_lqr.feedback_ready==0 && pitch_motor.kd==0 && near(pitch_motor.ff,expected_km_tau));
}
'''.replace("CONSTANTS", constants).replace("PIDS", pids).replace("LQR_CFG", lqr_cfg).replace("BLOCK", block)
        harness = harness.replace("MOUSE_MAPPING", mouse_mapping).replace("MOUSE_SCALE", mouse_scale)
        harness = '#include <initializer_list>\n' + harness
        with tempfile.TemporaryDirectory(prefix="pitch_mit_velocity_") as directory:
            cpp = Path(directory) / "test.cpp"
            exe = Path(directory) / "test.exe"
            # Distinct gains expose any cross-wired mode or feedback source.
            tuned = harness
            for name, gain in zip(kd_names, ("0.9", "1.0", "1.1", "1.2", "0.7")):
                tuned = re.sub(rf"{name} = [0-9.]+f", f"{name} = {gain}f", tuned)
            for source in (harness, tuned):
                cpp.write_text(source, encoding="utf-8")
                lqr_obj = Path(directory) / "yaw_auto_lqr_eso_controller.o"
                subprocess.run(["gcc", "-c",
                                (ROOT / "YAW_Auto_Controller-main/yaw_auto_lqr_eso_controller.c").as_posix(),
                                "-o", lqr_obj.as_posix()], check=True)
                subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra",
                                "-I", ROOT.as_posix(), "-I", (ROOT / "user/core/Alg/PID").as_posix(),
                                cpp.as_posix(), (ROOT / "user/core/Alg/PID/pid.cpp").as_posix(),
                                (ROOT / "user/core/Alg/FSM/alg_fsm.cpp").as_posix(),
                                lqr_obj.as_posix(),
                                "-o", exe.as_posix()], check=True)
                subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
