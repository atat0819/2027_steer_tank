from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]

class SwerveIntegrationTest(unittest.TestCase):
    def test_can_and_safety(self):
        s = (ROOT / 'RtosTask/can_send_task.cpp').read_text(encoding='utf-8')
        self.assertIn('GM6020<4> steer_motor(0x204, chassis_motor_idxs, 0x1FF)', s)
        self.assertIn('steer_direction[i] * voltage_raw', s)
        self.assertIn('frame.id >= 0x205 && frame.id <= 0x208', s)
        self.assertIn('steer_motor.Parse(frame)', s)
        config = (ROOT / 'fsm/chassis_fsm.hpp').read_text(encoding='utf-8')
        self.assertIn('SWERVE_CALIBRATED = true', config)
        self.assertIn('!SWERVE_CALIBRATED', s)
        self.assertIn('steer_motor.isConnected', s)
        self.assertIn('steer_motor.setCAN((int16_t)0', s)
        self.assertIn('steer_motor.sendCAN()', s)
        self.assertIn('chassis_force.Update(force_target, force_feedback, steer_angle', s)
        self.assertIn('chassis_force.GetCurrentComponents(steer_angle, translation, rotation, coordination)', s)
        self.assertIn('coordination[i] *= drive_direction[i];', s)
        self.assertIn('translation, rotation, coordination, V, poly_coeffs,', s)
        loop_body = s[s.index('for (;;)'):]
        self.assertEqual(loop_body.count('ChassisMotorSendCANChecked();'), 1)
        swerve_hdr = (ROOT / 'user/core/Alg/ChassisCalculation/SwerveForceControl.hpp').read_text(encoding='utf-8')
        self.assertIn('ShapeError', swerve_hdr)
        self.assertIn('wheel_kp', swerve_hdr)
        self.assertIn('GetCurrentComponents', swerve_hdr)
        self.assertIn('steer_lock_wheel_speed', swerve_hdr)
        self.assertNotIn('integral_limit', swerve_hdr)
        self.assertNotIn('float ki[3]', swerve_hdr)
        remote_src = (ROOT / 'RtosTask/remote_task.cpp').read_text(encoding='utf-8')
        self.assertIn('remoteController.SetDeadzone(66.0f);', remote_src)
        self.assertNotIn('remoteController.DeadzoneCompensation(remoteController.get_', remote_src)
        self.assertIn('drive_motor_id[4] = {1, 2, 3, 4}', config)
        self.assertIn('steer_direction[4] = {-1, -1, -1, -1}', config)
        self.assertIn('drive_direction[4] = {-1, 1, -1, 1}', config)
        self.assertIn('steer_motor_id[4] = {1, 2, 3, 4}', config)
        self.assertIn('const uint8_t chassis_motor_idxs[4] = {1, 2, 3, 4};', s)
        self.assertIn('steer_motor.setCAN(static_cast<int16_t>(steer_direction[i] * voltage_raw), steer_motor_id[i])', s)
        self.assertIn('chassis_motor.setCAN((int16_t)motor_output[i], drive_motor_id[i])', s)
        self.assertIn('chassis_motor.getVelocityRads(drive_motor_id[i])', s)
        self.assertIn('steer_motor.getAngleRad(steer_id)', s)
        self.assertIn('uint8_t motor_id = drive_motor_id[i];', s)
        self.assertIn('DEG_TO_RAD', config)
        self.assertIn('steer_zero_rad[4] =', config)
        self.assertIn('((can_tx_div++ & 1U) == 0U)', s)
        self.assertEqual(s.count('{2083.3333f, 0.0f, 0.0f, 25000.0f,'), 4)
        self.assertIn('-25000.0f, 25000.0f', s)
        self.assertNotIn('STEER_RAW_PER_AMP', s)

if __name__ == '__main__':
    unittest.main()
