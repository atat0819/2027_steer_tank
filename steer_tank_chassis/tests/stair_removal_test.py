from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]


class StairRemovalTest(unittest.TestCase):
    def test_no_stair_task_in_runtime_or_watchdog(self):
        rtos = (ROOT / 'Core/Src/freertos.c').read_text(encoding='utf-8-sig')
        heartbeat = (ROOT / 'Core/Inc/watchdog_heartbeat.h').read_text(encoding='utf-8-sig')
        self.assertNotIn('up_stair_task', rtos)
        self.assertNotIn('WATCHDOG_TASK_UP_STAIR', heartbeat)
        self.assertIn('WATCHDOG_TASK_GANTRY', heartbeat)

    def test_gantry_readiness_and_normal_chassis_power_remain(self):
        can = (ROOT / 'RtosTask/can_send_task.cpp').read_text(encoding='utf-8-sig')
        gantry = (ROOT / 'RtosTask/gantry_task.cpp').read_text(encoding='utf-8-sig')
        self.assertNotIn('stair_retract_power_split', can)
        self.assertNotIn('front_4340.Parse', can)
        self.assertNotIn('rear_6248.Parse', can)
        self.assertIn('chassis_power_allocator.Allocate(', can)
        self.assertIn('dm_motor_control_ready = true', can)
        self.assertIn('while (!dm_motor_control_ready)', gantry)


if __name__ == '__main__':
    unittest.main()
