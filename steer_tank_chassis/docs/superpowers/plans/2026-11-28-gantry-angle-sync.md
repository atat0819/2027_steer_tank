# Gantry angle synchronization implementation plan

**Goal:** Add coarse, pairwise output-shaft angle synchronization without travel calibration.

**Architecture:** Keep one `GantryFSM` implementation and three instances. Pass each group's independent proportional gain through its constructor. Feed accumulated angles from the task into the FSM; keep velocity PI, command freshness, online gates and release braking in the task.

**Tech stack:** C++17, STM32H723, FreeRTOS, host g++, Keil Arm Compiler 6.

- [x] Extend `tests/gantry_manual_test.cpp` and add `tests/gantry_sync_test.py`. Verify independent gains/references, all four motor direction combinations, reversal, deadband, correction limits, zero gain, stop and disabled states. Replace old hard-coded CV/FG speeds with current tuning constants.
- [x] Run the new tests before implementation and confirm the missing synchronization API is reported.
- [x] Extend `fsm/gantry_fsm.hpp/.cpp`: constructor parameter `sync_kp`, two angle inputs to `Update`, per-instance initial angles, direction-normalized angle error, deadband and bounded P correction. Capture the reference once on the first authorized update; keep it across stop, reversal and temporary control loss.
- [x] Define three independent gains at `0.1 rpm/deg`, a common `10 deg` deadband and a correction limit of `20%` of base speed. No automatic homing, travel endpoints, position holding or trajectory tracking.
- [x] Update all three instances and angle input paths in `RtosTask/gantry_task.cpp`. Use a short critical section when copying both accumulated angle values because feedback is updated by the CAN receive callback.
- [x] Adapt `tests/gantry_braking_test.py` to execute the updated task blocks for both motor types. Check release braking, zero-current safety gates and pair-specific angle routing.
- [x] Run both host tests and the keyboard FSM regression. Build `MDK-ARM/tank_chassis.uvprojx`, target `tank_chassis`, with `D:/Keil5/Core/UV4/UV4.exe`; verify new compile/link/HEX output.
- [x] Review the changed files against pre-edit snapshots. Do not commit or flash. Report tuning defaults and the startup-alignment assumption.

Validation: both Python host runners and the keyboard FSM C++ test passed. Keil full rebuild reported `0 Error(s), 4 Warning(s)` and generated AXF/HEX; warnings refer to the unchanged `RemoteData_t` declaration in `RtosTask/remote_task.hpp`. Independent read-only review found no introduced defects. No firmware flashing or mechanical testing was performed.
