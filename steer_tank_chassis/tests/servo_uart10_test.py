"""Check that the legacy UART10 driver remains available but inactive."""
from pathlib import Path
import re
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[1]
remote = (root / "RtosTask/remote_task.cpp").read_text(encoding="utf-8")
active = re.sub(r"//[^\n]*|/\*.*?\*/", "", remote, flags=re.S)
assert "chassis_to_arm.SendRemoteData(" not in active
assert "PowerData = sample" not in active
assert "PowerData_t" not in (root / "RtosTask/remote_task.hpp").read_text(encoding="utf-8")
assert "get_uart10()" not in (root / "RtosTask/can_send_task.cpp").read_text(encoding="utf-8")
task = (root / "RtosTask/transfer_image_task.cpp").read_text(encoding="utf-8")
assert "uart10" not in active and "uart10" not in task and "GetControlInputSnapshot()" in task
rtos = (root / "Core/Src/freertos.c").read_text(encoding="utf-8")
assert "xTaskCreate(transfer_image_task," in rtos
assert "start_transfer_image != pdPASS" in rtos
project_path = root / "MDK-ARM/tank_chassis.uvprojx"
project = ET.parse(project_path).getroot()
assert all("chassis_to_arm" not in f.findtext("FileName", "") for f in project.iter("File"))
for name in ("PwmServo.cpp", "PwmServo.hpp", "FashionStarServo_uart.cpp", "FashionStarServo_uart.hpp", "transfer_image_task.cpp",
             "transfer_image_task.hpp", "transfer_image_fsm.cpp", "transfer_image_fsm.hpp"):
    entries = [f for f in project.iter("File") if f.findtext("FileName") == name]
    assert len(entries) == 1, name
    assert (project_path.parent / entries[0].findtext("FilePath").replace("\\", "/")).is_file()
assert "PwmServo servo(&htim1, TIM_CHANNEL_3" in task
