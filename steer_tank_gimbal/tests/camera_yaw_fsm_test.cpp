#include "../feeder_fsm/yaw_fsm.hpp"

#include <cassert>
#include <cmath>
#include <initializer_list>

namespace
{
constexpr float Rad(float deg) { return deg * 0.017453292519943295f; }
bool Near(float a, float b) { return std::fabs(a - b) < 0.00001f; }
}

int main()
{
    Yaw_FSM yaw;
    Struct_Yaw_Input input{};
    input.pitch_deg = -85.2f;
    input.is_keymouse = true;
    input.enabled = true;
    yaw.Update(input, Rad(-36.21f), 90U);
    assert(yaw.Get_Mode() == Yaw_FSM::Mode::Center && Near(yaw.Get_Target_Angle(), Rad(-36.21f)));
    yaw.Update(input, Rad(-36.21f), 100U);
    assert(Near(yaw.Get_Target_Angle(), Rad(-35.91f)));

    input.mouse_active = true;
    yaw.Update(input, Rad(-36.21f), 101U);
    assert(yaw.Is_Target_Valid() && Near(yaw.Get_Target_Angle(), Rad(-36.21f)));
    input.mouse_delta_x = 1000;
    yaw.Update(input, Rad(-34.21f), 102U);
    assert(Near(yaw.Get_Target_Angle(), Rad(-26.7f)));
    assert(yaw.Limit_Torque(0.2f, Rad(-26.7f)) == 0.0f);
    assert(Near(yaw.Limit_Torque(-0.2f, Rad(-26.0f)), -0.2f));
    input.mouse_delta_x = -1000;
    yaw.Update(input, Rad(-34.21f), 103U);
    assert(Near(yaw.Get_Target_Angle(), Rad(-42.5f)));
    assert(yaw.Limit_Torque(-0.2f, Rad(-42.5f)) == 0.0f);
    assert(Near(yaw.Limit_Torque(0.2f, Rad(-43.0f)), 0.2f));
    assert(Near(yaw.Limit_Torque(10.0f, Rad(-35.21f)), 10.0f));
    assert(Near(yaw.Limit_Torque(30.0f, Rad(-35.21f)), 27.0f));
    assert(Near(yaw.Limit_Torque(-30.0f, Rad(-35.21f)), -27.0f));

    input.mouse_active = false;
    yaw.Update(input, Rad(-40.0f), 104U);
    assert(Near(yaw.Get_Target_Angle(), Rad(-40.0f))); // Reanchor on release.
    yaw.Update(input, Rad(-40.0f), 114U);
    assert(Near(yaw.Get_Target_Angle(), Rad(-39.7f)));

    input.mouse_active = true;
    input.mouse_delta_x = 0;
    yaw.Update(input, Rad(-39.9f), 115U);
    assert(Near(yaw.Get_Target_Angle(), Rad(-39.9f)));
    input.mouse_active = false;
    yaw.Update(input, Rad(-33.21f), 116U);
    assert(Near(yaw.Get_Target_Angle(), Rad(-33.21f)));
    for (uint32_t tick = 126U; tick <= 316U; tick += 10U)
        yaw.Update(input, Rad(-34.21f), tick);
    assert(Near(yaw.Get_Target_Angle(), Rad(-35.21f)));

    input.enabled = false;
    yaw.Update(input, Rad(-33.21f), 317U);
    assert(!yaw.Is_Target_Valid() && yaw.Limit_Torque(-0.2f, Rad(-33.21f)) == 0.0f);
    input.enabled = true;
    yaw.Update(input, Rad(-33.21f), 318U);
    assert(yaw.Get_Mode() == Yaw_FSM::Mode::Center && Near(yaw.Get_Target_Angle(), Rad(-33.21f)));
    input.mouse_active = true;
    yaw.Update(input, NAN, 319U);
    assert(!yaw.Is_Target_Valid());
    yaw.Update(input, Rad(-25.0f), 320U);
    assert(yaw.Is_Target_Valid() && Near(yaw.Get_Target_Angle(), Rad(-26.7f)));
    assert(yaw.Limit_Torque(1.0f, Rad(-25.0f)) == 0.0f);
    assert(yaw.Limit_Torque(-1.0f, Rad(-25.0f)) == -1.0f);
    assert(yaw.Limit_Torque(1.0f, NAN) == 0.0f);

    input.is_keymouse = false;
    input.mouse_delta_x = 1000;
    yaw.Update(input, Rad(-33.21f), 321U);
    assert(yaw.Get_Mode() == Yaw_FSM::Mode::Center && Near(yaw.Get_Target_Angle(), Rad(-33.21f)));
    input.enabled = false;
    yaw.Update(input, Rad(-33.21f), 322U);
    assert(yaw.Get_Mode() == Yaw_FSM::Mode::Stop && !yaw.Is_Target_Valid());

    input.enabled = input.is_keymouse = true;
    // High travel: 1 degree on each side, interpolation and endpoint saturation.
    input.pitch_deg = -93.1f;
    yaw.Update(input, Rad(-35.21f), 323U);
    assert(Near(yaw.Get_Target_Angle(), Rad(-21.94f)));
    input.mouse_delta_x = -2000;
    input.pitch_deg = -89.15f;
    yaw.Update(input, Rad(-35.21f), 324U);
    assert(Near(yaw.Get_Target_Angle(), Rad(-45.06f)));
    input.pitch_deg = -98.5f;
    yaw.Update(input, Rad(-35.21f), 325U);
    assert(Near(yaw.Get_Target_Angle(), Rad(-48.8f)));
    input.mouse_delta_x = 2000;
    yaw.Update(input, Rad(-35.21f), 326U);
    assert(Near(yaw.Get_Target_Angle(), Rad(-22.3f)));

    // Descending into the transition forces Center even with the mouse held.
    input.pitch_deg = -84.9f;
    yaw.Update(input, Rad(-33.0f), 327U);
    assert(yaw.Get_Mode() == Yaw_FSM::Mode::Center);
    yaw.Update(input, Rad(-33.0f), 337U);
    assert(Near(yaw.Get_Target_Angle(), Rad(-33.3f)));
    for (float pitch : {-80.87f, -72.0f, -64.0f, -63.0f}) {
        input.pitch_deg = pitch;
        yaw.Update(input, Rad(-35.21f), 347U);
        assert(yaw.Get_Mode() == Yaw_FSM::Mode::Center);
        assert(Near(yaw.Get_Target_Angle(), Rad(-35.21f)));
        assert(yaw.Limit_Torque(-1.0f, Rad(-36.2f)) == 0.0f);
        assert(yaw.Limit_Torque(1.0f, Rad(-36.2f)) == 1.0f);
    }

    // Lift through the midpoint. Discard the handoff delta and anchor to feedback.
    input.pitch_deg = -83.035f;
    yaw.Update(input, Rad(-35.0f), 348U);
    assert(yaw.Get_Mode() == Yaw_FSM::Mode::Mouse);
    assert(Near(yaw.Get_Target_Angle(), Rad(-35.0f)));
    yaw.Update(input, Rad(-35.0f), 349U);
    assert(Near(yaw.Get_Target_Angle(), Rad(-30.955f)));
    input.mouse_delta_x = -2000;
    yaw.Update(input, Rad(-35.0f), 350U);
    assert(Near(yaw.Get_Target_Angle(), Rad(-38.855f)));
    input.pitch_deg = -82.5f;
    yaw.Update(input, Rad(-35.0f), 351U);
    assert(yaw.Get_Mode() == Yaw_FSM::Mode::Center);
    input.pitch_deg = -82.52f;
    yaw.Update(input, Rad(-35.0f), 352U);
    assert(yaw.Get_Mode() == Yaw_FSM::Mode::Center);
    input.pitch_deg = -83.0f;
    yaw.Update(input, Rad(-35.0f), 353U);
    assert(yaw.Get_Mode() == Yaw_FSM::Mode::Mouse);
    input.pitch_deg = NAN;
    yaw.Update(input, Rad(-35.21f), 354U);
    assert(!yaw.Is_Target_Valid());
}
