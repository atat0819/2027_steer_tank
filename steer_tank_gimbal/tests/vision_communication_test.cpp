#include <cassert>
#include <cmath>
#include <cstring>
#include <limits>
#include "../../rs485_protocol.hpp"

static uint32_t fake_tick;
extern "C" uint32_t HAL_GetTick(void) { return fake_tick; }
#include "../communication_between_boards/vision_target.cpp"

static void put_float(uint8_t *data, float value) { memcpy(data, &value, 4); }
static float get_float(const uint8_t *data) { float value; memcpy(&value, data, 4); return value; }
static void finish(uint8_t *data, unsigned size)
{
    BoardLink::put16(data + size - 2, BoardLink::crc16(data, size - 2));
}

int main()
{
    using namespace BoardLink;
    assert(crc16(reinterpret_cast<const uint8_t *>("123456789"), 9) == 0x6f91);
    static_assert(kChassisSize == 66 && kGimbalSize == 34, "fixed board frame sizes");
    uint8_t target[kVisionSize] = {'S', 'P', 2, 0};
    const float values[] = {7.0f, 0.1f, 0.2f, -0.4f, -0.1f, -0.2f};
    for (unsigned i = 0; i < 6; ++i) put_float(target + 4 + i * 4, values[i]);
    finish(target, sizeof(target));
    assert(visionValid(target));
    BSP::Vision::VisionTarget comm;
    fake_tick = 50;
    comm.ParseRxData(target, 8);
    assert(!comm.IsDataFresh());
    comm.ParseRxData(target + 8, 22, 20);
    assert(comm.IsVisionReady() && comm.IsDataFresh());
    assert(comm.GetMode() == 2 && comm.GetYawAngle() == 7.0f);
    assert(comm.GetPitchAngle() == -0.4f && comm.GetYawVelocity() == 0.1f);
    assert(comm.GetPitchVelocity() == -0.1f && comm.GetYawAcceleration() == 0.2f);
    assert(comm.GetPitchAcceleration() == -0.2f);
    {
        const auto snap = comm.GetSnapshot();
        assert(snap.valid && snap.fresh && snap.mode == 2);
        assert(snap.yaw_angle == 7.0f && snap.yaw_velocity == 0.1f && snap.yaw_acceleration == 0.2f);
        assert(snap.pitch_angle == -0.4f && snap.pitch_velocity == -0.1f && snap.pitch_acceleration == -0.2f);
    }
    fake_tick = 130;
    assert(!comm.IsDataFresh());
    assert(comm.GetSnapshot().valid && !comm.GetSnapshot().fresh);
    target[4] ^= 1;
    comm.ParseRxData(target, sizeof(target));
    assert(!comm.IsDataFresh() && comm.GetYawAngle() == 7.0f);
    target[4] ^= 1;
    uint8_t noisy[61] = {0xff};
    memcpy(noisy + 1, target, 30); memcpy(noisy + 31, target, 30);
    comm.ParseRxData(noisy, sizeof(noisy));
    assert(comm.IsDataFresh());
    target[2] = 0; finish(target, sizeof(target));
    comm.ParseRxData(target, sizeof(target));
    assert(comm.GetMode() == 0 && !comm.IsVisionReady());
    assert(!comm.GetSnapshot().valid && comm.GetSnapshot().mode == 0);
    target[2] = 3; finish(target, sizeof(target));
    assert(!visionValid(target));
    target[2] = 1;
    put_float(target + 8, std::numeric_limits<float>::infinity());
    finish(target, sizeof(target)); assert(!visionValid(target));
    put_float(target + 8, values[1]); finish(target, sizeof(target));

    ChassisData chassis{};
    chassis.vision_sequence = 65535; chassis.vision_age_ms = 40;
    memcpy(chassis.vision, target, 30);
    uint8_t forward[kChassisSize]; encodeChassis(forward, chassis);
    ChassisData decoded{};
    assert(decodeChassis(forward, decoded));
    assert(forward[0] == 0x91 && forward[1] == 0x78);
    assert(get16(forward + 30) == 65535 && get16(forward + 32) == 40);
    assert(memcmp(forward + 34, target, 30) == 0 && decoded.vision_age_ms == 40);
    forward[35] ^= 1; assert(!decodeChassis(forward, decoded));

    GimbalData feedback{};
    feedback.sequence = 123; feedback.age_ms = 3;
    feedback.mode = 1; feedback.valid_flags = kFeedbackAllValid;
    feedback.q[0] = 1.0f; feedback.yaw_encoder = 0.1f; feedback.pitch_encoder = -0.2f;
    uint8_t reverse[kGimbalSize]; encodeGimbal(reverse, feedback);
    GimbalData feedback_copy{}; assert(decodeGimbal(reverse, feedback_copy));
    assert(reverse[0] == 0x78 && reverse[1] == 0x91);
    assert(get_float(reverse + 8) == 1.0f && get_float(reverse + 24) == 0.1f);
    assert(get_float(reverse + 28) == -0.2f && feedback_copy.sequence == 123);
    reverse[24] ^= 1; assert(!decodeGimbal(reverse, feedback_copy));

    uint8_t robot[kRobotSize]; encodeRobot(robot, feedback, 2);
    assert(sizeof(robot) == 36 && robot[0] == 'S' && robot[1] == 'P');
    assert(robot[2] == 1 && robot[3] == 2 && get_float(robot + 4) == 1.0f);
    assert(get_float(robot + 20) == 0.1f && get_float(robot + 24) == -0.2f);
    assert(get_float(robot + 28) == 16.2f && get16(robot + 32) == 0);
    assert(get16(robot + 34) == crc16(robot, 34));
}
