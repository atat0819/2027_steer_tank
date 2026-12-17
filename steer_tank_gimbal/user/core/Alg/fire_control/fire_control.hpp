#ifndef FIRE_CONTROL_HPP
#define FIRE_CONTROL_HPP

#include <stdint.h>

namespace ALG
{
namespace FireControl
{

struct FireControlConfig
{
    float projectile_heat;
    float max_fire_hz;
    float safety_reserve_shots;
    uint32_t referee_timeout_ms;
    uint32_t max_plan_ticks;

    FireControlConfig();
};

class HeatLimitedFireControl
{
public:
    explicit HeatLimitedFireControl(const FireControlConfig &config = FireControlConfig());

    void Init();

    void SetProjectileHeat(float projectile_heat);
    void SetMaxFireHz(float max_fire_hz);

    void UpdateJudgeData(bool data_received,
                         uint16_t cooling_rate,
                         uint16_t heat_limit,
                         uint16_t current_heat,
                         uint32_t last_update_tick_ms,
                         uint32_t now_tick_ms);

    void Update(bool continuous_trigger_active, uint32_t now_tick_ms);

    bool CanStartShot() const;
    bool IsJudgeDataValid() const;
    float GetTargetFireHz() const;

    float GetCurrentHeat() const;
    float GetHeatLimit() const;
    float GetRemainingHeat() const;
    float GetCoolingRate() const;
    float GetPlannedFireHz() const;
    uint32_t GetShootTime() const;
    uint32_t GetShootTimeLimit() const;

private:
    void ResetPlan();
    void StartPlan(uint32_t now_tick_ms);
    void Advance100ms();
    bool IsConfigurationValid() const;
    bool IsRefereeDataFresh(uint32_t now_tick_ms, uint32_t last_update_tick_ms) const;

private:
    FireControlConfig config_;

    bool judge_data_valid_;
    bool continuous_trigger_active_;
    bool plan_active_;

    float current_heat_;
    float heat_limit_;
    float remaining_heat_;
    float cooling_rate_;
    float planned_fire_hz_;
    float target_fire_hz_;

    uint32_t last_plan_tick_ms_;
    uint32_t shoot_time_;
    uint32_t shoot_time_limit_;
};

}
}

#endif
