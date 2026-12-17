#ifndef SINGLE_SHOT_HEAT_LIMITER_HPP
#define SINGLE_SHOT_HEAT_LIMITER_HPP

#include <stdint.h>

namespace ALG
{
namespace FireControl
{

struct SingleShotHeatConfig
{
    float projectile_heat;
    float default_heat_limit;
    float default_cooling_rate;
    float initial_heat;

    SingleShotHeatConfig();
};

class SingleShotHeatLimiter
{
public:
    explicit SingleShotHeatLimiter(
        const SingleShotHeatConfig &config = SingleShotHeatConfig());

    void Init();

    void UpdateJudgeData(bool referee_online,
                         bool data_received,
                         uint16_t cooling_rate,
                         uint16_t heat_limit,
                         uint16_t current_heat,
                         uint32_t now_tick_ms);

    bool CanStartShot(bool bypass_heat_limit) const;

    bool NotifyShotFired(bool bypass_heat_limit, uint32_t now_tick_ms);

    bool IsRefereeOnline() const;
    bool IsDataReceived() const;
    float GetEstimatedHeat() const;
    float GetHeatLimit() const;
    float GetRemainingHeat() const;
    float GetCoolingRate() const;

private:
    void AdvanceCooling(uint32_t now_tick_ms);
    void RefreshRemainingHeat();
    bool IsConfigurationValid() const;

private:
    SingleShotHeatConfig config_;
    bool referee_online_;
    bool data_received_;
    bool configuration_valid_;

    float estimated_heat_;
    float heat_limit_;
    float cooling_rate_;
    float remaining_heat_;
    uint32_t last_update_tick_ms_;
};

}
}

#endif
