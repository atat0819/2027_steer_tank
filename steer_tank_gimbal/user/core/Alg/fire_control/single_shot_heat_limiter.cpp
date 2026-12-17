#include "single_shot_heat_limiter.hpp"

namespace ALG
{
namespace FireControl
{
namespace
{
constexpr float kMinPositive = 0.001f;
constexpr float kShotHeatSafetyReserve = 15.0f;
}

SingleShotHeatConfig::SingleShotHeatConfig()
    : projectile_heat(100.0f),
      default_heat_limit(20000.0f),
      default_cooling_rate(2000.0f),
      initial_heat(0.0f)
{
}

SingleShotHeatLimiter::SingleShotHeatLimiter(const SingleShotHeatConfig &config)
    : config_(config)
{
    Init();
}

void SingleShotHeatLimiter::Init()
{
    referee_online_ = false;
    data_received_ = false;
    configuration_valid_ = IsConfigurationValid();

    estimated_heat_ = config_.initial_heat;
    heat_limit_ = config_.default_heat_limit;
    cooling_rate_ = config_.default_cooling_rate;
    remaining_heat_ = 0.0f;
    last_update_tick_ms_ = 0U;
    RefreshRemainingHeat();
}

void SingleShotHeatLimiter::UpdateJudgeData(bool referee_online,
                                             bool data_received,
                                             uint16_t cooling_rate,
                                             uint16_t heat_limit,
                                             uint16_t current_heat,
                                             uint32_t now_tick_ms)
{
    configuration_valid_ = IsConfigurationValid();
    data_received_ = data_received;

    AdvanceCooling(now_tick_ms);

    const bool online_sample = configuration_valid_ &&
                               data_received &&
                               referee_online &&
                               heat_limit > 0U &&
                               current_heat <= heat_limit;
    referee_online_ = online_sample;

    if (online_sample)
    {
        heat_limit_ = static_cast<float>(heat_limit);
        cooling_rate_ = static_cast<float>(cooling_rate);
        estimated_heat_ = static_cast<float>(current_heat);
    }
    else
    {
        if (heat_limit_ <= kMinPositive)
        {
            heat_limit_ = config_.default_heat_limit;
        }
        if (cooling_rate_ < 0.0f)
        {
            cooling_rate_ = config_.default_cooling_rate;
        }
    }

    RefreshRemainingHeat();
}

bool SingleShotHeatLimiter::CanStartShot(bool bypass_heat_limit) const
{
    if (!configuration_valid_ || bypass_heat_limit)
    {
        return configuration_valid_;
    }

    const float safe_heat_limit = heat_limit_ - kShotHeatSafetyReserve;
    return safe_heat_limit > 0.0f &&
           estimated_heat_ + config_.projectile_heat <= safe_heat_limit;
}

bool SingleShotHeatLimiter::NotifyShotFired(bool bypass_heat_limit,
                                            uint32_t now_tick_ms)
{
    AdvanceCooling(now_tick_ms);
    RefreshRemainingHeat();

    if (!CanStartShot(bypass_heat_limit))
    {
        return false;
    }

    estimated_heat_ += config_.projectile_heat;
    RefreshRemainingHeat();
    return true;
}

bool SingleShotHeatLimiter::IsRefereeOnline() const
{
    return referee_online_;
}

bool SingleShotHeatLimiter::IsDataReceived() const
{
    return data_received_;
}

float SingleShotHeatLimiter::GetEstimatedHeat() const
{
    return estimated_heat_;
}

float SingleShotHeatLimiter::GetHeatLimit() const
{
    return heat_limit_;
}

float SingleShotHeatLimiter::GetRemainingHeat() const
{
    return remaining_heat_;
}

float SingleShotHeatLimiter::GetCoolingRate() const
{
    return cooling_rate_;
}

void SingleShotHeatLimiter::AdvanceCooling(uint32_t now_tick_ms)
{
    if (last_update_tick_ms_ == 0U)
    {
        last_update_tick_ms_ = now_tick_ms;
        return;
    }

    const uint32_t elapsed_ms = static_cast<uint32_t>(now_tick_ms - last_update_tick_ms_);
    estimated_heat_ -= cooling_rate_ * (static_cast<float>(elapsed_ms) * 0.001f);
    if (estimated_heat_ < 0.0f)
    {
        estimated_heat_ = 0.0f;
    }
    last_update_tick_ms_ = now_tick_ms;
}

void SingleShotHeatLimiter::RefreshRemainingHeat()
{
    remaining_heat_ = heat_limit_ - estimated_heat_;
    if (remaining_heat_ < 0.0f)
    {
        remaining_heat_ = 0.0f;
    }
}

bool SingleShotHeatLimiter::IsConfigurationValid() const
{
    return config_.projectile_heat > kMinPositive &&
           config_.default_heat_limit > kMinPositive &&
           config_.default_cooling_rate >= 0.0f &&
           config_.initial_heat >= 0.0f;
}

}
}
