#ifndef BMI088_CONFIG_H
#define BMI088_CONFIG_H

/* Default is ON. Runtime switch: g_bmi088_heater_enable (0/1). */
#ifndef BMI088_HEATER_DEFAULT_ENABLE
#define BMI088_HEATER_DEFAULT_ENABLE 1
#endif

#define BMI088_HEATER_TARGET_C 50.0f
#define BMI088_HEATER_PREHEAT_COMPARE 1000U /* Nominal preheat at 25.2 V. */
#define BMI088_HEATER_MAX_COMPARE 10000U /* Donor limit after voltage compensation. */
#define BMI088_HEATER_NOMINAL_VOLTAGE 25.2f
#define BMI088_SUPPLY_ADC_REFERENCE_V 3.3f
#define BMI088_SUPPLY_DIVIDER_RATIO 11.0f
#define BMI088_CALIBRATION_MAX_DRIFT_DEG_MIN 0.1f

#endif
