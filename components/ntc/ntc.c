#include "ntc.h"
#include <math.h>
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#define NTC_R0      10000.0
#define NTC_BETA    3950.0
#define NTC_SERIES  10000.0
#define NTC_VCC_MV  3300
#define NTC_SAMPLES 32

static adc_oneshot_unit_handle_t adc;
static adc_cali_handle_t cali;
static adc_channel_t channel;

void ntc_init(void)
{
    adc_unit_t unit;
    adc_oneshot_io_to_channel(NTC_PIN, &unit, &channel);

    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1,
    };
    adc_oneshot_new_unit(&unit_cfg, &adc);

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    adc_oneshot_config_channel(adc, channel, &chan_cfg);

    adc_cali_line_fitting_config_t cali_cfg = {
        .unit_id = ADC_UNIT_1,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    adc_cali_create_scheme_line_fitting(&cali_cfg, &cali);
}

int ntc_raw(void)
{
    int sum = 0;
    for (int i = 0; i < NTC_SAMPLES; i++) {
        int value = 0;
        adc_oneshot_read(adc, channel, &value);
        sum += value;
    }
    return sum / NTC_SAMPLES;
}

double ntc_temp(void)
{
    int mv = 0;
    adc_cali_raw_to_voltage(cali, ntc_raw(), &mv);

    if (mv < 1) {
        mv = 1;
    }
    if (mv > NTC_VCC_MV - 1) {
        mv = NTC_VCC_MV - 1;
    }

    double r = NTC_SERIES * mv / (NTC_VCC_MV - mv);
    double inv_t = 1.0 / 298.15 + log(r / NTC_R0) / NTC_BETA;
    return 1.0 / inv_t - 273.15;
}