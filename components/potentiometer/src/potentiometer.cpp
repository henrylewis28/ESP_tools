#include "potentiometer.h"
#include "esp_adc/adc_oneshot.h"

PotentiometerReader::PotentiometerReader(adc_channel_t channel):
CH(channel),
adc_handle(nullptr)
{
    // configure oneshot voltage reading
    adc_oneshot_unit_init_cfg_t unit_config = {};
    unit_config.unit_id = ADC_UNIT_1;
    unit_config.ulp_mode = ADC_ULP_MODE_DISABLE;

    adc_oneshot_new_unit(&unit_config, &adc_handle);

    adc_oneshot_chan_cfg_t channel_config = {};
    channel_config.atten = ADC_ATTEN_DB_12;
    channel_config.bitwidth = ADC_BITWIDTH_DEFAULT;
    adc_oneshot_config_channel(adc_handle, CH, &channel_config);
}

void PotentiometerReader::read(int& value){
    int raw = 0;
    adc_oneshot_read(adc_handle, CH, &raw);
    value = static_cast<int>(100*raw/4095.0);
    if (value < 0){
        value = 0;
    }
    if (value > 100){
        value = 100;
    }
}