#pragma once

#include "esp_adc/adc_oneshot.h"

class PotentiometerReader{
    private:
        adc_channel_t CH;
        adc_oneshot_unit_handle_t adc_handle;

    public:
        PotentiometerReader(adc_channel_t channel);
        void read(int& value);

};