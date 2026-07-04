#include "BME280.hpp"
#include <debug.h>
namespace bme280 {

    static int wait_status_clear(bme280_t *dev, uint8_t mask, uint32_t timeout) {
        uint8_t status = 0;
        do {
            if (!dev->bus.read(dev->bus.ctx, dev->addr, REG_STATUS, &status, 1)) { return 0; }
            if (--timeout == 0) { return 0; }
        } while (status & mask);

        return 1;
    }

    int bme280_reset(bme280_t *dev) {
        if (!dev->delay_ms) { return 0; }

        uint8_t cmd = CMD_RESET;
        if (!dev->bus.write(dev->bus.ctx, dev->addr, REG_RESET, &cmd, 1)) { return 0; }

        // Datasheet: startup time after reset is ~2ms before registers are valid
        // Give a little headroom before we start polling the status.

        // Datasheet: startup time after reset is ~2ms before registers are valid
        // Give a little headroom before we start polling the status.
        dev->delay_ms(dev->delay_ctx, 5);

        // im_update clears once the sensor finishes copying its factory calibration
        // from NVM into the readable registers - reading calibration before this 
        // completes would race the copy.
        return wait_status_clear(dev, STATUS_IM_UPDATE, 100000);
    }

    static int read_calibration(bme280_t *dev) {
        uint8_t raw_tp[24] = {0};
        if (!dev->bus.read(dev->bus.ctx, dev->addr, REG_CALIB_T_P, raw_tp, 24)) { return 0; }

        calib_t &c = dev->calib;
        c.dig_T1 = (uint16_t)(raw_tp[0]  | (raw_tp[1]  << 8));
        c.dig_T2 = (int16_t) (raw_tp[2]  | (raw_tp[3]  << 8));
        c.dig_T3 = (int16_t) (raw_tp[4]  | (raw_tp[5]  << 8));
        c.dig_P1 = (uint16_t)(raw_tp[6]  | (raw_tp[7]  << 8));
        c.dig_P2 = (int16_t) (raw_tp[8]  | (raw_tp[9]  << 8));
        c.dig_P3 = (int16_t) (raw_tp[10] | (raw_tp[11] << 8));
        c.dig_P4 = (int16_t) (raw_tp[12] | (raw_tp[13] << 8));
        c.dig_P5 = (int16_t) (raw_tp[14] | (raw_tp[15] << 8));
        c.dig_P6 = (int16_t) (raw_tp[16] | (raw_tp[17] << 8));
        c.dig_P7 = (int16_t) (raw_tp[18] | (raw_tp[19] << 8));
        c.dig_P8 = (int16_t) (raw_tp[20] | (raw_tp[21] << 8));
        c.dig_P9 = (int16_t) (raw_tp[22] | (raw_tp[23] << 8));
        

        uint8_t h1 = 0;
        if (!dev->bus.read(dev->bus.ctx, dev->addr, REG_DIG_H1, &h1, 1)) { return 0; }
        c.dig_H1 = h1;
 
        uint8_t raw_h[7] = {0};
        if (!dev->bus.read(dev->bus.ctx, dev->addr, REG_CALIB_H, raw_h, 7)) { return 0; }
 
        c.dig_H2 = (int16_t)(raw_h[0] | (raw_h[1] << 8));
        c.dig_H3 = raw_h[2];
        // dig_H4/H5 are packed as 12-bit values sharing a nibble - see datasheet 4.2.2
        c.dig_H4 = (int16_t)((raw_h[3] << 4) | (raw_h[4] & 0x0F));
        c.dig_H5 = (int16_t)((raw_h[5] << 4) | (raw_h[4] >> 4));
        c.dig_H6 = (int8_t)raw_h[6];
 
        return 1;
     }


    int bme280_init(bme280_t *dev, uint8_t addr,
                     Oversampling osrs_t, Oversampling osrs_p,
                     Oversampling osrs_h, Mode mode,
                     Filter filter, StandbyTimeMs standby) {
        dev->addr   = addr;
        dev->t_fine = 0;
 
        // Reseting the device first, so we are starting from a known state regardless of
        // what mode/config the sensor was left in by a pervious run or a partial init
        // also handles the im_update wait for us.
        if (!bme280_reset(dev)) { return 0; }

        uint8_t chip_id = 0;
        if (!dev->bus.read(dev->bus.ctx, dev->addr, REG_CHIP_ID, &chip_id, 1)) { return 0; }
        if (chip_id != CHIP_ID_EXPECTED) { return 0; }
        dev->chip_id = chip_id;

        if (!read_calibration(dev)) { return 0; }
 
        // ctrl_hum MUST be written before ctrl_meas - the datasheet is explicit
        // that a write to ctrl_hum only takes effect after ctrl_meas is written.
        uint8_t ctrl_hum = static_cast<uint8_t>(osrs_h) & 0x07;
        if (!dev->bus.write(dev->bus.ctx, dev->addr, REG_CTRL_HUM, &ctrl_hum, 1)) { return 0; }
 
        // config (t_sb, filter) should be set before ctrl_meas puts the sensor
        // into Normal/Forced mode - writes to config are ignored while a
        // measurement is in progress.
        uint8_t config = (uint8_t)((static_cast<uint8_t>(standby) << 5) |
                                    (static_cast<uint8_t>(filter) << 2));
        if (!dev->bus.write(dev->bus.ctx, dev->addr, REG_CONFIG, &config, 1)) { return 0; }
 
        // Saved without the mode bits so bme280_trigger_forced() can OR in
        // Mode::Forced later without needing your osrs settings passed again.
        dev->ctrl_meas_osrs = (uint8_t)((static_cast<uint8_t>(osrs_t) << 5) |
                                         (static_cast<uint8_t>(osrs_p) << 2));
 

        uint8_t ctrl_meas = dev->ctrl_meas_osrs | static_cast<uint8_t>(mode);
        if (!dev->bus.write(dev->bus.ctx, dev->addr, REG_CTRL_MEAS, &ctrl_meas, 1)) { return 0; }
 
        return 1;
    }
 
    int bme280_trigger_forced(bme280_t *dev) {
        uint8_t ctrl_meas = dev->ctrl_meas_osrs | static_cast<uint8_t>(Mode::Forced);
        return dev->bus.write(dev->bus.ctx, dev->addr, REG_CTRL_MEAS, &ctrl_meas, 1);
    }
 
    int bme280_wait_data_ready(bme280_t *dev) {
        return wait_status_clear(dev, STATUS_MEASURING, 100000);
    }
 
    int bme280_read_forced(bme280_t *dev, measurement_t *out) {
        if (!bme280_trigger_forced(dev)) { return 0; }
        if (!bme280_wait_data_ready(dev)) { return 0; }
        return bme280_read(dev, out);
    }
 
    // --- Compensation formulas, straight from the Bosch BME280 datasheet
    //     (section 4.2.3, 32-bit/64-bit integer implementation).
    //     DO NOT MODIFY . --- 
    static int32_t compensate_temperature(bme280_t *dev, int32_t adc_T) {
        const calib_t &c = dev->calib;
        int32_t var1 = ((((adc_T >> 3) - ((int32_t)c.dig_T1 << 1))) * (int32_t)c.dig_T2) >> 11;
        int32_t var2 = (((((adc_T >> 4) - (int32_t)c.dig_T1) *
                          ((adc_T >> 4) - (int32_t)c.dig_T1)) >> 12) * (int32_t)c.dig_T3) >> 14;
        dev->t_fine = var1 + var2;
        return (dev->t_fine * 5 + 128) >> 8;  // degC * 100
    }
 
    static uint32_t compensate_pressure(bme280_t *dev, int32_t adc_P) {
        const calib_t &c = dev->calib;
        int64_t var1 = (int64_t)dev->t_fine - 128000;
        int64_t var2 = var1 * var1 * (int64_t)c.dig_P6;
        var2 += (var1 * (int64_t)c.dig_P5) << 17;
        var2 += ((int64_t)c.dig_P4) << 35;
        var1 = ((var1 * var1 * (int64_t)c.dig_P3) >> 8) + ((var1 * (int64_t)c.dig_P2) << 12);
        var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)c.dig_P1) >> 33;
 
        if (var1 == 0) { return 0; } // avoid divide-by-zero (datasheet-mandated guard)
 
        int64_t p = 1048576 - adc_P;
        p = (((p << 31) - var2) * 3125) / var1;
        var1 = ((int64_t)c.dig_P9 * (p >> 13) * (p >> 13)) >> 25;
        var2 = ((int64_t)c.dig_P8 * p) >> 19;
        p = ((p + var1 + var2) >> 8) + ((int64_t)c.dig_P7 << 4);
 
        return (uint32_t)p; // Pa, Q24.8
    }
 
    static uint32_t compensate_humidity(bme280_t *dev, int32_t adc_H) {
        const calib_t &c = dev->calib;
        int32_t v_x1 = dev->t_fine - 76800;
 
        v_x1 = (((((adc_H << 14) - ((int32_t)c.dig_H4 << 20) - ((int32_t)c.dig_H5 * v_x1)) +
                  16384) >> 15) *
                (((((((v_x1 * (int32_t)c.dig_H6) >> 10) *
                     (((v_x1 * (int32_t)c.dig_H3) >> 11) + 32768)) >> 10) +
                   2097152) * (int32_t)c.dig_H2 + 8192) >> 14));
 
        v_x1 -= (((((v_x1 >> 15) * (v_x1 >> 15)) >> 7) * (int32_t)c.dig_H1) >> 4);
        v_x1 = (v_x1 < 0) ? 0 : v_x1;
        v_x1 = (v_x1 > 419430400) ? 419430400 : v_x1;
 
        return (uint32_t)(v_x1 >> 12); // %RH, Q22.10
    }
 
 
    int bme280_read(bme280_t *dev, measurement_t *out) {
        uint8_t raw[8] = {0};
        if (!dev->bus.read(dev->bus.ctx, dev->addr, REG_DATA_START, raw, 8)) { return 0; }
 
        int32_t adc_P = ((int32_t)raw[0] << 12) | ((int32_t)raw[1] << 4) | (raw[2] >> 4);
        int32_t adc_T = ((int32_t)raw[3] << 12) | ((int32_t)raw[4] << 4) | (raw[5] >> 4);
        int32_t adc_H = ((int32_t)raw[6] << 8)  | raw[7];
 
        // Temperature must be compensated first - it sets t_fine, which
        // pressure and humidity compensation both depend on.
        out->temperature_cC  = compensate_temperature(dev, adc_T);
        out->pressure_Q24_8  = compensate_pressure(dev, adc_P);
        out->humidity_Q22_10 = compensate_humidity(dev, adc_H);
 
        return 1;
    }

    int bme280_sleep(bme280_t *dev) {
        uint8_t ctrl_meas = dev->ctrl_meas_osrs | static_cast<uint8_t>(Mode::Sleep);
        return dev->bus.write(dev->bus.ctx, dev->addr, REG_CTRL_MEAS, &ctrl_meas, 1);
    }
    
} // namespace bme280