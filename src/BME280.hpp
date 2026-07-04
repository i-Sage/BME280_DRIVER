#pragma once

#include <cstdint>
#include "I2C_Driver.hpp"

namespace bme280 {
    // ================================================================================ //
    /*                                 REGISTER MAPS                                    */
    // ================================================================================ //

    constexpr uint8_t REG_CHIP_ID       = 0xD0;
    constexpr uint8_t REG_RESET         = 0xE0;
    constexpr uint8_t REG_CALIB_T_P     = 0x88;  // 24 bytes: dig_T1..dig_P9
    constexpr uint8_t REG_DIG_H1        = 0xA1;  // 1 byte
    constexpr uint8_t REG_CALIB_H       = 0xE1;  // 7 bytes: dig_H2..dig_H6
    constexpr uint8_t REG_CTRL_HUM      = 0xF2;
    constexpr uint8_t REG_STATUS        = 0xF3;
    constexpr uint8_t REG_CTRL_MEAS     = 0xF4;
    constexpr uint8_t REG_CONFIG        = 0xF5;
    constexpr uint8_t REG_DATA_START    = 0xF7;  // 8 bytes: press/temp/hum, msb..lsb
    
    constexpr uint8_t CHIP_ID_EXPECTED  = 0x60;
    constexpr uint8_t CMD_RESET         = 0xB6;

    constexpr uint8_t STATUS_MEASURING  = 0x08;   // 1 = a conversion in progress
    constexpr uint8_t STATUS_IM_UPDATE  = 0x01;   // 1 = NVM->register calib copy still in progress


     
    // ================================================================================ //
    /*                          PLATFORM DELAY INTERFACE                                */
    // ================================================================================ //
    //
    // Same idea as i2c_bus_t's function pointers: bme280_reset() needs to wait
    // out the sensor's post-reset startup time, but that wait is a platform
    // primitive (SysTick, RTOS sleep, etc.), not something the sensor driver
    // should know how to do itself. A backend supplies one of these, plus an
    // opaque ctx, the same way i2c::I2C1_GetBus() supplies i2c_write_fn/i2c_read_fn.
    //
    using delay_ms_fn = void (*)(void *ctx, uint32_t ms);
 


    // ================================================================================ //
    /*           OSRS_X OVERSAMPLING SETTINGS (ctrl_hum / ctrl_meas fields)             */
    // ================================================================================ //

    enum class Oversampling : uint8_t {
        Skip = 0b000,
        X1   = 0b001,
        X2   = 0b010,
        X4   = 0b011,
        X8   = 0b100,
        X16  = 0b101,
    };

    // ================================================================================ //
    /*                                       MODE                                       */ 
    // ================================================================================ //

    enum class Mode : uint8_t {
        Sleep  = 0b00,
        Forced = 0b01,
        Normal = 0b11,
    };


    // ================================================================================ //
    /*                             IIR FILTER COEFFICIENTS                              */ 
    // ================================================================================ //

    enum class Filter : uint8_t {
        Off = 0b000,
        X2  = 0b001,
        X4  = 0b010,
        X8  = 0b011,
        X16 = 0b100,
    };

    // ================================================================================ //
    /*                 STANDBY TIME BETWEEN SAMPLES IN NORMAL MODE                      */ 
    // ================================================================================ //

    enum class StandbyTimeMs : uint8_t {
        Ms0_5   = 0b000,
        Ms62_5  = 0b001,
        Ms125   = 0b010,
        Ms250   = 0b011,
        Ms500   = 0b100,
        Ms1000  = 0b101,
        Ms10    = 0b110,
        Ms20    = 0b111,
    };
    

    // ================================================================================ //
    /*       Calibration data, as laid out in the datasheet (0x88-0xA1, 0xE1-0xE7)      */
    // ================================================================================ //

    struct calib_t {
        uint16_t dig_T1;
        int16_t  dig_T2;
        int16_t  dig_T3;
    
        uint16_t dig_P1;
        int16_t  dig_P2;
        int16_t  dig_P3;
        int16_t  dig_P4;
        int16_t  dig_P5;
        int16_t  dig_P6;
        int16_t  dig_P7;
        int16_t  dig_P8;
        int16_t  dig_P9;
    
        uint8_t  dig_H1;
        int16_t  dig_H2;
        uint8_t  dig_H3;
        int16_t  dig_H4;
        int16_t  dig_H5;
        int8_t   dig_H6;
    };
     
    struct bme280_t {
        calib_t        calib;
        i2c::i2c_bus_t bus;
        // shared temp/pressure/humidity compensation state
        int32_t        t_fine;     

        uint8_t        addr;
        uint8_t        chip_id;
        
        // reused so bme280_trigger_forced() doesn't need 
        // us to repeat over sampling settings
        uint8_t        ctrl_meas_osrs; 

        // Platform delay hook - must be set before bme280_init()/bme280_reset().
        // e.g.: dev.delay_ms = my_platform_delay; dev.delay_ctx = nullptr;
        delay_ms_fn    delay_ms;
        void           *delay_ctx;
    };

    struct measurement_t {
        int32_t  temperature_cC;  // degrees C * 100
        uint32_t pressure_Q24_8;  // Pa, Q24.8 fixed point
        uint32_t humidity_Q22_10; // %RH, Q22.10 fixed point
    };

    // dev->bus must already be set (e.g. from i2c::I2C1_GetBus()) before calling.
    // Verifies chip ID, reads + parses calibration, configures oversampling/mode.
    // Returns 1 on success, 0 on failure (bad chip ID or I2C error).
    [[nodiscard]] int bme280_init(bme280_t *dev, uint8_t addr, Oversampling osrs_t,
                                Oversampling osrs_p, Oversampling osrs_h, Mode mode,
                                Filter filter = Filter::Off,
                                StandbyTimeMs standby = StandbyTimeMs::Ms0_5);

    // Burst-read the 8 data registers and applies compensation.
    // Returns 1 on success, 0 on I2C failure.
    [[nodiscard]] int bme280_read(bme280_t *dev, measurement_t *out);

    // -- Forced Mode: trigger one conversion, wait for it, then read.
    // Sensor auto-returns to Sleep after a forced conversion, so it must
    // be re-triggered every time - unlike Normal Mode's continuous background
    // sampling. Use this mode when we want to lower average power draw.
    //
    // Triggers a Single Conversion using the oversampling settings from init.
    [[nodiscard]] int bme280_trigger_forced(bme280_t *dev);

    // Polls the status register's measuring bit until the conversion completes
    // or the timeout elapses. Call after bme280_trigger_forced(), before
    // bme280_read().
    [[nodiscard]] int bme280_wait_data_ready(bme280_t *dev);

    // Convenience: trigger + wait + read in one call.
    [[nodiscard]] int bme280_read_forced(bme280_t *dev, measurement_t *out);

    // Soft resets the sensor (writes 0xB6 to the reset register) and waits for
    // the post-reset NVM->register calibration copy to finsish. Called automatically
    // at the start of bme280_init(), so you don't need to call this yourself unless
    // you want to recover a wedged sensor mid-run.
    [[nodiscard]] int bme280_reset(bme280_t *dev);

    [[nodiscard]] int bme280_sleep(bme280_t *dev);

} // namespace bme280