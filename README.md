# CH32V003 I2C + BME280 Driver Reference

Internal reference doc for the I2C bus abstraction and BME280 sensor driver.
Covers architecture, API surface, register-level details, and the gotchas
that are easy to re-break if this code gets touched again later.

---

## 1. Architecture

```
┌─────────────────────┐
│   BME280 driver     │ <-- only knows about i2c_bus_t + delay_ms_fn,
│   (BME280.hpp/.cpp) │       never touches CH32V00x registers directly
└──────────┬──────────┘
           │ dev->bus.read(ctx, addr, reg, data, len)
           │ dev->bus.write(ctx, addr, reg, data, len)
           │ dev->delay_ms(ctx, ms)
           ▼
┌─────────────────────┐     ┌─────────────────────┐
│   i2c_bus_t         │     │   delay_ms_fn       │
│   (function ptrs +  │     │   (function ptr +   │
│    opaque ctx)      │     │    opaque ctx)      │
└──────────┬──────────┘     └──────────┬──────────┘
           │                             │
           ▼                             ▼
┌─────────────────────────────────────────────────┐
│  CH32V00x backend (I2C_Driver.cpp)              │
│  - I2C1_GetBus()   -> i2c_bus_t                 │
│  - CH32_DelayMs()  -> wraps Delay_Ms()          │
└─────────────────────────────────────────────────┘
```

The core design decision: `bme280_t::bus` is an `i2c_bus_t`, a plain struct of
two function pointers (`write`, `read`) plus an opaque `ctx`. `bme280_t` also
carries a `delay_ms` function pointer (+ its own opaque `delay_ctx`) built the
same way, so the one remaining platform dependency — waiting out the sensor's
post-reset startup time — is injected rather than hardcoded. The BME280
driver calls `dev->bus.read(...)` / `dev->bus.write(...)` / `dev->delay_ms(...)`
and never includes `ch32v00x.h`, knows I2C1 exists, or calls `Delay_Ms`
directly. Swapping to a different MCU, a different I2C peripheral, or a mock
bus/delay for testing means writing a new backend that matches the
`i2c_write_fn`/`i2c_read_fn`/`delay_ms_fn` signatures — the sensor driver
itself is untouched.

Convention: **1 = success, 0 = failure/timeout** everywhere in both layers.
`dev_addr` is always the unshifted 7-bit address; the `<< 1` shift for the
R/W bit happens only inside the backend (`I2C_WriteReg`/`I2C_ReadReg`).

---

## 2. I2C Bus Layer (`I2C_Driver.hpp/.cpp`)

### Generic interface

```cpp
using i2c_write_fn = int (*)(void *ctx, uint8_t dev_addr, uint8_t reg, const uint8_t *data, uint16_t len);
using i2c_read_fn  = int (*)(void *ctx, uint8_t dev_addr, uint8_t reg, uint8_t *data, uint16_t len);

struct i2c_bus_t {
    i2c_write_fn write;
    i2c_read_fn  read;
    void         *ctx;
};
```

### CH32V00x I2C1 backend

| Function | Purpose |
|---|---|
| `I2C_Cfg()` | Configures GPIOC pins (PC1=SDA, PC2=SCL, open-drain AF), enables I2C1 clock, sets 100 kHz standard mode, enables the peripheral. |
| `I2C_Scan()` | Bus scanner (0x01–0x7F), reports ACKing addresses. Debug output gated by `ENABLE_I2C_COMMS_DEBUG_INFO`. |
| `I2C_WaitEvent(event)` | Busy-polls `I2C_CheckEvent` with a `I2C_TIMEOUT` (100,000 iteration) budget. |
| `I2C_WriteReg(ctx, dev_addr, reg, data, len)` | START → addr+W → reg → data bytes → STOP. |
| `I2C_ReadReg(ctx, dev_addr, reg, data, len)` | START → addr+W → reg → RESTART → addr+R → data → STOP. Has **three separate code paths** by length (see §4). |
| `I2C1_GetBus()` | Returns an `i2c_bus_t` wired to the two functions above, `ctx = nullptr` (I2C1 is a singleton on this MCU, no context needed). |
| `CH32_DelayMs(ctx, ms)` | Backend for `bme280::delay_ms_fn` — wraps `Delay_Ms(ms)`. `ctx` unused (`nullptr`). Lives here rather than in BME280.cpp because it's the platform-specific half of the delay contract. |

Pin constants: `SDA_PC1_11 = GPIO_Pin_1`, `SCL_PC2_12 = GPIO_Pin_2`.
Timeout: `I2C_TIMEOUT = 100'000` busy-wait iterations per event.

---

## 3. BME280 Driver (`BME280.hpp/.cpp`)

### Core types

```cpp
using delay_ms_fn = void (*)(void *ctx, uint32_t ms);

struct bme280_t {
    calib_t        calib;
    i2c::i2c_bus_t bus;
    int32_t        t_fine;         // shared temp/pressure/humidity compensation state
    uint8_t        addr;
    uint8_t        chip_id;
    uint8_t        ctrl_meas_osrs; // oversampling bits, mode bits ORed in later

    delay_ms_fn    delay_ms;       // platform delay hook (see §3.1)
    void           *delay_ctx;
};

struct measurement_t {
    int32_t  temperature_cC;   // °C * 100
    uint32_t pressure_Q24_8;   // Pa, Q24.8 fixed point
    uint32_t humidity_Q22_10;  // %RH, Q22.10 fixed point
};
```

`bme280_t::bus` must be populated (e.g. `dev.bus = i2c::I2C1_GetBus();`)
**and** `bme280_t::delay_ms`/`delay_ctx` must be populated (e.g.
`dev.delay_ms = i2c::CH32_DelayMs; dev.delay_ctx = nullptr;`) before calling
`bme280_init`.

### 3.1 Platform delay interface

Same pattern as `i2c_bus_t`: `bme280_reset()` needs to wait out the sensor's
post-reset startup time (~2 ms per the datasheet), but "wait N milliseconds"
is a platform primitive (SysTick busy-wait, RTOS sleep, whatever), not
something the sensor driver should implement itself. So instead of calling
`Delay_Ms()` directly, `bme280_reset()` calls `dev->delay_ms(dev->delay_ctx, 3)`,
and a backend supplies the function pointer + opaque ctx the same way
`I2C1_GetBus()` supplies the I2C function pointers.

`bme280_reset()` — and therefore `bme280_init()`, which calls it — will
return `0` immediately if `dev->delay_ms` is null, rather than dereferencing
a null function pointer. `delay_ctx` is *not* checked (a real delay backend
may legitimately not need one, as `CH32_DelayMs` doesn't).

### Public API

| Function | Signature | Notes |
|---|---|---|
| `bme280_init` | `(bme280_t*, addr, osrs_t, osrs_p, osrs_h, mode, filter=Off, standby=Ms0_5)` | Resets sensor (fails if `delay_ms` unset), verifies chip ID (`0x60`), reads calibration, configures ctrl_hum/config/ctrl_meas in the datasheet-mandated order. |
| `bme280_read` | `(bme280_t*, measurement_t*)` | Burst-reads 8 data registers, applies compensation. Temp **must** run first (sets `t_fine`). |
| `bme280_trigger_forced` | `(bme280_t*)` | Writes `ctrl_meas_osrs \| Mode::Forced`. Sensor auto-drops back to Sleep after one conversion. |
| `bme280_wait_data_ready` | `(bme280_t*)` | Polls `STATUS_MEASURING` bit until clear or timeout. |
| `bme280_read_forced` | `(bme280_t*, measurement_t*)` | Convenience: trigger + wait + read. |
| `bme280_reset` | `(bme280_t*)` | Returns `0` if `dev->delay_ms` is null. Otherwise: soft reset (`0xB6` → `REG_RESET`), calls `dev->delay_ms(dev->delay_ctx, 3)`, then polls `STATUS_IM_UPDATE`. Called automatically by `bme280_init`. |
| `bme280_sleep` | `(bme280_t*)` | Writes `ctrl_meas_osrs \| Mode::Sleep`. |

### Enums

```cpp
enum class Oversampling : uint8_t { Skip=0, X1, X2, X4, X8, X16 };
enum class Mode         : uint8_t { Sleep=0b00, Forced=0b01, Normal=0b11 };
enum class Filter       : uint8_t { Off=0, X2, X4, X8, X16 };
enum class StandbyTimeMs: uint8_t { Ms0_5=0, Ms62_5, Ms125, Ms250, Ms500, Ms1000, Ms10, Ms20 };
```

### Register map (quick reference)

| Register | Addr | Purpose |
|---|---|---|
| `REG_CHIP_ID` | 0xD0 | Expect `0x60` |
| `REG_RESET` | 0xE0 | Write `0xB6` to soft-reset |
| `REG_CALIB_T_P` | 0x88 | 24 bytes, dig_T1..dig_P9 |
| `REG_DIG_H1` | 0xA1 | 1 byte |
| `REG_CALIB_H` | 0xE1 | 7 bytes, dig_H2..dig_H6 |
| `REG_CTRL_HUM` | 0xF2 | osrs_h bits |
| `REG_STATUS` | 0xF3 | bit3 = measuring, bit0 = im_update |
| `REG_CTRL_MEAS` | 0xF4 | osrs_t\|osrs_p\|mode |
| `REG_CONFIG` | 0xF5 | t_sb\|filter |
| `REG_DATA_START` | 0xF7 | 8 bytes: press, temp, hum (msb..lsb) |

---

## 4. Gotchas / Design Notes Worth Remembering

1. **ctrl_hum before ctrl_meas.** The datasheet states a write to `ctrl_hum`
   only takes effect after the next write to `ctrl_meas`. `bme280_init`
   writes them in that exact order — reordering silently breaks humidity.

2. **config before ctrl_meas.** Writes to `REG_CONFIG` (t_sb/filter) are
   ignored while a measurement is in progress, so it's set before the mode
   bits go into `ctrl_meas`.

3. **dig_H4/dig_H5 nibble packing.** These two calibration values share a
   byte per the datasheet (section 4.2.2):
   ```cpp
   c.dig_H4 = (int16_t)((raw_h[3] << 4) | (raw_h[4] & 0x0F));
   c.dig_H5 = (int16_t)((raw_h[5] << 4) | (raw_h[4] >> 4));
   ```
   Easy to get backwards — `raw_h[4]`'s low nibble belongs to H4, high nibble
   belongs to H5.

4. **t_fine ordering dependency.** `compensate_temperature` must run before
   `compensate_pressure`/`compensate_humidity` in every call site, since it's
   the one that sets `dev->t_fine`, and pressure/humidity math reads it.
   `bme280_read` enforces this ordering; don't call the compensation
   functions directly in a different order.

5. **Board-level temperature offset (if/when added) applies to output only,
   never to `t_fine`.** Any future calibration offset must be added after
   `compensate_temperature` returns, not folded into `t_fine`, or pressure/
   humidity compensation will be silently wrong.

6. **Forced mode auto-returns to Sleep.** Unlike Normal mode's continuous
   background sampling, a Forced-mode conversion must be re-triggered every
   single read (`bme280_trigger_forced` before every `bme280_read`, or just
   use `bme280_read_forced`).

7. **I2C_ReadReg has three distinct paths by length**, matching STM32/CH32
   I2C peripheral errata around NACK timing:
   - `len == 1`: NACK must be configured before clearing `ADDR`, then
     immediately STOP, then read — otherwise you get an extra byte clocked
     out.
   - `len == 2`: uses `I2C_NACKPositionConfig(..., Next)` (the "2-byte
     errata") — NACK has to apply to the *next* byte, not current, or you'll
     ACK a byte you meant to NACK.
   - `len >= 3`: streams full bytes on `BTF`, then peels off the last three
     specially (N-2, N-1, N) with IRQs disabled around the STOP generation
     so the timing-critical STOP/read sequence isn't preempted.
   Get any of these three wrong and you'll see the classic symptom: reads
   are correct except the last byte (or two), which come back stale/garbage.

8. **IRQs disabled around STOP generation in reads.** `__disable_irq()` /
   `__enable_irq()` bracket the STOP+data-read sequence in the len==1, len==2,
   and tail-of-len>=3 cases specifically because an interrupt landing between
   "clear ADDR" and "generate STOP" (or between STOP and reading DR) can blow
   the timing window the peripheral needs.

9. **Soft reset waits on IM_UPDATE, not just a fixed delay.** The ~3 ms
   headroom (`dev->delay_ms(dev->delay_ctx, 3)`) only covers the wait before
   the *first* status poll; the actual gate is
   `wait_status_clear(dev, STATUS_IM_UPDATE, ...)`, which is what guarantees
   calibration registers are actually valid before `read_calibration()` runs.
   ~~Previously this was a raw `Delay_Ms(3)` call, marked `// FIX: Remove
   platform dependent delay` in the source.~~ **Fixed:** the delay is now
   injected via `bme280_t::delay_ms`/`delay_ctx` (a function pointer + opaque
   ctx, same pattern as `i2c_bus_t`), so `BME280.cpp` no longer includes
   `debug.h` or references `Delay_Ms` at all — the driver has zero
   CH32V00x-specific dependencies left. See §3.1.

10. **`delay_ms` is null-checked, `delay_ctx` isn't.** `bme280_reset()` bails
    out with `0` immediately if `dev->delay_ms` is unset, rather than jumping
    through a null function pointer. This mirrors the driver's existing
    "trust the caller, but don't crash on the one hook that's easy to
    forget to wire up" stance — `bus.read`/`bus.write` aren't null-checked
    the same way, since forgetting `dev.bus` entirely is a much louder,
    earlier failure (nothing works at all) than forgetting `delay_ms`, which
    would otherwise only bite on the reset path.

11. **`ctrl_meas_osrs` is saved without mode bits.** `bme280_init` stores
    just the oversampling bits so that `bme280_trigger_forced` and
    `bme280_sleep` can OR in `Mode::Forced` / `Mode::Sleep` later without the
    caller needing to re-supply oversampling settings.

12. **Flash-size tradeoff.** Altitude computation (pressure → altitude via
    the barometric formula) was cut from this driver to save flash on the
    CH32V003. If it's needed again, it's a pure function of
    `pressure_Q24_8` and a sea-level reference pressure — it doesn't need
    access to `bme280_t` internals, so it can live as a free function outside
    the driver to keep it optional/linker-strippable.

---

## 5. Usage Snippets

### Basic init + forced-mode read loop

```cpp
#include "BME280.hpp"

bme280::bme280_t dev{};
dev.bus       = i2c::I2C1_GetBus();
dev.delay_ms  = i2c::CH32_DelayMs;
dev.delay_ctx = nullptr;

i2c::I2C_Cfg();

if (!bme280::bme280_init(&dev, 0x76,
                          bme280::Oversampling::X1,   // temp
                          bme280::Oversampling::X1,   // pressure
                          bme280::Oversampling::X1,   // humidity
                          bme280::Mode::Sleep)) {     // start asleep; we trigger manually
    // handle init failure
}

while (true) {
    bme280::measurement_t m{};
    if (bme280::bme280_read_forced(&dev, &m)) {
        int32_t temp_c_whole = m.temperature_cC / 100;
        int32_t temp_c_frac  = m.temperature_cC % 100;
        uint32_t pressure_pa = m.pressure_Q24_8 >> 8;
        uint32_t humidity_pc = m.humidity_Q22_10 >> 10;
        // use temp_c_whole.temp_c_frac, pressure_pa, humidity_pc
    }
    Delay_Ms(1000);
}
```

### Normal-mode continuous sampling with IIR filter

```cpp
bme280::bme280_init(&dev, 0x76,
                     bme280::Oversampling::X4,
                     bme280::Oversampling::X4,
                     bme280::Oversampling::X1,
                     bme280::Mode::Normal,
                     bme280::Filter::X4,
                     bme280::StandbyTimeMs::Ms250);

// sensor now free-runs; just poll bme280_read() whenever you want fresh data
bme280::measurement_t m{};
bme280::bme280_read(&dev, &m);
```

### Mock bus for host-side unit testing

```cpp
static int mock_write(void *ctx, uint8_t addr, uint8_t reg, const uint8_t *data, uint16_t len) {
    // record calls / fake register state in *ctx
    return 1;
}
static int mock_read(void *ctx, uint8_t addr, uint8_t reg, uint8_t *data, uint16_t len) {
    // return canned bytes for a fake sensor, e.g. chip_id 0x60 for REG_CHIP_ID
    return 1;
}
static void mock_delay_ms(void *ctx, uint32_t ms) {
    // no-op (or advance a fake clock) - host tests don't need to actually sleep
}

i2c::i2c_bus_t mock_bus{ .write = mock_write, .read = mock_read, .ctx = &fake_state };
bme280::bme280_t dev{};
dev.bus       = mock_bus;
dev.delay_ms  = mock_delay_ms;
dev.delay_ctx = nullptr;
// exercise bme280_init/read against the mock, no hardware needed and no real waiting
```

### Recovering a wedged sensor mid-run

```cpp
if (!bme280::bme280_read(&dev, &m)) {
    // I2C error - try a soft reset + re-init before giving up
    if (bme280::bme280_reset(&dev)) {
        bme280::bme280_init(&dev, dev.addr, /* ...same settings... */);
    }
}
```

---

## 6. Branch Notes

- **main**: `int` return convention (1/0), as documented above.
- **error-handling branch**: same architecture, but return types are
  `bme280_err_t` (an enum) instead of raw `int`, with a `BME280_CHECK` macro
  for early-return propagation at call sites (analogous to `?` in Rust or
  `TRY()` macros elsewhere) — useful if callers need to distinguish *why*
  something failed (I2C timeout vs. bad chip ID vs. calibration read failure)
  rather than just success/fail.