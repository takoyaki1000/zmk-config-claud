/*
 * Copyright (c) 2026 The ZMK Contributors
 * SPDX-License-Identifier: MIT
 *
 * PixArt PMW3320DB-TYDU optical navigation sensor input driver.
 *
 * The PMW3320 exposes a 3-wire SPI port (SCLK, NCS, bidirectional
 * SDIO) plus an active-low MOTION interrupt and an LED control pin.
 * Most MCU SPI peripherals do not implement true 3-wire mode, so the
 * driver bit-bangs the bus over GPIO. The maximum SCLK is 1 MHz which
 * is comfortably reachable from any Cortex-M.
 */

#define DT_DRV_COMPAT pixart_pmw3320

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/init.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(pmw3320, CONFIG_INPUT_PMW3320_LOG_LEVEL);

/* ----------------------- Register map (datasheet) ---------------------- */
#define PMW3320_REG_PROD_ID         0x00
#define PMW3320_REG_REV_ID          0x01
#define PMW3320_REG_MOTION          0x02
#define PMW3320_REG_DELTA_X         0x03
#define PMW3320_REG_DELTA_Y         0x04
#define PMW3320_REG_SQUAL           0x05
#define PMW3320_REG_DELTA_XY        0x0C
#define PMW3320_REG_RESOLUTION      0x0D
#define PMW3320_REG_AXIS_CONTROL    0x1A
#define PMW3320_REG_PERFORMANCE     0x22
#define PMW3320_REG_FRAME_RATE      0x39
#define PMW3320_REG_POWER_UP_RESET  0x3A
#define PMW3320_REG_SHUTDOWN        0x3B
#define PMW3320_REG_NOT_REV_ID      0x3F
#define PMW3320_REG_LED_CONTROL     0x40
#define PMW3320_REG_MOTION_CTRL     0x41
#define PMW3320_REG_NOT_PROD_ID     0x4F

#define PMW3320_PROD_ID             0x3B
#define PMW3320_NOT_PROD_ID         0xC4

#define PMW3320_WRITE_MASK          0x80
#define PMW3320_MOTION_OCC          BIT(7)

#define PMW3320_AXIS_SWAP_XY        BIT(7)
#define PMW3320_AXIS_INV_Y          BIT(6)
#define PMW3320_AXIS_INV_X          BIT(5)

#define PMW3320_POWER_UP_VALUE      0x5A

/* ----------------------- Datasheet timing -----------------------------
 * Values come from the PMW family timing diagrams. The PMW3320 sheet
 * does not include a numeric table, so we use the well-known values
 * shared with PMW3325/3360 (which the part is compatible with).
 *
 *  tNCS-SCLK : 120 ns  (NCS low to first SCLK)
 *  tSCLK-NCS write : 35 us
 *  tSCLK-NCS read  : 120 ns
 *  tSRAD     : 4 us  (last addr SCLK rising to data drive)
 *  tSWW/tSWR : 180 us (write-to-write / write-to-read)
 *  tSRR/tSRW : 20 us  (read-to-read / read-to-write)
 *  tBEXIT    : 4 us
 *  half SCLK : 500 ns minimum (=> 1 MHz)
 * ---------------------------------------------------------------------*/
#define PMW3320_T_NCS_SCLK_NS       150
#define PMW3320_T_SCLK_NCS_WR_US    35
#define PMW3320_T_SRAD_US           4
#define PMW3320_T_SWW_US            180
#define PMW3320_T_SWR_US            180
#define PMW3320_T_SRR_US            20
#define PMW3320_T_HALF_CLK_NS       500

/* CPI / resolution: register accepts steps of 250 cpi up to 3500. */
#define PMW3320_CPI_STEP            250
#define PMW3320_CPI_MIN             250
#define PMW3320_CPI_MAX             3500

struct pmw3320_config {
    struct gpio_dt_spec sclk;
    struct gpio_dt_spec sdio;
    struct gpio_dt_spec ncs;
    struct gpio_dt_spec motion;   /* may be unset */
    struct gpio_dt_spec reset;    /* may be unset */
    uint16_t cpi;
    bool swap_xy;
    bool invert_x;
    bool invert_y;
    bool rest_enable;
    bool has_motion;
    bool has_reset;
};

struct pmw3320_data {
    const struct device *dev;
    struct gpio_callback motion_cb;
    struct k_work motion_work;
    struct k_work_delayable poll_work;
    bool ready;
};

/* ===================== bit-bang 3-wire SPI helpers ===================== */

static inline void pmw3320_sclk_high(const struct pmw3320_config *cfg) {
    gpio_pin_set_dt(&cfg->sclk, 1);
}

static inline void pmw3320_sclk_low(const struct pmw3320_config *cfg) {
    gpio_pin_set_dt(&cfg->sclk, 0);
}

static inline void pmw3320_sdio_out(const struct pmw3320_config *cfg, int v) {
    gpio_pin_set_dt(&cfg->sdio, v);
}

static inline int pmw3320_sdio_in(const struct pmw3320_config *cfg) {
    return gpio_pin_get_dt(&cfg->sdio);
}

static inline void pmw3320_sdio_dir_out(const struct pmw3320_config *cfg) {
    gpio_pin_configure_dt(&cfg->sdio, GPIO_OUTPUT_ACTIVE);
}

static inline void pmw3320_sdio_dir_in(const struct pmw3320_config *cfg) {
    gpio_pin_configure_dt(&cfg->sdio, GPIO_INPUT);
}

static inline void pmw3320_delay_ns(uint32_t ns) {
    /* k_busy_wait granularity is microseconds. Round up. */
    k_busy_wait((ns + 999U) / 1000U);
}

/*
 * Send one byte MSB-first. SPI mode 3: clock idle high, master sets
 * SDIO on the falling edge, sensor samples on the rising edge.
 */
static void pmw3320_write_byte(const struct pmw3320_config *cfg, uint8_t b) {
    for (int i = 7; i >= 0; i--) {
        pmw3320_sclk_low(cfg);
        pmw3320_sdio_out(cfg, (b >> i) & 0x1);
        pmw3320_delay_ns(PMW3320_T_HALF_CLK_NS);
        pmw3320_sclk_high(cfg);
        pmw3320_delay_ns(PMW3320_T_HALF_CLK_NS);
    }
}

/*
 * Read one byte MSB-first. Sensor changes SDIO on the falling edge,
 * master samples on the rising edge.
 */
static uint8_t pmw3320_read_byte(const struct pmw3320_config *cfg) {
    uint8_t b = 0;

    for (int i = 7; i >= 0; i--) {
        pmw3320_sclk_low(cfg);
        pmw3320_delay_ns(PMW3320_T_HALF_CLK_NS);
        pmw3320_sclk_high(cfg);
        b |= (pmw3320_sdio_in(cfg) & 0x1) << i;
        pmw3320_delay_ns(PMW3320_T_HALF_CLK_NS);
    }

    return b;
}

static void pmw3320_reg_write(const struct pmw3320_config *cfg,
                              uint8_t reg, uint8_t value) {
    pmw3320_sdio_dir_out(cfg);
    pmw3320_sclk_high(cfg);
    gpio_pin_set_dt(&cfg->ncs, 1);  /* assert (physical low) */
    pmw3320_delay_ns(PMW3320_T_NCS_SCLK_NS);

    pmw3320_write_byte(cfg, reg | PMW3320_WRITE_MASK);
    pmw3320_write_byte(cfg, value);

    k_busy_wait(PMW3320_T_SCLK_NCS_WR_US);
    gpio_pin_set_dt(&cfg->ncs, 0);  /* deassert (physical high) */

    /* Inter-transaction guard (write-to-write/read). */
    k_busy_wait(PMW3320_T_SWW_US);
}

static uint8_t pmw3320_reg_read(const struct pmw3320_config *cfg, uint8_t reg) {
    uint8_t value;

    pmw3320_sdio_dir_out(cfg);
    pmw3320_sclk_high(cfg);
    gpio_pin_set_dt(&cfg->ncs, 1);
    pmw3320_delay_ns(PMW3320_T_NCS_SCLK_NS);

    pmw3320_write_byte(cfg, reg & ~PMW3320_WRITE_MASK);

    pmw3320_sclk_high(cfg);
    pmw3320_sdio_dir_in(cfg);
    k_busy_wait(PMW3320_T_SRAD_US);

    value = pmw3320_read_byte(cfg);

    pmw3320_delay_ns(PMW3320_T_NCS_SCLK_NS);
    gpio_pin_set_dt(&cfg->ncs, 0);

    k_busy_wait(PMW3320_T_SRR_US);

    return value;
}

/* ============================ Motion handling =========================== */

static inline int16_t pmw3320_sext12(uint16_t v) {
    if (v & 0x800) {
        v |= 0xF000;
    }
    return (int16_t)v;
}

static void pmw3320_report_motion(const struct device *dev) {
    const struct pmw3320_config *cfg = dev->config;
    struct pmw3320_data *data = dev->data;

    if (!data->ready) {
        return;
    }

    uint8_t motion = pmw3320_reg_read(cfg, PMW3320_REG_MOTION);
    if (!(motion & PMW3320_MOTION_OCC)) {
        return;
    }

    uint8_t dx_lo = pmw3320_reg_read(cfg, PMW3320_REG_DELTA_X);
    uint8_t dy_lo = pmw3320_reg_read(cfg, PMW3320_REG_DELTA_Y);
    uint8_t dxy_hi = pmw3320_reg_read(cfg, PMW3320_REG_DELTA_XY);

    int16_t dx = pmw3320_sext12(((uint16_t)(dxy_hi & 0xF0) << 4) | dx_lo);
    int16_t dy = pmw3320_sext12(((uint16_t)(dxy_hi & 0x0F) << 8) | dy_lo);

    if (dx == 0 && dy == 0) {
        return;
    }

    LOG_DBG("dx=%d dy=%d", dx, dy);

    input_report_rel(dev, INPUT_REL_X, dx, false, K_FOREVER);
    input_report_rel(dev, INPUT_REL_Y, dy, true, K_FOREVER);
}

static void pmw3320_motion_work_cb(struct k_work *work) {
    struct pmw3320_data *data = CONTAINER_OF(work, struct pmw3320_data, motion_work);
    pmw3320_report_motion(data->dev);
}

static void pmw3320_poll_work_cb(struct k_work *work) {
    struct k_work_delayable *dw = k_work_delayable_from_work(work);
    struct pmw3320_data *data = CONTAINER_OF(dw, struct pmw3320_data, poll_work);

    pmw3320_report_motion(data->dev);

    k_work_schedule(&data->poll_work,
                    K_MSEC(CONFIG_INPUT_PMW3320_POLL_INTERVAL_MS));
}

static void pmw3320_motion_isr(const struct device *port,
                               struct gpio_callback *cb, uint32_t pins) {
    ARG_UNUSED(port);
    ARG_UNUSED(pins);
    struct pmw3320_data *data = CONTAINER_OF(cb, struct pmw3320_data, motion_cb);
    k_work_submit(&data->motion_work);
}

/* ============================ Initialisation ============================ */

static int pmw3320_power_up(const struct device *dev) {
    const struct pmw3320_config *cfg = dev->config;

    if (cfg->has_reset) {
        gpio_pin_set_dt(&cfg->reset, 0);
        k_msleep(2);
        gpio_pin_set_dt(&cfg->reset, 1);
        k_msleep(2);
    }

    /* Toggle NCS to reset the SPI port state. */
    gpio_pin_set_dt(&cfg->ncs, 1);
    k_busy_wait(50);
    gpio_pin_set_dt(&cfg->ncs, 0);
    k_busy_wait(50);

    pmw3320_reg_write(cfg, PMW3320_REG_POWER_UP_RESET, PMW3320_POWER_UP_VALUE);
    k_msleep(50);

    /* Drain the motion registers as required by the start-up sequence. */
    (void)pmw3320_reg_read(cfg, PMW3320_REG_MOTION);
    (void)pmw3320_reg_read(cfg, PMW3320_REG_DELTA_X);
    (void)pmw3320_reg_read(cfg, PMW3320_REG_DELTA_Y);
    (void)pmw3320_reg_read(cfg, PMW3320_REG_DELTA_XY);
    (void)pmw3320_reg_read(cfg, PMW3320_REG_SQUAL);

    uint8_t pid = pmw3320_reg_read(cfg, PMW3320_REG_PROD_ID);
    uint8_t npid = pmw3320_reg_read(cfg, PMW3320_REG_NOT_PROD_ID);

    if (pid != PMW3320_PROD_ID || npid != PMW3320_NOT_PROD_ID) {
        LOG_ERR("PMW3320 not detected (prod_id=0x%02x not_prod_id=0x%02x)",
                pid, npid);
        return -ENODEV;
    }

    LOG_INF("PMW3320 detected, rev=0x%02x",
            pmw3320_reg_read(cfg, PMW3320_REG_REV_ID));

    return 0;
}

static void pmw3320_apply_config(const struct device *dev) {
    const struct pmw3320_config *cfg = dev->config;

    uint16_t cpi = CLAMP(cfg->cpi, PMW3320_CPI_MIN, PMW3320_CPI_MAX);
    uint8_t res = (uint8_t)(cpi / PMW3320_CPI_STEP);

    pmw3320_reg_write(cfg, PMW3320_REG_RESOLUTION, res);

    uint8_t axis = 0;
    if (cfg->swap_xy)  axis |= PMW3320_AXIS_SWAP_XY;
    if (cfg->invert_x) axis |= PMW3320_AXIS_INV_X;
    if (cfg->invert_y) axis |= PMW3320_AXIS_INV_Y;
    pmw3320_reg_write(cfg, PMW3320_REG_AXIS_CONTROL, axis);

    /* MOTION_CTRL bit 0 enables rest-mode auto-downshift. */
    pmw3320_reg_write(cfg, PMW3320_REG_MOTION_CTRL,
                      cfg->rest_enable ? 0x01 : 0x00);
}

static int pmw3320_init(const struct device *dev) {
    const struct pmw3320_config *cfg = dev->config;
    struct pmw3320_data *data = dev->data;
    int ret;

    data->dev = dev;

    if (!gpio_is_ready_dt(&cfg->sclk) ||
        !gpio_is_ready_dt(&cfg->sdio) ||
        !gpio_is_ready_dt(&cfg->ncs)) {
        LOG_ERR("GPIO ports not ready");
        return -ENODEV;
    }

    gpio_pin_configure_dt(&cfg->sclk, GPIO_OUTPUT_ACTIVE);
    gpio_pin_configure_dt(&cfg->sdio, GPIO_OUTPUT_ACTIVE);
    gpio_pin_configure_dt(&cfg->ncs,  GPIO_OUTPUT_INACTIVE); /* NCS de-asserted */

    if (cfg->has_reset) {
        gpio_pin_configure_dt(&cfg->reset, GPIO_OUTPUT_ACTIVE);
    }

    ret = pmw3320_power_up(dev);
    if (ret) {
        return ret;
    }

    pmw3320_apply_config(dev);
    data->ready = true;

    if (cfg->has_motion) {
        if (!gpio_is_ready_dt(&cfg->motion)) {
            LOG_ERR("MOTION pin not ready");
            return -ENODEV;
        }

        k_work_init(&data->motion_work, pmw3320_motion_work_cb);
        gpio_pin_configure_dt(&cfg->motion, GPIO_INPUT);
        gpio_pin_interrupt_configure_dt(&cfg->motion, GPIO_INT_EDGE_TO_ACTIVE);
        gpio_init_callback(&data->motion_cb, pmw3320_motion_isr,
                           BIT(cfg->motion.pin));
        gpio_add_callback_dt(&cfg->motion, &data->motion_cb);
    } else {
        k_work_init_delayable(&data->poll_work, pmw3320_poll_work_cb);
        k_work_schedule(&data->poll_work,
                        K_MSEC(CONFIG_INPUT_PMW3320_POLL_INTERVAL_MS));
    }

    return 0;
}

#define PMW3320_INST(n)                                                                  \
    static struct pmw3320_data pmw3320_data_##n;                                         \
    static const struct pmw3320_config pmw3320_cfg_##n = {                               \
        .sclk = GPIO_DT_SPEC_INST_GET(n, sclk_gpios),                                    \
        .sdio = GPIO_DT_SPEC_INST_GET(n, sdio_gpios),                                    \
        .ncs  = GPIO_DT_SPEC_INST_GET(n, ncs_gpios),                                     \
        .motion = GPIO_DT_SPEC_INST_GET_OR(n, motion_gpios, {0}),                        \
        .reset  = GPIO_DT_SPEC_INST_GET_OR(n, reset_gpios,  {0}),                        \
        .cpi = DT_INST_PROP(n, cpi),                                                     \
        .swap_xy   = DT_INST_PROP(n, swap_xy),                                           \
        .invert_x  = DT_INST_PROP(n, invert_x),                                          \
        .invert_y  = DT_INST_PROP(n, invert_y),                                          \
        .rest_enable = DT_INST_PROP(n, rest_enable),                                     \
        .has_motion = DT_INST_NODE_HAS_PROP(n, motion_gpios),                            \
        .has_reset  = DT_INST_NODE_HAS_PROP(n, reset_gpios),                             \
    };                                                                                   \
    DEVICE_DT_INST_DEFINE(n, pmw3320_init, NULL,                                         \
                          &pmw3320_data_##n, &pmw3320_cfg_##n,                           \
                          POST_KERNEL, CONFIG_INPUT_PMW3320_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(PMW3320_INST)
