#include "DAP_config.h"
#include "DAP.h"
#include "RVSWD_DP.h"

#define RVSWD_ADDR_BITS 7U
#define RVSWD_DATA_BITS 32U
#define RVSWD_SEQ_MID   0x15U /* 10101, MSB first */
#define RVSWD_SEQ_TAIL  0x17U /* 10111, MSB first */

/*
 * The RVSWD DIO line on this board goes through a direction-controlled buffer
 * (PORT_DIR). Releasing the line (switching the MCU pin to input) does not pull
 * it high, so an open-drain style logic 1 would read back as a constant 0 and
 * the DIO line would show no waveform at all.
 *
 * Set this to 1 to drive logic 1 push-pull instead. Set to 0 only if the DIO
 * line is guaranteed to have a working pull-up on the target side.
 */
#ifndef RVSWD_DIO_PUSH_PULL_HIGH
#define RVSWD_DIO_PUSH_PULL_HIGH 1
#endif

/* Set once RVSWD_Init() has configured GPIOC for this protocol. */
static uint8_t rvswd_gpio_ready = 0U;

static inline void rvswd_delay(void)
{
    if (DAP_Data.clock_delay != 0U)
    {
        PIN_DELAY_SLOW(DAP_Data.clock_delay);
    }
}

/*
 * PIN_SWDIO_OUT_ENABLE/DISABLE from DAP_config.h expand to cJTAG_DELAY(), i.e.
 * PIN_DELAY_SLOWX(*delay_cjtag). That is wrong here for two reasons:
 *
 *  1. It adds a second full delay on top of the t_su / t_hold we already wait,
 *     so every single bit pays for it twice.
 *  2. PIN_DELAY_SLOWX is a "subs/bne" loop. With DAP_Data.clock_delay == 0 -
 *     the case when the host sends a vendor command before it ever configured
 *     the clock - "subs 0,#1" wraps to 0xFFFFFFFF and the loop runs 2^32
 *     times, which looks like a dead DAP for tens of seconds.
 *
 * Open-code the two register writes instead; they are the same ones the macro
 * performs, only without the unconditional delay.
 */
static inline void rvswd_dio_dir(uint32_t output)
{
    if (output != 0U)
    {
        iGPIO_SET(PORT_DIR, PIN_DIR);
        *BITBAND_PERI(&PORT_DIO->MODE, __builtin_ctz(PIN_DIO) * 2U) = 1U;
    }
    else
    {
        *BITBAND_PERI(&PORT_DIO->MODE, __builtin_ctz(PIN_DIO) * 2U) = 0U;
        iGPIO_CLR(PORT_DIR, PIN_DIR);
    }
}

/* Release DIO so the target can drive it (used while reading). */
static inline void rvswd_dio_release(void)
{
    rvswd_dio_dir(0U);
    rvswd_delay();
}

/* Drive DIO low. */
static inline void rvswd_dio_low(void)
{
    PIN_SWDIO_OUT(0U);
    rvswd_dio_dir(1U);
    rvswd_delay();
}

/* Drive DIO high instead of releasing it (see RVSWD_DIO_PUSH_PULL_HIGH). */
static inline void rvswd_dio_high(void)
{
    PIN_SWDIO_OUT(1U);
    rvswd_dio_dir(1U);
    rvswd_delay();
}

static inline void rvswd_dio_write(uint32_t bit)
{
    if (bit != 0U)
    {
#if (RVSWD_DIO_PUSH_PULL_HIGH != 0)
        rvswd_dio_high();
#else
        rvswd_dio_release();
#endif
    }
    else
    {
        rvswd_dio_low();
    }
}

void RVSWD_Init(void)
{
    GPIO_InitTypeDef gpio = {0U};

    __DAL_RCM_GPIOC_CLK_ENABLE();

    /*
     * SWCLK and the DIO buffer direction pin are plain push-pull outputs.
     * Configure them here instead of inheriting whatever the SWD/JTAG port
     * setup left behind: RVSWD then works right after reset, and the "are my
     * pins still intact" test below has a known-good baseline to compare to.
     */
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_HIGH;

    gpio.Pin = PIN_CLK;
    DAL_GPIO_Init(PORT_CLK, &gpio);

    gpio.Pin = PIN_DIR;
    DAL_GPIO_Init(PORT_DIR, &gpio);

    /*
     * DIO idles as an input with the pull-up enabled, so the line is released
     * (and defined) between frames. Existing MODE/DIR handling is left alone.
     */
    gpio.Pin  = PIN_DIO;
    gpio.Mode = GPIO_MODE_INPUT;
    DAL_GPIO_Init(PORT_DIO, &gpio);

    /* Idle: SWCLK high, DIO released. */
    PIN_SWCLK_TCK_SET();
    rvswd_dio_release();

    rvswd_gpio_ready = 1U;
}

/*
 * Are the shared GPIOC pins still owned by RVSWD? SWCLK and the buffer
 * direction pin have to be push-pull outputs (MODE field == 01). PORT_OFF()
 * and DAL_GPIO_DeInit() -- which the DAP core runs when it parks the port --
 * drop them back to input, and that is exactly the case to catch. A plain
 * PORT_SWD_SETUP() also leaves them as outputs, so it needs no re-init.
 */
static inline uint32_t rvswd_pins_intact(void)
{
    const uint32_t mode_clk = PORT_CLK->MODE;
    const uint32_t mode_dir = PORT_DIR->MODE;
    const uint32_t clk = (mode_clk >> (__builtin_ctz(PIN_CLK) * 2U)) & 0x3U;
    const uint32_t dir = (mode_dir >> (__builtin_ctz(PIN_DIR) * 2U)) & 0x3U;

    return ((clk == 0x1U) && (dir == 0x1U)) ? 1U : 0U;
}

/*
 * A frame always ends with DIO driven high and it is never left low, so the
 * DIO output latch reading 0 on entry means somebody else drove the line.
 *
 * The interesting case is PORT_SWD_SETUP(), which does
 *
 *     DAL_GPIO_WritePin(GPIOC, PIN_CLK | PIN_DIO, GPIO_PIN_RESET);
 *
 * and therefore drops SWCLK and DIO together. To the target that looks like a
 * start condition (DIO falling while the clock is still high) followed by
 * silence, so its frame state machine parks itself mid-frame. The next real
 * frame is then parsed shifted and every read comes back as a parity error.
 * The 100-clock wakeup is what makes the target discard the partial frame.
 */
static inline uint32_t rvswd_dio_latch_high(void)
{
    return ((PORT_DIO->ODATA >> __builtin_ctz(PIN_DIO)) & 1U) != 0U ? 1U : 0U;
}

static void rvswd_wakeup_sequence(void);

/*
 * Per-frame entry point. A full DAL_GPIO_Init() on three pins costs tens of
 * microseconds, which is a noticeable slice of a ~50 bit frame, so it only
 * runs when the pins actually need (re)configuring.
 */
static inline void rvswd_begin(void)
{
    if ((rvswd_gpio_ready == 0U) || (rvswd_pins_intact() == 0U))
    {
        RVSWD_Init();
        return;
    }

    if (rvswd_dio_latch_high() == 0U)
    {
        /* Somebody else drove the pins: resynchronise the target first. */
        rvswd_wakeup_sequence();
        return;
    }

    /* Cheap path: restore the idle state only. */
    PIN_SWCLK_TCK_SET();
    rvswd_dio_release();
}

static inline void rvswd_clock_set(uint32_t high)
{
    if (high != 0U)
    {
        PIN_SWCLK_TCK_SET();
    }
    else
    {
        PIN_SWCLK_TCK_CLR();
    }
    rvswd_delay();
}

/*
 * Protocol timing: the host changes DIO while SWCLK is low, the target samples
 * it on the rising edge. The reference implementation drives DIO first and
 * then pulses the clock, which leaves the data transition sitting inside the
 * previous high phase -- it survives at low clock rates only because the
 * following low phase happens to provide enough setup time before the edge.
 * Lower the clock low first, settle the data, then raise the clock.
 */
static inline void rvswd_write_bit(uint32_t bit)
{
    rvswd_clock_set(0U);
    rvswd_dio_write(bit);
    rvswd_clock_set(1U);
}

/*
 * Same shape on the read side: release DIO during the low phase, let the
 * target drive it from the rising edge, sample it while the clock is high.
 */
static inline uint32_t rvswd_read_bit(void)
{
    uint32_t bit;

    rvswd_clock_set(0U);
    rvswd_dio_release();
    rvswd_clock_set(1U);
    bit = PIN_SWDIO_IN() & 1U;

    return bit;
}

static void rvswd_write_bits(uint32_t value, uint32_t count)
{
    while (count != 0U)
    {
        count--;
        rvswd_write_bit((value >> count) & 1U);
    }
}

static uint32_t rvswd_read_bits(uint32_t count)
{
    uint32_t value = 0U;

    while (count != 0U)
    {
        value = (value << 1) | rvswd_read_bit();
        count--;
    }

    return value;
}

static uint32_t rvswd_parity(uint32_t value, uint32_t count)
{
    uint32_t parity = 0U;

    while (count != 0U)
    {
        parity ^= value & 1U;
        value >>= 1;
        count--;
    }

    return parity;
}

static void rvswd_start(void)
{
#if (RVSWD_DIO_PUSH_PULL_HIGH != 0)
    rvswd_dio_high();
#else
    rvswd_dio_release();
#endif
    rvswd_clock_set(1U);
    rvswd_dio_low();
    rvswd_clock_set(0U);
}

static void rvswd_stop(void)
{
    rvswd_dio_low();
    rvswd_clock_set(1U);
#if (RVSWD_DIO_PUSH_PULL_HIGH != 0)
    rvswd_dio_high();
#else
    rvswd_dio_release();
#endif
}

/*
 * 100 clocks with DIO held high, terminated by a stop condition. This is the
 * sequence that makes the target abandon a partially received frame, so it is
 * both the wakeup command and the recovery path.
 */
static void rvswd_wakeup_sequence(void)
{
    uint32_t i;

    rvswd_clock_set(0U);
#if (RVSWD_DIO_PUSH_PULL_HIGH != 0)
    rvswd_dio_high();
#else
    rvswd_dio_release();
#endif
    for (i = 0U; i < 100U; i++)
    {
        rvswd_clock_set(0U);
        rvswd_clock_set(1U);
    }
    rvswd_stop();
}

static void rvswd_send_header(uint8_t address, uint32_t is_write)
{
    const uint32_t field = ((uint32_t)address << 1) | (is_write & 1U);
    const uint32_t field_bits = RVSWD_ADDR_BITS + 1U;

    rvswd_write_bits(field, field_bits);
    rvswd_write_bit(rvswd_parity(field, field_bits));
}

static void rvswd_send_sequence(uint32_t sequence)
{
    rvswd_write_bits(sequence, 5U);
}

rvswd_dp_result_t RVSWD_DMI_Write(uint8_t address, uint32_t value)
{
    if (address > RVSWD_DMI_ADDR_MAX)
    {
        return RVSWD_DP_ERR_ARGUMENT;
    }

    rvswd_begin();
    rvswd_start();
    rvswd_send_header(address, 1U);
    rvswd_send_sequence(RVSWD_SEQ_MID);
    rvswd_write_bits(value, RVSWD_DATA_BITS);
    rvswd_write_bit(rvswd_parity(value, RVSWD_DATA_BITS));
    rvswd_send_sequence(RVSWD_SEQ_TAIL);
    rvswd_stop();

    return RVSWD_DP_OK;
}

rvswd_dp_result_t RVSWD_DMI_Read(uint8_t address, uint32_t *value)
{
    uint32_t data;
    uint32_t parity;

    if ((address > RVSWD_DMI_ADDR_MAX) || (value == 0))
    {
        return RVSWD_DP_ERR_ARGUMENT;
    }

    rvswd_begin();
    rvswd_start();
    rvswd_send_header(address, 0U);
    rvswd_send_sequence(RVSWD_SEQ_MID);
    data = rvswd_read_bits(RVSWD_DATA_BITS);
    parity = rvswd_read_bit();
    rvswd_send_sequence(RVSWD_SEQ_TAIL);
    rvswd_stop();

    if (parity != rvswd_parity(data, RVSWD_DATA_BITS))
    {
        return RVSWD_DP_ERR_PARITY;
    }

    *value = data;
    return RVSWD_DP_OK;
}

rvswd_dp_result_t RVSWD_DMI_Init(void)
{
    uint32_t status = 0U;

    /*
     * dmstatus is readable even while dmactive == 0, so a plain "read works"
     * test proves nothing: writes are dropped silently in that state. The
     * CH32V debug module only latches dmactive on a write that carries it
     * together with a halt request, and the first such write after power-up
     * still gets swallowed, so it has to be issued twice (same as WCH-Link).
     */
    (void)RVSWD_DMI_Write(RVSWD_DMI_DMCONTROL, 0x80000001U);
    (void)RVSWD_DMI_Write(RVSWD_DMI_DMCONTROL, 0x80000001U);

    /*
     * cmderr keeps an undefined value (6 on this part) from power-up. While it
     * is non-zero every abstract command is refused, so clear it the way the
     * spec prescribes: write 1 to each cmderr bit.
     */
    (void)RVSWD_DMI_Write(RVSWD_DMI_ABSTRACTCS, 0x700U);

    /* version == 2 identifies the 0.13 debug module; anything else means the
     * frame went out but no target parsed it. */
    if (RVSWD_DMI_Read(RVSWD_DMI_DMSTATUS, &status) != RVSWD_DP_OK)
    {
        return RVSWD_DP_ERR_LINK;
    }
    if ((status & 0x0FU) != 2U)
    {
        return RVSWD_DP_ERR_LINK;
    }

    return RVSWD_DP_OK;
}

void RVSWD_Reset(void)
{
    if ((rvswd_gpio_ready == 0U) || (rvswd_pins_intact() == 0U))
    {
        RVSWD_Init();
    }

    rvswd_wakeup_sequence();
}
