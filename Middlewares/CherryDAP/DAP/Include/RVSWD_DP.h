#ifndef RVSWD_DP_H
#define RVSWD_DP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RVSWD_DMI_ADDR_MAX 0x7Fu

/* 用到的 DMI 寄存器地址（RISC-V 0.13 debug module，CH32V 实测） */
#define RVSWD_DMI_DATA0      0x04U
#define RVSWD_DMI_DMCONTROL  0x10U
#define RVSWD_DMI_DMSTATUS   0x11U
#define RVSWD_DMI_ABSTRACTCS 0x16U

typedef enum
{
    RVSWD_DP_OK = 0,
    RVSWD_DP_ERR_PARITY,
    RVSWD_DP_ERR_ARGUMENT,
    RVSWD_DP_ERR_LINK      /* DMI 无响应或 dmstatus.version 不是 2 */
} rvswd_dp_result_t;

/**
 * @brief Configure GPIOC for RVSWD: SWCLK and the DIO buffer direction pin as
 *        push-pull outputs, DIO idling as an input with the pull-up on.
 *
 * Only needed after power-up or when something else has taken the port back
 * (PORT_OFF() / DAL_GPIO_DeInit()); the per-frame entry point re-runs it on
 * demand, so a normal session never has to call this directly.
 *
 * Note this is the full configuration, not the free-running state: calling it
 * in the middle of a session also drops DIO to input, which is harmless but
 * slower than letting the frame path do its own idle restore.
 */
void RVSWD_Init(void);

/**
 * @brief Open a debug session: activate the target debug module.
 *
 * Must be called once after power-up and again after a target reset, before any
 * other DMI register is touched. Without it dmactive stays 0 and every write is
 * silently discarded while reads keep returning stale/zero data.
 *
 * Sets dmactive and issues a halt request (same sequence as WCH-Link attach),
 * then clears cmderr and verifies dmstatus.version == 2.
 *
 * @return RVSWD_DP_OK on success, RVSWD_DP_ERR_LINK if the target does not answer.
 */
rvswd_dp_result_t RVSWD_DMI_Init(void);

/**
 * @brief Send an RVSWD DMI write frame.
 * @param address 7-bit DMI register address.
 * @param value 32-bit value to write.
 */
rvswd_dp_result_t RVSWD_DMI_Write(uint8_t address, uint32_t value);

/**
 * @brief Send an RVSWD DMI read frame.
 * @param address 7-bit DMI register address.
 * @param value Receives the 32-bit value on success.
 */
rvswd_dp_result_t RVSWD_DMI_Read(uint8_t address, uint32_t *value);

/**
 * @brief Send the RVSWD wakeup/reset sequence (100 clocks with DIO released).
 *
 * This is the RVSWD protocol wakeup sequence, not the target nRESET pin.
 */
void RVSWD_Reset(void);

#ifdef __cplusplus
}
#endif

#endif /* RVSWD_DP_H */
