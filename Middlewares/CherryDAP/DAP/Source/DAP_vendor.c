/*
 * Copyright (c) 2013-2017 ARM Limited. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the License); you may
 * not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an AS IS BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * ----------------------------------------------------------------------
 *
 * $Date:        1. December 2017
 * $Revision:    V2.0.0
 *
 * Project:      CMSIS-DAP Source
 * Title:        DAP_vendor.c CMSIS-DAP Vendor Commands
 *
 *---------------------------------------------------------------------------*/

#include "DAP_config.h"
#include "DAP.h"
#include "RVSWD_DP.h"

//**************************************************************************************************
/**
\defgroup DAP_Vendor_Adapt_gr Adapt Vendor Commands
\ingroup DAP_Vendor_gr
@{

The file DAP_vendor.c provides template source code for extension of a Debug Unit with
Vendor Commands. Copy this file to the project folder of the Debug Unit and add the
file to the MDK-ARM project under the file group Configuration.
*/

/** Tracks whether the target debug module has been activated in this session.
 *  Cleared by the wakeup command, set once RVSWD_DMI_Init() succeeds. */
static uint8_t rvswd_dm_ready = 0U;

/** Activate the target debug module on first use.
 *
 *  Skipping this is the classic failure mode: the RVSWD link looks healthy
 *  (dmstatus still reads back) but every DMI write is dropped because
 *  dmactive is 0. Retried on every call until it succeeds, so a target that
 *  was powered down and back up will recover by itself. */
static void rvswd_ensure_dm(void) {
  if (rvswd_dm_ready == 0U) {
    if (RVSWD_DMI_Init() == RVSWD_DP_OK) {
      rvswd_dm_ready = 1U;
    }
  }
}

/** Process DAP Vendor Command and prepare Response Data
\param request   pointer to request data
\param response  pointer to response data
\return          number of bytes in response (lower 16 bits)
                 number of bytes in request (upper 16 bits)
*/
uint32_t DAP_ProcessVendorCommand(const uint8_t *request, uint8_t *response) {
  uint32_t num = (1U << 16) | 1U;

  *response++ = *request;        // copy Command ID

  switch (*request++) {          // first byte in request is Command ID
    case ID_DAP_Vendor0:
#if 0                            // example user command
      num += 1U << 16;           // increment request count
      if (*request == 1U) {      // when first command data byte is 1
        *response++ = 'X';       // send 'X' as response
        num++;                   // increment response count
      }
#endif
      break;

    case ID_DAP_Vendor1:  break;
    case ID_DAP_Vendor2:  break;
    case ID_DAP_Vendor3:  break;
    case ID_DAP_Vendor4:  break;
    case ID_DAP_Vendor5:  break;
    case ID_DAP_Vendor6:  break;
    case ID_DAP_Vendor7:  break;
    case ID_DAP_Vendor8:  break;
    case ID_DAP_Vendor9:  break;
    case ID_DAP_Vendor10: break;
    case ID_DAP_Vendor11: break;
    case ID_DAP_Vendor12: break;
    case ID_DAP_Vendor13: break;
    case ID_DAP_Vendor14: break;
    case ID_DAP_Vendor15: break;
    case ID_DAP_Vendor16: break;
    case ID_DAP_Vendor17: break;
    case ID_DAP_Vendor18: break;
    case ID_DAP_Vendor19: break;
    case ID_DAP_Vendor20: break;
    case ID_DAP_Vendor21: break;
    case ID_DAP_Vendor22: break;
    case ID_DAP_Vendor23: break;
    case ID_DAP_Vendor24: break;
    case ID_DAP_Vendor25: break;
    case ID_DAP_Vendor26: {
      // RVSWD reset/wakeup; no command data.
      // Wakeup re-syncs the link but does not activate the debug module, so
      // force the next DMI access to run the attach sequence again.
      rvswd_dm_ready = 0U;
      RVSWD_Reset();
      *response++ = DAP_OK;
      num++;
      break;
    }
    case ID_DAP_Vendor27: {
      // Request: address, value[31:0] (little-endian). Response: status.
      uint8_t address = request[0];
      uint32_t value = (uint32_t)request[1] |
                       ((uint32_t)request[2] << 8) |
                       ((uint32_t)request[3] << 16) |
                       ((uint32_t)request[4] << 24);

      num += 5U << 16;
      rvswd_ensure_dm();
      *response++ = (RVSWD_DMI_Write(address, value) == RVSWD_DP_OK) ? DAP_OK : DAP_ERROR;
      num++;
      break;
    }
    case ID_DAP_Vendor28: {
      // Request: address. Response: status, value[31:0] (little-endian).
      uint8_t address = request[0];
      uint32_t value = 0U;
      rvswd_dp_result_t status;

      num += 1U << 16;
      rvswd_ensure_dm();
      status = RVSWD_DMI_Read(address, &value);
      *response++ = (status == RVSWD_DP_OK) ? DAP_OK : DAP_ERROR;
      *response++ = (uint8_t)value;
      *response++ = (uint8_t)(value >> 8);
      *response++ = (uint8_t)(value >> 16);
      *response++ = (uint8_t)(value >> 24);
      num += 5U;
      break;
    }
    case ID_DAP_Vendor29: {
      num += 1U << 16;           // increment request count
      extern uint32_t cJtag_vref;
      if (((*request) >= 15) && ((*request) <= 33))
      {
        cJtag_vref = (*request)*100;
      }
      *response++ = DAP_OK;
      num++;
      break;
    }
    case ID_DAP_Vendor30: {
        RTC->BAKP19 = 0x5afe;
        NVIC_SystemReset();
        break;
    }
    case ID_DAP_Vendor31: {
        num += 1U << 16;           // increment request count
    extern void cJtag_active(void);
    extern void cJtag_active_long(void);
    extern uint8_t cJtag_enabled;
        if (*request == 1U) {        // short connect sequence (2-wire only)
            cJtag_enabled = 1;       // enable cJTAG
            cJtag_active();
            *response++ = DAP_OK;
            num++;
        } else if (*request == 2U) { // standard connect sequence (4-wire compatible)
            cJtag_enabled = 1;       // enable cJTAG
            cJtag_active_long();
            *response++ = DAP_OK;
            num++;
        }
        break;
    }
  }
  return (num);
}

///@}
