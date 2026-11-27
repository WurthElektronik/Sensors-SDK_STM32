/*
 ***************************************************************************************************
 * This file is part of Sensors SDK:
 * https://www.we-online.com/sensors, https://github.com/WurthElektronik/Sensors-SDK
 *
 * THE SOFTWARE INCLUDING THE SOURCE CODE IS PROVIDED "AS IS". YOU ACKNOWLEDGE THAT WÜRTH ELEKTRONIK
 * EISOS MAKES NO REPRESENTATIONS AND WARRANTIES OF ANY KIND RELATED TO, BUT NOT LIMITED
 * TO THE NON-INFRINGEMENT OF THIRD PARTIES' INTELLECTUAL PROPERTY RIGHTS OR THE
 * MERCHANTABILITY OR FITNESS FOR YOUR INTENDED PURPOSE OR USAGE. WÜRTH ELEKTRONIK EISOS DOES NOT
 * WARRANT OR REPRESENT THAT ANY LICENSE, EITHER EXPRESS OR IMPLIED, IS GRANTED UNDER ANY PATENT
 * RIGHT, COPYRIGHT, MASK WORK RIGHT, OR OTHER INTELLECTUAL PROPERTY RIGHT RELATING TO ANY
 * COMBINATION, MACHINE, OR PROCESS IN WHICH THE PRODUCT IS USED. INFORMATION PUBLISHED BY
 * WÜRTH ELEKTRONIK EISOS REGARDING THIRD-PARTY PRODUCTS OR SERVICES DOES NOT CONSTITUTE A LICENSE
 * FROM WÜRTH ELEKTRONIK EISOS TO USE SUCH PRODUCTS OR SERVICES OR A WARRANTY OR ENDORSEMENT
 * THEREOF
 *
 * THIS SOURCE CODE IS PROTECTED BY A LICENSE.
 * FOR MORE INFORMATION PLEASE CAREFULLY READ THE LICENSE AGREEMENT FILE (license_terms_wsen_sdk.pdf)
 * LOCATED IN THE ROOT DIRECTORY OF THIS DRIVER PACKAGE.
 *
 * COPYRIGHT (c) 2026 Würth Elektronik eiSos GmbH & Co. KG
 *
 ***************************************************************************************************
 */

/**
 * @file
 * @brief Header file for the WSEN-ITDS-2533030301601 sensor driver.
 */

#ifndef _WSEN_ITDS_2533030301601_H
#define _WSEN_ITDS_2533030301601_H

/* Includes */
#include "../WeSensorsSDK.h"
#include <stdint.h>

/* Constants */
#define HBWITDS_AVG_MAX_SAMPLES 4096U   /**< Maximum number of samples for averaging */
#define HBWITDS_ID 0x7BU                /**< Expected DEVICE_ID value */
#define HBWITDS_RESET_MAX_POLLS 10U     /**< Maximum number of SW_RESET polls */
#define HBWITDS_RESET_POLL_DELAY_MS 10U /**< Delay between SW_RESET polls [ms] */

/* Register Addresses */
#define HBWITDS_PIN_CTRL 0x02U           /**< SDO pin control (R/W) */
#define HBWITDS_FIFO_CTRL1 0x07U         /**< FIFO control 1, WTM[7:0] (R/W) */
#define HBWITDS_FIFO_CTRL2 0x08U         /**< FIFO control 2, STOP_ON_WTM and WTM8 (R/W) */
#define HBWITDS_FIFO_CTRL3 0x09U         /**< FIFO control 3, BDR_XL (R/W) */
#define HBWITDS_FIFO_CTRL4 0x0AU         /**< FIFO control 4, timestamp decimation, FIFO mode (R/W) */
#define HBWITDS_COUNTER_BDR_REG1 0x0BU   /**< Counter batch data rate 1 (R/W) */
#define HBWITDS_COUNTER_BDR_REG2 0x0CU   /**< Counter batch data rate 2 (R/W) */
#define HBWITDS_INT0_CTRL 0x0DU          /**< INT0 pin control (R/W) */
#define HBWITDS_INT1_CTRL 0x0EU          /**< INT1 pin control (R/W) */
#define HBWITDS_DEVICE_ID 0x0FU          /**< Device ID, read-only */
#define HBWITDS_CTRL_1 0x10U             /**< Accelerometer control 1 (R/W) */
#define HBWITDS_CTRL_3 0x12U             /**< Control register 3 (R/W) */
#define HBWITDS_CTRL_4 0x13U             /**< Control register 4 (R/W) */
#define HBWITDS_CTRL_5 0x14U             /**< Control register 5 (R/W) */
#define HBWITDS_CTRL_6 0x15U             /**< Control register 6 (R/W) */
#define HBWITDS_CTRL_7 0x16U             /**< Control register 7 (R/W) */
#define HBWITDS_CTRL_8 0x17U             /**< Control register 8, filter configuration (R/W) */
#define HBWITDS_CTRL_10 0x19U            /**< Control register 10, timestamp enable (R/W) */
#define HBWITDS_ALL_INT_SRC 0x1AU        /**< Source of all interrupts, read-only */
#define HBWITDS_WAKE_UP_SRC 0x1BU        /**< Wake-up interrupt source, read-only */
#define HBWITDS_STATUS 0x1EU             /**< Status register, read-only */
#define HBWITDS_T_OUT_L 0x20U            /**< Temperature output [7:0], read-only */
#define HBWITDS_T_OUT_H 0x21U            /**< Temperature output [15:8], read-only */
#define HBWITDS_X_OUT_L 0x28U            /**< X acceleration output [7:0], read-only */
#define HBWITDS_X_OUT_H 0x29U            /**< X acceleration output [15:8], read-only */
#define HBWITDS_Y_OUT_L 0x2AU            /**< Y acceleration output [7:0], read-only */
#define HBWITDS_Y_OUT_H 0x2BU            /**< Y acceleration output [15:8], read-only */
#define HBWITDS_Z_OUT_L 0x2CU            /**< Z acceleration output [7:0], read-only */
#define HBWITDS_Z_OUT_H 0x2DU            /**< Z acceleration output [15:8], read-only */
#define HBWITDS_FIFO_STATUS1 0x3AU       /**< FIFO status 1, DIFF_FIFO[7:0], read-only */
#define HBWITDS_FIFO_STATUS2 0x3BU       /**< FIFO status 2, flags and DIFF_FIFO[9:8], read-only */
#define HBWITDS_TIMESTAMP0 0x40U         /**< Timestamp [7:0], read-only */
#define HBWITDS_TIMESTAMP1 0x41U         /**< Timestamp [15:8], read-only */
#define HBWITDS_TIMESTAMP2 0x42U         /**< Timestamp [23:16], read-only */
#define HBWITDS_TIMESTAMP3 0x43U         /**< Timestamp [31:24], read-only */
#define HBWITDS_SLOPE_EN 0x56U           /**< Slope enable (R/W) */
#define HBWITDS_INTERRUPTS_EN 0x58U      /**< Interrupt functions enable (R/W) */
#define HBWITDS_WAKE_UP_THS 0x5BU        /**< Wake-up threshold (R/W) */
#define HBWITDS_WAKE_UP_DUR 0x5CU        /**< Wake-up and sleep duration (R/W) */
#define HBWITDS_MD0_CFG 0x5EU            /**< Function routing to INT0 (R/W) */
#define HBWITDS_MD1_CFG 0x5FU            /**< Function routing to INT1 (R/W) */
#define HBWITDS_INTERNAL_FREQ_FINE 0x63U /**< Internal frequency deviation, read-only */
#define HBWITDS_X_OFS_USR 0x73U          /**< X-axis user offset (R/W) */
#define HBWITDS_Y_OFS_USR 0x74U          /**< Y-axis user offset (R/W) */
#define HBWITDS_Z_OFS_USR 0x75U          /**< Z-axis user offset (R/W) */
#define HBWITDS_FIFO_DATA_OUT_TAG 0x78U  /**< FIFO tag, read-only */
#define HBWITDS_FIFO_DATA_OUT_X_L 0x79U  /**< FIFO X data [7:0], read-only */
#define HBWITDS_FIFO_DATA_OUT_X_H 0x7AU  /**< FIFO X data [15:8], read-only */
#define HBWITDS_FIFO_DATA_OUT_Y_L 0x7BU  /**< FIFO Y data [7:0], read-only */
#define HBWITDS_FIFO_DATA_OUT_Y_H 0x7CU  /**< FIFO Y data [15:8], read-only */
#define HBWITDS_FIFO_DATA_OUT_Z_L 0x7DU  /**< FIFO Z data [7:0], read-only */
#define HBWITDS_FIFO_DATA_OUT_Z_H 0x7EU  /**< FIFO Z data [15:8], read-only */
/* Bytes per FIFO word: 1 TAG byte + 6 data bytes (X/Y/Z, 2 bytes each). */
#define HBWITDS_FIFO_WORD_SIZE 7U
/* Min unread FIFO bytes before a DMA burst read starts; stay well below MAX_FIFO_BYTES.
 * Must be multiple of 7 */
#define HBWITDS_RX_FIFO_BULK_MIN 35U
/* Max FIFO bytes per DMA burst. The sensor FIFO holds 3 KB, choose a value below this limit;
 * one word is read out as 7 bytes (1 tag + 6 data). Must be a multiple of 7. */
#define HBWITDS_MAX_FIFO_BYTES 700U

/* FIFO tags (TAG_SENSOR[4:0] in FIFO_DATA_OUT_TAG) */
#define HBWITDS_FIFO_TAG_ACCEL 0x02U       /**< Accelerometer data */
#define HBWITDS_FIFO_TAG_TEMPERATURE 0x03U /**< Temperature data */
#define HBWITDS_FIFO_TAG_TIMESTAMP 0x04U   /**< Timestamp data */

/* Self-test output change limits at FS >= +-4 g */
#define HBWITDS_ST_MIN_MG 800.0f  /**< Minimum output change [mg], valid for FS >= +-4 g */
#define HBWITDS_ST_MAX_MG 3200.0f /**< Maximum output change [mg], valid for FS >= +-4 g */

/* ==========================================================================
 * Register bitfield structures
 * ========================================================================== */

/**
 * @brief PIN_CTRL - Address: 0x02, Type: R/W, Default: 0x3F
 * bit[7]=0(reserved), bit[6]=SDO_PU_EN, bits[5:0]=reserved(default=1)
 */
typedef struct
{
    uint8_t notUsed01 : 6; /**< Reserved. Bits[5:0] default to 1. Do not change. */
    uint8_t sdoPuEn : 1;   /**< SDO_PU_EN: Enable pull-up on SDO/SA0 pin. 0: disconnected (default); 1: connected. */
    uint8_t notUsed02 : 1; /**< Reserved. Must be set to 0. */
} hbwitds_pin_ctrl_t;

/**
 * @brief FIFO_CTRL1 - Address: 0x07, Type: R/W, Default: 0x00
 * bits[7:0]=WTM[7:0]
 */
typedef struct
{
    uint8_t wtm : 8; /**< WTM[7:0]: FIFO watermark threshold LSByte. 1 LSB = 1 sensor word (TAG+6 bytes). Combined with WTM[8] in FIFO_CTRL2. */
} hbwitds_fifo_ctrl1_t;

/**
 * @brief FIFO_CTRL2 - Address: 0x08, Type: R/W, Default: 0x00
 * bit[7]=STOP_ON_WTM, bits[6:1]=0(reserved), bit[0]=WTM8
 */
typedef struct
{
    uint8_t wtm08 : 1;     /**< WTM[8]: FIFO watermark threshold MSBit. Combined with WTM[7:0] in FIFO_CTRL1. */
    uint8_t notUsed01 : 6; /**< Reserved. Must be set to 0. */
    uint8_t stopOnWtm : 1; /**< STOP_ON_WTM: Stop FIFO at watermark. 0: FIFO depth not limited (default); 1: limited to WTM threshold. */
} hbwitds_fifo_ctrl2_t;

/**
 * @brief FIFO_CTRL3 - Address: 0x09, Type: R/W, Default: 0x00
 * bits[7:4]=0(reserved), bits[3:0]=BDR_XL[3:0]
 */
typedef struct
{
    uint8_t bdrXl : 4;     /**< BDR_XL[3:0]: Accelerometer batch data rate. 0000: not batched (default); 1010: 26667 Hz; 1011-1111: not allowed. */
    uint8_t notUsed01 : 4; /**< Reserved. Must be set to 0. */
} hbwitds_fifo_ctrl3_t;

/**
 * @brief FIFO_CTRL4 - Address: 0x0A, Type: R/W, Default: 0x00
 * bits[7:6]=DEC_TS_BATCH[1:0], bits[5:4]=ODR_T_BATCH[1:0], bit[3]=0(reserved), bits[2:0]=FIFO_MODE[2:0]
 */
typedef struct
{
    uint8_t fifoMode : 3;   /**< FIFO_MODE[2:0]: FIFO mode. 000: bypass; 001: FIFO; 011: continuous-to-FIFO; 100: bypass-to-continuous; 110: continuous; 111: bypass-to-FIFO. */
    uint8_t notUsed01 : 1;  /**< Reserved. Must be set to 0. */
    uint8_t odrTBatch : 2;  /**< ODR_T_BATCH[1:0]: Temperature batch rate. 00: not batched (default); 11: 104 Hz. */
    uint8_t decTsBatch : 2; /**< DEC_TS_BATCH[1:0]: Timestamp decimation. 00: not batched (default); 01: x1; 10: x8; 11: x32. */
} hbwitds_fifo_ctrl4_t;

/**
 * @brief COUNTER_BDR_REG1 - Address: 0x0B, Type: R/W, Default: 0x00
 * bit[7]=dataready_pulsed, bit[6]=RST_COUNTER_BDR, bits[5:3]=0(reserved), bits[2:0]=CNT_BDR_TH[10:8]
 */
typedef struct
{
    uint8_t cntBdrTh : 3;      /**< CNT_BDR_TH[10:8]: BDR counter threshold MSBits. Combined with COUNTER_BDR_REG2. */
    uint8_t notUsed01 : 3;     /**< Reserved. Must be set to 0. */
    uint8_t rstCounterBdr : 1; /**< RST_COUNTER_BDR: Reset BDR counter. 0: normal; 1: reset (auto-cleared). */
    uint8_t drdyPlsd : 1;      /**< DRDY_PLSD: DRDY signal mode. 0: latched (default); 1: pulsed (18.75 us pulse width). */
} hbwitds_counter_bdr_reg1_t;

/**
 * @brief COUNTER_BDR_REG2 - Address: 0x0C, Type: R/W, Default: 0x00
 * bits[7:0]=CNT_BDR_TH[7:0]
 */
typedef struct
{
    uint8_t cntBdrTh : 8; /**< CNT_BDR_TH[7:0]: BDR counter threshold LSByte. Combined with COUNTER_BDR_REG1. */
} hbwitds_counter_bdr_reg2_t;

/**
 * @brief INT0_CTRL - Address: 0x0D, Type: R/W, Default: 0x00
 * bit[7]=0, bit[6]=INT0_CNT_BDR, bit[5]=INT0_FIFO_FULL, bit[4]=INT0_FIFO_OVR,
 * bit[3]=INT0_FIFO_TH, bit[2]=INT0_BOOT, bit[1]=0, bit[0]=INT0_DRDY_XL
 */
typedef struct
{
    uint8_t int0DrdyXl : 1;   /**< INT0_DRDY_XL: Accelerometer data-ready on INT0. 0: disabled; 1: enabled. */
    uint8_t notUsed01 : 1;    /**< Reserved. Must be set to 0. */
    uint8_t int0Boot : 1;     /**< INT0_BOOT: Boot status signal on INT0. 0: disabled; 1: enabled. */
    uint8_t int0FifoTh : 1;   /**< INT0_FIFO_TH: FIFO watermark flag on INT0. 0: disabled; 1: enabled. */
    uint8_t int0FifoOvr : 1;  /**< INT0_FIFO_OVR: FIFO overrun interrupt on INT0. 0: disabled; 1: enabled. */
    uint8_t int0FifoFull : 1; /**< INT0_FIFO_FULL: FIFO full interrupt on INT0. 0: disabled; 1: enabled. */
    uint8_t int0CntBdr : 1;   /**< INT0_CNT_BDR: BDR counter threshold flag on INT0. 0: disabled; 1: enabled. */
    uint8_t notUsed02 : 1;    /**< Reserved. Must be set to 0. */
} hbwitds_int0_ctrl_t;

/**
 * @brief INT1_CTRL - Address: 0x0E, Type: R/W, Default: 0x00
 * bit[7]=0, bit[6]=INT1_CNT_BDR, bit[5]=INT1_FIFO_FULL, bit[4]=INT1_FIFO_OVR,
 * bit[3]=INT1_FIFO_TH, bit[2]=INT1_DRDY_TEMP, bit[1]=0, bit[0]=INT1_DRDY_XL
 */
typedef struct
{
    uint8_t int1DrdyXl : 1;   /**< INT1_DRDY_XL: Accelerometer data-ready on INT1. 0: disabled; 1: enabled. */
    uint8_t notUsed01 : 1;    /**< Reserved. Must be set to 0. */
    uint8_t int1DrdyTemp : 1; /**< INT1_DRDY_TEMP: Temperature data-ready on INT1. 0: disabled; 1: enabled. */
    uint8_t int1FifoTh : 1;   /**< INT1_FIFO_TH: FIFO watermark flag on INT1. 0: disabled; 1: enabled. */
    uint8_t int1FifoOvr : 1;  /**< INT1_FIFO_OVR: FIFO overrun interrupt on INT1. 0: disabled; 1: enabled. */
    uint8_t int1FifoFull : 1; /**< INT1_FIFO_FULL: FIFO full interrupt on INT1. 0: disabled; 1: enabled. */
    uint8_t int1CntBdr : 1;   /**< INT1_CNT_BDR: BDR counter threshold flag on INT1. 0: disabled; 1: enabled. */
    uint8_t notUsed02 : 1;    /**< Reserved. Must be set to 0. */
} hbwitds_int1_ctrl_t;

/**
 * @brief CTRL_1 - Address: 0x10, Type: R/W, Default: 0x00
 * bits[7:5]=XL_EN[2:0], bit[4]=0(reserved), bits[3:2]=FS[1:0]_XL, bit[1]=LPF2_XL_EN, bit[0]=0(reserved)
 */
typedef struct
{
    uint8_t notUsed01 : 1; /**< Reserved. Must be set to 0. */
    uint8_t lpf2XlEn : 1;  /**< LPF2_XL_EN: Second digital LPF. 0: first stage output (default); 1: LPF2 output selected. */
    uint8_t fsXl : 2;      /**< FS_XL[1:0]: Full-scale selection. 00: +-2g; 01: +-16g; 10: +-4g; 11: +-8g. */
    uint8_t notUsed02 : 1; /**< Reserved. Must be set to 0. */
    uint8_t xlEn : 3;      /**< XL_EN[2:0]: Accelerometer ODR/enable. 000: power-down (default); 101: 26.667 kHz. All other values not allowed. */
} hbwitds_ctrl_1_t;

/**
 * @brief CTRL_3 - Address: 0x12, Type: R/W, Default: 0x04 (IF_INC=1)
 * bit[7]=BOOT, bit[6]=BDU, bit[5]=H_LACTIVE, bit[4]=PP_OD,
 * bit[3]=SIM, bit[2]=IF_INC, bit[1]=0(reserved), bit[0]=SW_RESET
 */
typedef struct
{
    uint8_t swReset : 1;   /**< SW_RESET: Software reset. 0: normal mode; 1: reset device (self-clearing). */
    uint8_t notUsed01 : 1; /**< Reserved. Must be set to 0. */
    uint8_t ifInc : 1;     /**< IF_INC: Address auto-increment on multi-byte access. 0: disabled; 1: enabled (default). */
    uint8_t sim : 1;       /**< SIM: SPI mode. 0: 4-wire (default); 1: 3-wire. */
    uint8_t ppOd : 1;      /**< PP_OD: INT pin output type. 0: push-pull (default); 1: open-drain. */
    uint8_t hLactive : 1;  /**< H_LACTIVE: INT pin polarity. 0: active high (default); 1: active low. */
    uint8_t bdu : 1;       /**< BDU: Block data update. 0: continuous (default); 1: blocked until MSB and LSB read. */
    uint8_t boot : 1;      /**< BOOT: Reboot memory content. 0: normal (default); 1: reboot (self-clearing). Note: accelerometer must be ON. */
} hbwitds_ctrl_3_t;

/**
 * @brief CTRL_4 - Address: 0x13, Type: R/W, Default: 0x00
 * bits[7:6]=0(reserved), bit[5]=INT1_on_INT0, bit[4]=0(reserved),
 * bit[3]=DRDY_MASK, bits[2:1]=0(reserved), bit[0]=1AX_TO_3REGOUT
 */
typedef struct
{
    uint8_t _1axTo3regout : 1; /**< 1AX_TO_3REGOUT: Copy selected single axis to all XYZ output registers. 0: disabled; 1: enabled. */
    uint8_t notUsed01 : 2;     /**< Reserved. Must be set to 0. */
    uint8_t drdyMask : 1;      /**< DRDY_MASK: Mask DRDY until filter settling ends. 0: not masked (default); 1: masked. */
    uint8_t notUsed02 : 1;     /**< Reserved. Must be set to 0. */
    uint8_t int1OnInt0 : 1;    /**< INT1_ON_INT0: Route all INT1 signals to INT0. 0: INT0/INT1 independent (default); 1: all INT1 signals OR'd on INT0. */
    uint8_t notUsed03 : 2;     /**< Reserved. Must be set to 0. */
} hbwitds_ctrl_4_t;

/**
 * @brief CTRL_5 - Address: 0x14, Type: R/W, Default: 0x00
 * bit[7]=0(reserved), bits[6:5]=ROUNDING[1:0], bits[4:2]=0(reserved), bits[1:0]=ST[1:0]_XL
 */
typedef struct
{
    uint8_t stXl : 2;      /**< ST_XL[1:0]: Self-test mode. 00: disabled; 01: positive sign; 10: negative sign; 11: not allowed. */
    uint8_t notUsed01 : 3; /**< Reserved. Must be set to 0. */
    uint8_t rounding : 2;  /**< ROUNDING[1:0]: Circular burst mode (wraparound) read of the output registers. 00: no wraparound; 01: wraparound enabled. */
    uint8_t notUsed02 : 1; /**< Reserved. Must be set to 0. */
} hbwitds_ctrl_5_t;

/**
 * @brief CTRL_6 - Address: 0x15, Type: R/W, Default: 0x00
 * bits[7:4]=0(reserved), bit[3]=USR_OFF_W, bit[2]=0(reserved), bits[1:0]=XL_AXIS_SEL[1:0]
 */
typedef struct
{
    uint8_t xlAxisSel : 2; /**< XL_AXIS_SEL[1:0]: Active axis. 00: XYZ (default); 01: X only; 10: Y only; 11: Z only. Change only in power-down mode. */
    uint8_t notUsed01 : 1; /**< Reserved. Must be set to 0. */
    uint8_t usrOffW : 1;   /**< USR_OFF_W: User offset weight. 0: 1 LSB = 2^-10 g; 1: 1 LSB = 2^-6 g. */
    uint8_t notUsed02 : 4; /**< Reserved. Must be set to 0. */
} hbwitds_ctrl_6_t;

/**
 * @brief CTRL_7 - Address: 0x16, Type: R/W, Default: 0x00
 * bits[7:2]=0(reserved), bit[1]=USR_OFF_ON_OUT, bit[0]=0(reserved)
 */
typedef struct
{
    uint8_t notUsed01 : 1;   /**< Reserved. Must be set to 0. */
    uint8_t usrOffOnOut : 1; /**< USR_OFF_ON_OUT: Apply user offset to output (low-pass path only). 0: bypassed (default); 1: enabled. */
    uint8_t notUsed02 : 6;   /**< Reserved. Must be set to 0. */
} hbwitds_ctrl_7_t;

/**
 * @brief CTRL_8 - Address: 0x17, Type: R/W, Default: 0x00
 * bits[7:5]=HPCF_XL[2:0], bit[4]=HP_REF_MODE_XL, bit[3]=FASTSETTL_MODE_XL,
 * bit[2]=FDS, bits[1:0]=0(reserved)
 */
typedef struct
{
    uint8_t notUsed01 : 2;       /**< Reserved. Must be set to 0. */
    uint8_t fds : 1;             /**< FDS: Filter path. 0: low-pass path; 1: high-pass path. */
    uint8_t fastsettlModeXl : 1; /**< FASTSETTL_MODE_XL: Fast settling mode. 0: disabled (default); 1: enabled (second sample is valid). */
    uint8_t hpRefModeXl : 1;     /**< HP_REF_MODE_XL: HP reference mode. 0: disabled (default); 1: enabled (requires FDS=1 and HPCF_XL=111). */
    uint8_t hpcfXl : 3;          /**< HPCF_XL[2:0]: LPF2/HPF cutoff. 000:ODR/4; 001:ODR/10; 010:ODR/20; 011:ODR/45; 100:ODR/100; 101:ODR/200; 110:ODR/400; 111:ODR/800. */
} hbwitds_ctrl_8_t;

/**
 * @brief CTRL_10 - Address: 0x19, Type: R/W, Default: 0x00
 * bits[7:6]=0(reserved), bit[5]=TIMESTAMP_EN, bits[4:0]=0(reserved)
 */
typedef struct
{
    uint8_t notUsed01 : 5;   /**< Reserved. Must be set to 0. */
    uint8_t timestampEn : 1; /**< TIMESTAMP_EN: Enable timestamp counter. 0: disabled (default); 1: enabled. Readable from TIMESTAMP0-TIMESTAMP3 (0x40-0x43). */
    uint8_t notUsed02 : 2;   /**< Reserved. Must be set to 0. */
} hbwitds_ctrl_10_t;

/**
 * @brief ALL_INT_SRC - Address: 0x1A, Type: R
 * bit[7]=TIMESTAMP_ENDCOUNT, bit[6]=0, bit[5]=SLEEP_CHANGE_IA,
 * bits[4:2]=0, bit[1]=WU_IA, bit[0]=0
 */
typedef struct
{
    uint8_t notUsed01 : 1;         /**< Reserved. */
    uint8_t wuIa : 1;              /**< WU_IA: Wake-up event status. 0: not detected; 1: detected. */
    uint8_t notUsed02 : 3;         /**< Reserved. */
    uint8_t sleepChangeIa : 1;     /**< SLEEP_CHANGE_IA: Activity/inactivity change detected. 0: not detected; 1: detected. */
    uint8_t notUsed03 : 1;         /**< Reserved. */
    uint8_t timestampEndcount : 1; /**< TIMESTAMP_ENDCOUNT: Timestamp overflow alert within 6.4 ms. 0: no overflow; 1: overflow. */
} hbwitds_all_int_src_t;

/**
 * @brief WAKE_UP_SRC - Address: 0x1B, Type: R
 * bit[7]=0, bit[6]=SLEEP_CHANGE_IA, bit[5]=0, bit[4]=SLEEP_STATE_IA,
 * bit[3]=WU_IA, bit[2]=X_WU, bit[1]=Y_WU, bit[0]=Z_WU
 */
typedef struct
{
    uint8_t zWu : 1;           /**< Z_WU: Wake-up on Z-axis. 0: not detected; 1: detected. */
    uint8_t yWu : 1;           /**< Y_WU: Wake-up on Y-axis. 0: not detected; 1: detected. */
    uint8_t xWu : 1;           /**< X_WU: Wake-up on X-axis. 0: not detected; 1: detected. */
    uint8_t wuIa : 1;          /**< WU_IA: Wake-up event on any axis. 0: not detected; 1: detected. */
    uint8_t sleepStateIa : 1;  /**< SLEEP_STATE_IA: Sleep event status. 0: not detected; 1: sleep event detected. */
    uint8_t notUsed01 : 1;     /**< Reserved. */
    uint8_t sleepChangeIa : 1; /**< SLEEP_CHANGE_IA: Activity/inactivity change status. 0: not detected; 1: change detected. */
    uint8_t notUsed02 : 1;     /**< Reserved. */
} hbwitds_wake_up_src_t;

/**
 * @brief STATUS - Address: 0x1E, Type: R
 * bits[7:3]=0, bit[2]=TDA, bit[1]=0, bit[0]=XLDA
 */
typedef struct
{
    uint8_t xlda : 1;      /**< XLDA: Accelerometer new data available. 0: no new data; 1: new data available. */
    uint8_t notUsed01 : 1; /**< Reserved. */
    uint8_t tda : 1;       /**< TDA: Temperature new data available. 0: no new data; 1: new data available. */
    uint8_t notUsed02 : 5; /**< Reserved. */
} hbwitds_status_t;

/**
 * @brief FIFO_STATUS1 - Address: 0x3A, Type: R
 * bits[7:0]=DIFF_FIFO[7:0]
 */
typedef struct
{
    uint8_t diffFifo : 8; /**< DIFF_FIFO[7:0]: Unread FIFO word count LSByte (TAG+6 bytes per word). Combined with FIFO_STATUS2. */
} hbwitds_fifo_status1_t;

/**
 * @brief FIFO_STATUS2 - Address: 0x3B, Type: R
 * bit[7]=FIFO_WTM_IA, bit[6]=FIFO_OVR_IA, bit[5]=FIFO_FULL_IA,
 * bit[4]=COUNTER_BDR_IA, bit[3]=FIFO_OVR_LATCHED, bit[2]=0, bits[1:0]=DIFF_FIFO[9:8]
 */
typedef struct
{
    uint8_t diffFifo : 2;       /**< DIFF_FIFO[9:8]: Unread FIFO word count MSBits. Combined with FIFO_STATUS1. */
    uint8_t notUsed01 : 1;      /**< Reserved. */
    uint8_t fifoOvrLatched : 1; /**< FIFO_OVR_LATCHED: Latched FIFO overrun. 0: no overrun; 1: overrun (cleared on register read). */
    uint8_t counterBdrIa : 1;   /**< COUNTER_BDR_IA: BDR counter threshold reached. 0: not reached; 1: reached (cleared on register read). */
    uint8_t fifoFullIa : 1;     /**< FIFO_FULL_IA: FIFO full at next ODR. 0: not full; 1: full. */
    uint8_t fifoOvrIa : 1;      /**< FIFO_OVR_IA: FIFO overrun status. 0: not completely filled; 1: completely filled. */
    uint8_t fifoWtmIa : 1;      /**< FIFO_WTM_IA: FIFO at or above watermark. 0: filling below WTM; 1: filling equal to or above WTM. */
} hbwitds_fifo_status2_t;

/**
 * @brief SLOPE_EN - Address: 0x56, Type: R/W, Default: 0x00
 * bits[7:6]=0(reserved), bit[5]=SLEEP_STATUS_ON_INT, bit[4]=SLOPE_FDS,
 * bits[3:1]=0(reserved), bit[0]=LIR
 */
typedef struct
{
    uint8_t lir : 1;              /**< LIR: Latched interrupt. 0: not latched (default); 1: latched until source register read. */
    uint8_t notUsed01 : 3;        /**< Reserved. Must be set to 0. */
    uint8_t slopeFds : 1;         /**< SLOPE_FDS: Filter for wake-up/activity. 0: slope filter (default); 1: HPF applied. */
    uint8_t sleepStatusOnInt : 1; /**< SLEEP_STATUS_ON_INT: INT signal for sleep events. 0: sleep change on INT (default); 1: sleep status on INT. */
    uint8_t notUsed02 : 2;        /**< Reserved. Must be set to 0. */
} hbwitds_slope_en_t;

/**
 * @brief INTERRUPTS_EN - Address: 0x58, Type: R/W, Default: 0x00
 * bit[7]=INTERRUPTS_ENABLE, bits[6:0]=0(reserved)
 */
typedef struct
{
    uint8_t notUsed01 : 7;        /**< Reserved. Must be set to 0. */
    uint8_t interruptsEnable : 1; /**< INTERRUPTS_ENABLE: Enable wake-up/activity/inactivity interrupt logic. 0: disabled (default); 1: enabled. */
} hbwitds_interrupts_en_t;

/**
 * @brief WAKE_UP_THS - Address: 0x5B, Type: R/W, Default: 0x00
 * bit[7]=0(reserved), bit[6]=USR_OFF_ON_WU, bits[5:0]=WK_THS[5:0]
 */
typedef struct
{
    uint8_t wkThs : 6;      /**< WK_THS[5:0]: Wake-up threshold. 1 LSB weight depends on WAKE_THS_W in WAKE_UP_DUR. Default: 000000. */
    uint8_t usrOffOnWu : 1; /**< USR_OFF_ON_WU: Drive low-pass filtered data with user offset to wake-up function (instead of high-pass). */
    uint8_t notUsed01 : 1;  /**< Reserved. Must be set to 0. */
} hbwitds_wake_up_ths_t;

/**
 * @brief WAKE_UP_DUR - Address: 0x5C, Type: R/W, Default: 0x00
 * bit[7]=0(reserved), bits[6:5]=WAKE_DUR[1:0], bit[4]=WAKE_THS_W, bits[3:0]=SLEEP_DUR[3:0]
 */
typedef struct
{
    uint8_t sleepDur : 4;  /**< SLEEP_DUR[3:0]: Duration before sleep mode. 1 LSB = 512 ODR. Default: 0000 (= 16 ODR). */
    uint8_t wakeThsW : 1;  /**< WAKE_THS_W: Wake-up threshold weight. 0: 1 LSB = FS/2^6; 1: 1 LSB = FS/2^8. */
    uint8_t wakeDur : 2;   /**< WAKE_DUR[1:0]: Wake-up duration. 1 LSB = 1 ODR time. Default: 00. */
    uint8_t notUsed01 : 1; /**< Reserved. Must be set to 0. */
} hbwitds_wake_up_dur_t;

/**
 * @brief MD0_CFG - Address: 0x5E, Type: R/W, Default: 0x00
 * bit[7]=INT0_SLEEP_CHANGE, bit[6]=0(reserved), bit[5]=INT0_WU, bits[4:0]=0(reserved)
 */
typedef struct
{
    uint8_t notUsed01 : 5;       /**< Reserved. Must be set to 0. */
    uint8_t int0Wu : 1;          /**< INT0_WU: Route wake-up event to INT0. 0: disabled (default); 1: enabled. */
    uint8_t notUsed02 : 1;       /**< Reserved. Must be set to 0. */
    uint8_t int0SleepChange : 1; /**< INT0_SLEEP_CHANGE: Route activity/inactivity event to INT0. 0: disabled (default); 1: enabled. */
} hbwitds_md0_cfg_t;

/**
 * @brief MD1_CFG - Address: 0x5F, Type: R/W, Default: 0x00
 * bit[7]=INT1_SLEEP_CHANGE, bit[6]=0(reserved), bit[5]=INT1_WU,
 * bits[4:1]=0(reserved), bit[0]=INT1_TIMESTAMP
 */
typedef struct
{
    uint8_t int1Timestamp : 1;   /**< INT1_TIMESTAMP: Route timestamp overflow alert (6.4 ms) to INT1. 0: disabled (default); 1: enabled. */
    uint8_t notUsed01 : 4;       /**< Reserved. Must be set to 0. */
    uint8_t int1Wu : 1;          /**< INT1_WU: Route wake-up event to INT1. 0: disabled (default); 1: enabled. */
    uint8_t notUsed02 : 1;       /**< Reserved. Must be set to 0. */
    uint8_t int1SleepChange : 1; /**< INT1_SLEEP_CHANGE: Route activity/inactivity event to INT1. 0: disabled (default); 1: enabled. */
} hbwitds_md1_cfg_t;

/**
 * @brief INTERNAL_FREQ_FINE - Address: 0x63, Type: R
 * bits[7:0]=FREQ_FINE[7:0] (two's complement, step 0.15%)
 */
typedef struct
{
    uint8_t freqFine : 8; /**< FREQ_FINE[7:0]: ODR correction, two's complement (cast to int8_t before use), step 0.15%. ODR_Actual = 26667 + (0.0015 * (int8_t)FREQ_FINE * 26667). */
} hbwitds_internal_freq_fine_t;

/**
 * @brief FIFO_DATA_OUT_TAG - Address: 0x78, Type: R
 * bits[7:3]=TAG_SENSOR[4:0], bits[2:1]=TAG_CNT[1:0], bit[0]=TAG_PARITY
 */
typedef struct
{
    uint8_t tagParity : 1; /**< TAG_PARITY: Even parity bit for tag byte integrity check. */
    uint8_t tagCnt : 2;    /**< TAG_CNT[1:0]: Batch counter cycling 0-3. */
    uint8_t tagSensor : 5; /**< TAG_SENSOR[4:0]: Data source ID. 0x02: accelerometer; 0x03: temperature; 0x04: timestamp. */
} hbwitds_fifo_data_out_tag_t;

/* ==========================================================================
 * Generic register union
 * ========================================================================== */

/**
 * @brief Generic register union for raw byte and named bitfield access.
 * Use .byte for direct SPI read/write. Use named members for bitfield access.
 */
typedef union
{
    uint8_t byte;                                    /**< Raw byte value for direct register read/write. */
    hbwitds_pin_ctrl_t pin_ctrl;                     /**< PIN_CTRL           (0x02) */
    hbwitds_fifo_ctrl1_t fifo_ctrl1;                 /**< FIFO_CTRL1         (0x07) */
    hbwitds_fifo_ctrl2_t fifo_ctrl2;                 /**< FIFO_CTRL2         (0x08) */
    hbwitds_fifo_ctrl3_t fifo_ctrl3;                 /**< FIFO_CTRL3         (0x09) */
    hbwitds_fifo_ctrl4_t fifo_ctrl4;                 /**< FIFO_CTRL4         (0x0A) */
    hbwitds_counter_bdr_reg1_t counter_bdr_reg1;     /**< COUNTER_BDR_REG1   (0x0B) */
    hbwitds_counter_bdr_reg2_t counter_bdr_reg2;     /**< COUNTER_BDR_REG2   (0x0C) */
    hbwitds_int0_ctrl_t int0_ctrl;                   /**< INT0_CTRL          (0x0D) */
    hbwitds_int1_ctrl_t int1_ctrl;                   /**< INT1_CTRL          (0x0E) */
    hbwitds_ctrl_1_t ctrl_1;                         /**< CTRL_1             (0x10) */
    hbwitds_ctrl_3_t ctrl_3;                         /**< CTRL_3             (0x12) */
    hbwitds_ctrl_4_t ctrl_4;                         /**< CTRL_4             (0x13) */
    hbwitds_ctrl_5_t ctrl_5;                         /**< CTRL_5             (0x14) */
    hbwitds_ctrl_6_t ctrl_6;                         /**< CTRL_6             (0x15) */
    hbwitds_ctrl_7_t ctrl_7;                         /**< CTRL_7             (0x16) */
    hbwitds_ctrl_8_t ctrl_8;                         /**< CTRL_8             (0x17) */
    hbwitds_ctrl_10_t ctrl_10;                       /**< CTRL_10            (0x19) */
    hbwitds_all_int_src_t all_int_src;               /**< ALL_INT_SRC        (0x1A) */
    hbwitds_wake_up_src_t wake_up_src;               /**< WAKE_UP_SRC        (0x1B) */
    hbwitds_status_t status;                         /**< STATUS             (0x1E) */
    hbwitds_fifo_status1_t fifo_status1;             /**< FIFO_STATUS1       (0x3A) */
    hbwitds_fifo_status2_t fifo_status2;             /**< FIFO_STATUS2       (0x3B) */
    hbwitds_slope_en_t slope_en;                     /**< SLOPE_EN           (0x56) */
    hbwitds_interrupts_en_t interrupts_en;           /**< INTERRUPTS_EN      (0x58) */
    hbwitds_wake_up_ths_t wake_up_ths;               /**< WAKE_UP_THS        (0x5B) */
    hbwitds_wake_up_dur_t wake_up_dur;               /**< WAKE_UP_DUR        (0x5C) */
    hbwitds_md0_cfg_t md0_cfg;                       /**< MD0_CFG            (0x5E) */
    hbwitds_md1_cfg_t md1_cfg;                       /**< MD1_CFG            (0x5F) */
    hbwitds_internal_freq_fine_t internal_freq_fine; /**< FREQ_FINE          (0x63) */
    hbwitds_fifo_data_out_tag_t fifo_data_out_tag;   /**< FIFO_OUT_TAG       (0x78) */
} hbwitds_reg_t;

/* ==========================================================================
 * FIFO output raw word
 * ========================================================================== */

/**
 * @brief Raw FIFO output word. Each word = 1 TAG byte + 6 DATA bytes.
 */
typedef struct
{
    uint8_t tag;     /**< FIFO tag byte (0x78): identifies sensor and data type. */
    uint8_t data[6]; /**< FIFO data bytes (0x79-0x7E): three 16-bit values, low byte first (X_L, X_H, Y_L, Y_H, Z_L, Z_H). */
} hbwitds_fifo_out_raw_t;

/* ==========================================================================
 * Enumeration
 * ========================================================================== */

/**
 * @brief XL_AXIS_SEL[1:0] — Active accelerometer axis selection (CTRL_6, bit[1:0]).
 * @note Axis selection must only be changed when the device is in power-down mode.
 */
typedef enum
{
    HBWITDS_AXIS_XYZ = 0x00U, /**< 00: All three axes active — X, Y, Z (default). */
    HBWITDS_AXIS_X = 0x01U,   /**< 01: X-axis only.                               */
    HBWITDS_AXIS_Y = 0x02U,   /**< 10: Y-axis only.                               */
    HBWITDS_AXIS_Z = 0x03U    /**< 11: Z-axis only.                               */
} hbwitds_axis_t;

/**
 * @brief XL_EN[2:0] — Accelerometer output data rate and enable control (CTRL_1, bit[7:5]).
 */
typedef enum
{
    HBWITDS_XL_ODR_POWER_DOWN = 0x00U, /**< 000: Power-down mode (default).  */
    HBWITDS_XL_ODR_26667_HZ = 0x05U    /**< 101: 26.667 kHz output data rate. All other values not allowed. */
} hbwitds_xl_odr_t;

/**
 * @brief FS_XL[1:0] — Accelerometer full-scale selection (CTRL_1, bit[3:2]).
 */
typedef enum
{
    HBWITDS_FS_XL_2G = 0x00U,  /**< 00: ±2g full-scale (default). Sensitivity: 0.061 mg/LSB.  */
    HBWITDS_FS_XL_16G = 0x01U, /**< 01: ±16g full-scale.          Sensitivity: 0.488 mg/LSB.  */
    HBWITDS_FS_XL_4G = 0x02U,  /**< 10: ±4g full-scale.           Sensitivity: 0.122 mg/LSB.  */
    HBWITDS_FS_XL_8G = 0x03U   /**< 11: ±8g full-scale.           Sensitivity: 0.244 mg/LSB.  */
} hbwitds_fs_xl_t;

/**
 * @brief HPCF_XL[2:0] — LPF2 / HPF cutoff frequency selection (CTRL_8, bit[7:5]).
 * @note Cutoff is expressed as a fraction of the output data rate (ODR = 26.667 kHz).
 */
typedef enum
{
    HBWITDS_HPCF_XL_ODR_DIV_4 = 0x00U,   /**< 000: Cutoff = ODR / 4   (~6.667 kHz). */
    HBWITDS_HPCF_XL_ODR_DIV_10 = 0x01U,  /**< 001: Cutoff = ODR / 10  (~2.667 kHz). */
    HBWITDS_HPCF_XL_ODR_DIV_20 = 0x02U,  /**< 010: Cutoff = ODR / 20  (~1.333 kHz). */
    HBWITDS_HPCF_XL_ODR_DIV_45 = 0x03U,  /**< 011: Cutoff = ODR / 45  (~593 Hz).    */
    HBWITDS_HPCF_XL_ODR_DIV_100 = 0x04U, /**< 100: Cutoff = ODR / 100 (~267 Hz).    */
    HBWITDS_HPCF_XL_ODR_DIV_200 = 0x05U, /**< 101: Cutoff = ODR / 200 (~133 Hz).    */
    HBWITDS_HPCF_XL_ODR_DIV_400 = 0x06U, /**< 110: Cutoff = ODR / 400 (~67 Hz).     */
    HBWITDS_HPCF_XL_ODR_DIV_800 = 0x07U  /**< 111: Cutoff = ODR / 800 (~33 Hz).     */
} hbwitds_hpcf_xl_t;

/**
 * @brief Generic enable/disable state.
 */
typedef enum
{
    HBWITDS_DISABLE = 0, /**< Feature disabled. */
    HBWITDS_ENABLE = 1   /**< Feature enabled.  */
} hbwitds_state_t;

/* ==========================================================================
 * Public API
 * ========================================================================== */

#ifdef __cplusplus
extern "C"
{
#endif

/* --- General / initialization --- */
int8_t HBWITDS_getDefaultInterface(WE_sensorInterface_t* sensorInterface);
int8_t HBWITDS_getDeviceID(WE_sensorInterface_t* sensorInterface, uint8_t* deviceID);
int8_t HBWITDS_sensorInit(WE_sensorInterface_t* sensorInterface);
int8_t HBWITDS_reset(WE_sensorInterface_t* sensorInterface);

/* --- Accelerometer configuration --- */
int8_t HBWITDS_setBlockDataUpdate(WE_sensorInterface_t* sensorInterface, uint8_t enable);
int8_t HBWITDS_setDataRate(WE_sensorInterface_t* sensorInterface, uint8_t odr);
int8_t HBWITDS_setFullScale(WE_sensorInterface_t* sensorInterface, uint8_t fs);
int8_t HBWITDS_setFilterPath(WE_sensorInterface_t* sensorInterface, uint8_t ctrl1xlConfig, uint8_t ctrl8xlConfig);
int8_t HBWITDS_setAxisMode(WE_sensorInterface_t* sensorInterface, hbwitds_axis_t axisMode);

/* --- Acceleration data --- */
int8_t HBWITDS_getAccelDataReady(WE_sensorInterface_t* sensorInterface, uint8_t* dataReady);
int8_t HBWITDS_getRawAcceleration(WE_sensorInterface_t* sensorInterface, int16_t data[3]);

/* --- FIFO configuration --- */
int8_t HBWITDS_setDataReadyMask(WE_sensorInterface_t* sensorInterface, uint8_t enable);
int8_t HBWITDS_setFifoWatermark(WE_sensorInterface_t* sensorInterface, uint16_t watermark);
int8_t HBWITDS_setFifoStopOnWatermark(WE_sensorInterface_t* sensorInterface, uint8_t enable);
int8_t HBWITDS_setFifoBatchDataRate(WE_sensorInterface_t* sensorInterface, uint8_t bdr);
int8_t HBWITDS_setFifoMode(WE_sensorInterface_t* sensorInterface, uint8_t mode);
int8_t HBWITDS_setTimestampEnable(WE_sensorInterface_t* sensorInterface, uint8_t enable);
int8_t HBWITDS_setFifoTimestampBatching(WE_sensorInterface_t* sensorInterface, uint8_t decimation);

/* --- FIFO readout (DMA) --- */
int8_t HBWITDS_getFifoStatus(WE_sensorInterface_t* sensorInterface, uint16_t* fifoBytesAvailable, uint8_t* overrun);
int8_t HBWITDS_readFifoStart_DMA(WE_sensorInterface_t* sensorInterface, uint16_t len, uint8_t* txBuf, uint8_t* rxBuf);
uint8_t HBWITDS_isFifoDmaBusy(void);
int8_t HBWITDS_readFifoLoop_DMA(WE_sensorInterface_t* sensorInterface, uint8_t* txBuf, uint8_t* rxBuf, uint16_t* bytesRead);

/* --- Offset correction and self-test --- */
int8_t HBWITDS_setOffsetWeight(WE_sensorInterface_t* sensorInterface, uint8_t weight16mg);
int8_t HBWITDS_setUserOffsets(WE_sensorInterface_t* sensorInterface, const int8_t offsets[3]);
int8_t HBWITDS_getUserOffsets(WE_sensorInterface_t* sensorInterface, int8_t offsets[3]);
int8_t HBWITDS_setOffsetCorrection(WE_sensorInterface_t* sensorInterface, uint8_t enable);
int8_t HBWITDS_setSelfTest(WE_sensorInterface_t* sensorInterface, uint8_t mode);

/* --- Wake-up and interrupts --- */
int8_t HBWITDS_setWakeUpThreshold(WE_sensorInterface_t* sensorInterface, uint8_t threshold);
int8_t HBWITDS_setWakeUpThresholdWeight(WE_sensorInterface_t* sensorInterface, uint8_t weight);
int8_t HBWITDS_setWakeUpDuration(WE_sensorInterface_t* sensorInterface, uint8_t duration);
int8_t HBWITDS_setWakeUpFilter(WE_sensorInterface_t* sensorInterface, uint8_t useHighPass);
int8_t HBWITDS_setLatchedInterrupt(WE_sensorInterface_t* sensorInterface, uint8_t enable);
int8_t HBWITDS_setInterruptsEnable(WE_sensorInterface_t* sensorInterface, uint8_t enable);
int8_t HBWITDS_setInterruptPinConfig(WE_sensorInterface_t* sensorInterface, uint8_t activeLow, uint8_t openDrain);
int8_t HBWITDS_routeWakeUpToInt0(WE_sensorInterface_t* sensorInterface, uint8_t enable);
int8_t HBWITDS_routeWakeUpToInt1(WE_sensorInterface_t* sensorInterface, uint8_t enable);
int8_t HBWITDS_getWakeUpSource(WE_sensorInterface_t* sensorInterface, hbwitds_wake_up_src_t* source);

#ifdef WE_USE_FLOAT
/* --- Float conversion helpers --- */
float HBWITDS_convertAccelerationToMg(uint8_t fs, int16_t rawValue);
int8_t HBWITDS_checkSelfTestValue(float offMg, float onMg);
#endif /* WE_USE_FLOAT */

#ifdef __cplusplus
}
#endif

#endif /* _WSEN_ITDS_2533030301601_H */
