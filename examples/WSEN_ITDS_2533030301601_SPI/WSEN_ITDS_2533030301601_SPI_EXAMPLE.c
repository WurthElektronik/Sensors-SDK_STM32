/*
 ***************************************************************************************************
 * This file is part of Sensors SDK:
 * https://www.we-online.com/sensors, https://github.com/WurthElektronik/Sensors-SDK_STM32
 *
 * THE SOFTWARE INCLUDING THE SOURCE CODE IS PROVIDED “AS IS”. YOU ACKNOWLEDGE THAT WÜRTH ELEKTRONIK
 * EISOS MAKES NO REPRESENTATIONS AND WARRANTIES OF ANY KIND RELATED TO, BUT NOT LIMITED
 * TO THE NON-INFRINGEMENT OF THIRD PARTIES’ INTELLECTUAL PROPERTY RIGHTS OR THE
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
 * @brief WSEN_itds SPI example.
 *
 * Basic usage of the HIGH BANDWIDTH ITDS connected via SPI.
 */
#include "../SensorsSDK/WSEN_ITDS_2533030301601/WSEN_ITDS_2533030301601.h"
#include "gpio.h"
#include "spi.h"
#include <examples/WSEN_ITDS_2533030301601_SPI/WSEN_ITDS_2533030301601_SPI_EXAMPLE.h>
#include <math.h>
#include <platform.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Full scale used for the configuration and for the conversion to mg */
#define HBWITDS_EXAMPLE_FULL_SCALE HBWITDS_FS_XL_2G
/* Number of samples averaged for the offset correction */
#define HBWITDS_OFFSET_SAMPLES 128U
/* Number of samples averaged for each self-test measurement */
#define HBWITDS_ST_SAMPLES 5U
/* Maximum time to wait for new acceleration data [ms] */
#define HBWITDS_DATA_READY_TIMEOUT_MS 1000U

/* Wake-up configuration (WAKE_UP_THS, WAKE_UP_DUR):
 * Threshold weight 0: 1 LSB = FS / 2^6 = 31.25 mg at +-2 g; 1: 1 LSB = FS / 2^8.
 * The threshold is applied to the absolute value of the slope-filtered data.
 * Threshold 16	 = 16 * 31.25 mg = 500 mg. Duration 1 = 1 ODR period = 37.5 us at 26.667 kHz. */
#define HBWITDS_EXAMPLE_WAKEUP_THRESHOLD_WEIGHT 0U
#define HBWITDS_EXAMPLE_WAKEUP_THRESHOLD 16U
#define HBWITDS_EXAMPLE_WAKEUP_DURATION 1U
/* Time to wait after starting the accelerometer before the wake-up interrupt is routed to the pin [ms].
 * The first slope-filter output (current sample minus the non-existent previous one) can exceed the
 * threshold, so the first events are discarded (AN5444, wake-up interrupt). */
#define HBWITDS_EXAMPLE_WAKEUP_SETTLE_MS 2U

/* Filter configuration: LPF2 enabled (CTRL1_XL), low-pass path with ODR/4 bandwidth (CTRL8_XL) */
#define HBWITDS_EXAMPLE_LPF2_ENABLE 0x02U
#define HBWITDS_EXAMPLE_LOW_PASS_PATH 0x00U

/* FIFO timestamps: 1U batches timestamps together with the acceleration data, 0U disables them. */
#define HBWITDS_EXAMPLE_USE_TIMESTAMP 1U

/* Timestamp decimation (DEC_TS_BATCH in FIFO_CTRL4):
 * 0x01: one timestamp with every acceleration sample
 * 0x02: one timestamp with every 8th sample
 * 0x03: one timestamp with every 32nd sample
 * Every timestamp adds one 7-byte word to the FIFO. 0x01 doubles the FIFO data rate. With this
 * setup the FIFO then overran, so use 0x02 or 0x03. */
#define HBWITDS_EXAMPLE_TS_DECIMATION 0x03U

/* FIFO batch rate (BDR_XL in FIFO_CTRL3) and FIFO mode (FIFO_CTRL4) */
#define HBWITDS_EXAMPLE_FIFO_BDR_26667_HZ 0x0AU
#define HBWITDS_EXAMPLE_FIFO_MODE_CONTINUOUS 0x06U

/* FIFO tags (TAG_SENSOR[4:0]) */
#define HBWITDS_FIFO_TAG_ACCEL 0x02U
#define HBWITDS_FIFO_TAG_TIMESTAMP 0x04U

/* Buffer sizes in samples / timestamps */
#define HBWITDS_FIFO_BUFFER_CAPACITY 512U
#define HBWITDS_TIMESTAMP_BUFFER_CAPACITY 64U

/* Sensor interface configuration */
static WE_sensorInterface_t itds;

/* DMA transfer buffers for FIFO burst reads.
 * Size: MAX_FIFO_BYTES data bytes + 1 command/dummy byte at index 0. */
static uint8_t spi_tx_buffer[HBWITDS_MAX_FIFO_BYTES + 1];
static uint8_t spi_rx_buffer[HBWITDS_MAX_FIFO_BYTES + 1];

/* ITDS sensor operating mode */
typedef enum
{
    HBWITDS_POLLING = 0,
    HBWITDS_FIFO,
    HBWITDS_SELFTEST,
    HBWITDS_WAKEUP
} HBWITDS_Example_t;

static HBWITDS_Example_t itdsExample;

/* Acceleration raw values */
typedef struct
{
    int16_t x;
    int16_t y;
    int16_t z;
} HBWITDS_AccelSample_t;

/* Recent raw acceleration samples, available for debugger inspection. */
static volatile HBWITDS_AccelSample_t fifoSamples[HBWITDS_FIFO_BUFFER_CAPACITY];
static volatile uint16_t fifoWriteIndex = 0U;
static volatile uint16_t fifoSampleCount = 0U;
static volatile uint32_t fifoOverwriteCount = 0U;

#if HBWITDS_EXAMPLE_USE_TIMESTAMP
/* Timestamp with the number of acceleration samples received before it. */
typedef struct
{
    uint32_t ticks;       /* raw FIFO timestamp, 12.5 us per tick */
    uint32_t sampleIndex; /* total samples received before this timestamp */
} HBWITDS_TimestampEntry_t;

/* Recent raw FIFO timestamps, available for debugger inspection. */
static volatile HBWITDS_TimestampEntry_t fifoTimestamps[HBWITDS_TIMESTAMP_BUFFER_CAPACITY];
static volatile uint16_t fifoTimestampWriteIndex = 0U;
static volatile uint16_t fifoTimestampCount = 0U;
static volatile uint32_t fifoTimestampOverwriteCount = 0U;
/* Running sample counter used to correlate samples with timestamps. */
static volatile uint32_t fifoSampleTotal = 0U;
#endif /* HBWITDS_EXAMPLE_USE_TIMESTAMP */

/* Is set to true when a wake-up interrupt occurs */
static volatile bool wakeUp = false;

/* Sensor initialization function */
static bool WE_itdsInit(void);

/* Operating mode specific functions */
static int8_t HBWITDS_fifoInit(WE_sensorInterface_t* sensorInterface);
static int8_t HBWITDS_pollingInit(WE_sensorInterface_t* sensorInterface);
static int8_t HBWITDS_measureFloat(void);
static int8_t HBWITDS_readFifo(void);
static int8_t HBWITDS_wakeUpInit(WE_sensorInterface_t* sensorInterface);
static int8_t HBWITDS_checkWakeUp(void);

/* Offset correction and self-test */
static int8_t HBWITDS_runOffsetCorrection(WE_sensorInterface_t* sensorInterface, uint8_t fs, int8_t zOrientation, int8_t offsets[3]);
static int8_t HBWITDS_selfTest(WE_sensorInterface_t* sensorInterface);
static int8_t HBWITDS_measureSelfTest(WE_sensorInterface_t* sensorInterface, float off[3], float on[3]);
static int8_t HBWITDS_getAverageAccelerationMg(WE_sensorInterface_t* sensorInterface, uint8_t fs, uint16_t numSamples, float averageMg[3]);

/**
 * @brief Example initialization.
 * Call this function after HAL initialization.
 */
void WE_itdsSpiExampleInit(void)
{
    char bufferMajor[4];
    char bufferMinor[4];
    sprintf(bufferMajor, "%d", WE_SENSOR_SDK_MAJOR_VERSION);
    sprintf(bufferMinor, "%d", WE_SENSOR_SDK_MINOR_VERSION);
    debugPrint("Wuerth Elektronik eiSos Sensors SDK version ");
    debugPrint(bufferMajor);
    debugPrint(".");
    debugPrintln(bufferMinor);

    /* init itds */
    if (true != WE_itdsInit())
    {
        debugPrintln("**** itds_Init() error. STOP ****");
        WE_Delay(5);
        while (1)
            ;
    }

    /* LED on */
    HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_SET);
    WE_Delay(5);
}

/**
 * @brief Example main loop code.
 * Call this function in main loop (infinite loop).
 * Performs either a raw acceleration measurement or a FIFO read,
 * depending on the configured sensor mode.
 */
void WE_itdsSpiExampleLoop(void)
{
    switch (itdsExample)
    {
        /* Basic data acquisition using direct register reads (polling). */
        case HBWITDS_POLLING:
            if (HBWITDS_measureFloat() != WE_SUCCESS)
            {
                debugPrintln("**** HBWITDS measurement failed. STOP ****");

                while (1)
                {
                    /* Stop here after a measurement failure. */
                }
            }

            /* Delay of 1 second between successive measurements. */
            WE_Delay(1000);
            break;

        /* High-rate FIFO acquisition using SPI DMA transfers. */
        case HBWITDS_FIFO:
            if (HBWITDS_readFifo() != WE_SUCCESS)
            {
                debugPrintln("**** HBWITDS FIFO read failed. STOP ****");

                while (1)
                {
                    /* Stop here after a FIFO read failure. */
                }
            }

            break;

        /* Runs the built-in accelerometer self-test procedure once during initialization. */
        case HBWITDS_SELFTEST:

            break;

        /* Wake-up detection: shake or tilt the sensor quickly enough that the
		 * absolute slope-filtered acceleration on any axis exceeds the current
		 * threshold (~500 mg at +-2 g) for the configured duration; the sensor
		 * then asserts the wake-up interrupt. A stationary tilt won't trigger it. */
        case HBWITDS_WAKEUP:
            if (HBWITDS_checkWakeUp() != WE_SUCCESS)
            {
                debugPrintln("**** HBWITDS wake-up read failed. STOP ****");

                while (1)
                {
                    /* Stop here after a wake-up source read failure. */
                }
            }

            break;

        default:
            break;
    }
}

/**
 * @brief Initializes the sensor for this example application.
 */
static bool WE_itdsInit(void)
{
    uint8_t deviceID = 0;

    /* Select the operating example here */
    itdsExample = HBWITDS_POLLING;

    /* Initialize sensor interface */
    if (WE_SUCCESS != HBWITDS_getDefaultInterface(&itds))
    {
        debugPrintln("**** HBWITDS default interface failed ****");
        return false;
    }

    itds.interfaceType = WE_spi;
    itds.options.spi.chipSelectPort = SPI1_CS0_GPIO_Port;
    itds.options.spi.chipSelectPin = SPI1_CS0_Pin;
    itds.options.spi.duplexMode = 1;
    itds.options.spi.burstMode = 1;
    itds.options.spi.dma = 1;
    itds.handle = &hspi1;
    itds.options.readTimeout = 1000;
    itds.options.writeTimeout = 1000;

    /* Reset the sensor and check the device ID */
    if (WE_SUCCESS != HBWITDS_reset(&itds))
    {
        debugPrintln("**** HBWITDS reset failed ****");
        return false;
    }

    if (WE_SUCCESS != HBWITDS_getDeviceID(&itds, &deviceID))
    {
        debugPrintln("**** HBWITDS device ID read failed ****");
        return false;
    }

    if (deviceID != HBWITDS_ID)
    {
        debugPrintln("**** HBWITDS unexpected device ID ****");
        return false;
    }

    debugPrintln("**** HBWITDS device ID OK ****");

    switch (itdsExample)
    {
        case HBWITDS_POLLING:
            if (WE_SUCCESS != HBWITDS_pollingInit(&itds))
            {
                return false;
            }
            break;

        case HBWITDS_FIFO:
            if (WE_SUCCESS != HBWITDS_fifoInit(&itds))
            {
                return false;
            }
            break;

        case HBWITDS_SELFTEST:
            if (WE_SUCCESS != HBWITDS_selfTest(&itds))
            {
                return false;
            }
            break;

        case HBWITDS_WAKEUP:
            if (WE_SUCCESS != HBWITDS_wakeUpInit(&itds))
            {
                return false;
            }
            break;

        default:
            return false;
    }

    return true;
}

/**
 * @brief Reads and prints one set of acceleration values in mg.
 * Polls the data-ready status, then reads and converts X, Y and Z.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
static int8_t HBWITDS_measureFloat(void)
{
    const uint32_t startTick = HAL_GetTick();

    uint8_t dataReady = 0U;
    int16_t rawAcceleration[3];
    float accelerationX;
    float accelerationY;
    float accelerationZ;
    char valueString[64];
    int written;

    /* Wait for acceleration data to become available. */
    while (dataReady == 0U)
    {
        if (HBWITDS_getAccelDataReady(&itds, &dataReady) != WE_SUCCESS)
        {
            debugPrintln("**** HBWITDS data-ready read failed ****");
            return WE_FAIL;
        }

        if (dataReady != 0U)
        {
            break;
        }

        if ((HAL_GetTick() - startTick) >= HBWITDS_DATA_READY_TIMEOUT_MS)
        {
            debugPrintln("**** HBWITDS data-ready timeout ****");
            return WE_FAIL;
        }

        WE_Delay(1);
    }

    /* Read raw X, Y and Z acceleration. */
    if (HBWITDS_getRawAcceleration(&itds, rawAcceleration) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS acceleration read failed ****");
        return WE_FAIL;
    }

    /* Convert raw values to mg using the configured full scale. */
    accelerationX = HBWITDS_convertAccelerationToMg(HBWITDS_EXAMPLE_FULL_SCALE, rawAcceleration[0]);
    accelerationY = HBWITDS_convertAccelerationToMg(HBWITDS_EXAMPLE_FULL_SCALE, rawAcceleration[1]);
    accelerationZ = HBWITDS_convertAccelerationToMg(HBWITDS_EXAMPLE_FULL_SCALE, rawAcceleration[2]);

    /* Format and print the acceleration values. */
    written = snprintf(valueString, sizeof(valueString), "X=%.2f, Y=%.2f, Z=%.2f mg", (double)accelerationX, (double)accelerationY, (double)accelerationZ);

    if ((written < 0) || ((size_t)written >= sizeof(valueString)))
    {
        debugPrintln("**** HBWITDS output formatting failed ****");
        return WE_FAIL;
    }

    debugPrintln(valueString);

    return WE_SUCCESS;
}

/**
 * @brief Reads FIFO acceleration data and timestamps into circular buffers.
 * Uses the driver FIFO-DMA function. New samples overwrite the oldest
 * samples when a circular buffer is full.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
static int8_t HBWITDS_readFifo(void)
{
    uint16_t bytesRead = 0U;

    if (HBWITDS_readFifoLoop_DMA(&itds, spi_tx_buffer, spi_rx_buffer, &bytesRead) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS FIFO overrun or SPI/DMA error ****");
        return WE_FAIL;
    }

    /* No data was read during this call. */
    if (bytesRead == 0U)
    {
        return WE_SUCCESS;
    }

    /* Check that the payload fits the buffer and contains complete words. */
    if ((bytesRead > (sizeof(spi_rx_buffer) - 1U)) || ((bytesRead % HBWITDS_FIFO_WORD_SIZE) != 0U))
    {
        debugPrintln("**** HBWITDS invalid FIFO data length ****");
        return WE_FAIL;
    }

    for (uint16_t i = 0U; i < bytesRead; i += HBWITDS_FIFO_WORD_SIZE)
    {
        /* RX byte 0 is the SPI command/dummy byte. */
        uint16_t base = 1U + i;
        uint8_t tagByte = spi_rx_buffer[base];

        /* TAG_SENSOR[4:0] identifies the content of the FIFO word. */
        switch (tagByte >> 3)
        {

#if HBWITDS_EXAMPLE_USE_TIMESTAMP
            case HBWITDS_FIFO_TAG_TIMESTAMP:
            {
                uint16_t index = fifoTimestampWriteIndex;

                /* Timestamp: four bytes, least significant byte first. */
                uint32_t timestamp = (uint32_t)spi_rx_buffer[base + 1U] | ((uint32_t)spi_rx_buffer[base + 2U] << 8) | ((uint32_t)spi_rx_buffer[base + 3U] << 16) | ((uint32_t)spi_rx_buffer[base + 4U] << 24);

                /* Store the raw ticks and the number of samples received before this timestamp. */
                fifoTimestamps[index].ticks = timestamp;
                fifoTimestamps[index].sampleIndex = fifoSampleTotal;

                if (fifoTimestampCount < HBWITDS_TIMESTAMP_BUFFER_CAPACITY)
                {
                    fifoTimestampCount++;
                }
                else
                {
                    fifoTimestampOverwriteCount++;
                }

                index++;

                if (index >= HBWITDS_TIMESTAMP_BUFFER_CAPACITY)
                {
                    index = 0U;
                }

                fifoTimestampWriteIndex = index;
                break;
            }
#endif /* HBWITDS_EXAMPLE_USE_TIMESTAMP */

            case HBWITDS_FIFO_TAG_ACCEL:
            {
                uint16_t index = fifoWriteIndex;

                /* FIFO word: TAG, X_L, X_H, Y_L, Y_H, Z_L, Z_H. */
                uint16_t rawX = (uint16_t)spi_rx_buffer[base + 1U] | ((uint16_t)spi_rx_buffer[base + 2U] << 8);
                uint16_t rawY = (uint16_t)spi_rx_buffer[base + 3U] | ((uint16_t)spi_rx_buffer[base + 4U] << 8);
                uint16_t rawZ = (uint16_t)spi_rx_buffer[base + 5U] | ((uint16_t)spi_rx_buffer[base + 6U] << 8);

                /* Convert the 16-bit two's-complement values to signed values. */
                fifoSamples[index].x = (int16_t)((int32_t)(rawX ^ 0x8000U) - 32768);
                fifoSamples[index].y = (int16_t)((int32_t)(rawY ^ 0x8000U) - 32768);
                fifoSamples[index].z = (int16_t)((int32_t)(rawZ ^ 0x8000U) - 32768);

                if (fifoSampleCount < HBWITDS_FIFO_BUFFER_CAPACITY)
                {
                    fifoSampleCount++;
                }
                else
                {
                    fifoOverwriteCount++;
                }

                index++;

                if (index >= HBWITDS_FIFO_BUFFER_CAPACITY)
                {
                    index = 0U;
                }

                fifoWriteIndex = index;

#if HBWITDS_EXAMPLE_USE_TIMESTAMP
                /* Count every received sample so timestamps can be matched to samples. */
                fifoSampleTotal++;
#endif
                break;
            }

            default:
                debugPrintln("**** HBWITDS unexpected FIFO tag ****");
                return WE_FAIL;
        }
    }

    return WE_SUCCESS;
}

/**
 * @brief Configures the accelerometer FIFO in continuous mode.
 * Call after the sensor has completed power-up and reset.
 * Batches three-axis acceleration at 26.667 kHz and, if enabled, decimated timestamps.
 * @param[in] sensorInterface Pointer to sensor interface.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
static int8_t HBWITDS_fifoInit(WE_sensorInterface_t* sensorInterface)
{
    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    debugPrintln("**** HBWITDS FIFO example ****");

    /* Select all three axes while the accelerometer is in power-down. */
    if (HBWITDS_setAxisMode(sensorInterface, HBWITDS_AXIS_XYZ) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS FIFO axis configuration failed ****");
        return WE_FAIL;
    }

    /* Enable block data update. */
    if (HBWITDS_setBlockDataUpdate(sensorInterface, HBWITDS_ENABLE) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS FIFO BDU configuration failed ****");
        return WE_FAIL;
    }

    /* Select the same full scale used for conversion in the example. */
    if (HBWITDS_setFullScale(sensorInterface, HBWITDS_EXAMPLE_FULL_SCALE) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS FIFO full-scale configuration failed ****");
        return WE_FAIL;
    }

    /* Enable LPF2, select the low-pass path and ODR/4 bandwidth. */
    if (HBWITDS_setFilterPath(sensorInterface, HBWITDS_EXAMPLE_LPF2_ENABLE, HBWITDS_EXAMPLE_LOW_PASS_PATH) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS FIFO filter configuration failed ****");
        return WE_FAIL;
    }

#if HBWITDS_EXAMPLE_USE_TIMESTAMP
    /* Enable the timestamp counter. */
    if (HBWITDS_setTimestampEnable(sensorInterface, HBWITDS_ENABLE) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS timestamp enable failed ****");
        return WE_FAIL;
    }

    /* Batch timestamps in the FIFO, decimated as selected by HBWITDS_EXAMPLE_TS_DECIMATION. */
    if (HBWITDS_setFifoTimestampBatching(sensorInterface, HBWITDS_EXAMPLE_TS_DECIMATION) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS timestamp batching failed ****");
        return WE_FAIL;
    }
#else
    /* Disable the timestamp counter. */
    if (HBWITDS_setTimestampEnable(sensorInterface, HBWITDS_DISABLE) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS timestamp configuration failed ****");
        return WE_FAIL;
    }
#endif

    /* Do not limit FIFO depth using the watermark. */
    if (HBWITDS_setFifoStopOnWatermark(sensorInterface, HBWITDS_DISABLE) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS FIFO watermark configuration failed ****");
        return WE_FAIL;
    }

    /* Start the accelerometer at 26.667 kHz. */
    if (HBWITDS_setDataRate(sensorInterface, HBWITDS_XL_ODR_26667_HZ) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS FIFO data-rate configuration failed ****");
        return WE_FAIL;
    }

    /* The selected LPF2 setting settles within 12 samples (about 0.45 ms at 26.667 kHz).
     * Wait 2 ms before enabling FIFO batching. */
    WE_Delay(2);

    /* Batch accelerometer data at 26.667 kHz. */
    if (HBWITDS_setFifoBatchDataRate(sensorInterface, HBWITDS_EXAMPLE_FIFO_BDR_26667_HZ) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS FIFO batch-rate configuration failed ****");
        return WE_FAIL;
    }

    /* Start FIFO continuous mode. */
    if (HBWITDS_setFifoMode(sensorInterface, HBWITDS_EXAMPLE_FIFO_MODE_CONTINUOUS) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS FIFO mode configuration failed ****");
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Configures the accelerometer for polled (data-ready) measurements.
 *
 * Call after the sensor has completed power-up and reset.
 * Uses three-axis mode, the example full scale, LPF2 and a 26.667 kHz ODR.
 *
 * @param[in] sensorInterface Pointer to sensor interface.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
static int8_t HBWITDS_pollingInit(WE_sensorInterface_t* sensorInterface)
{

    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    debugPrintln("**** HBWITDS polling example ****");

    /* Select all three axes while the sensor is in power-down. */
    if (HBWITDS_setAxisMode(sensorInterface, HBWITDS_AXIS_XYZ) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS axis configuration failed ****");
        return WE_FAIL;
    }

    /* Enable block data update. */
    if (HBWITDS_setBlockDataUpdate(sensorInterface, HBWITDS_ENABLE) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS BDU configuration failed ****");
        return WE_FAIL;
    }

    /* Select the full scale used for conversion in the example. */
    if (HBWITDS_setFullScale(sensorInterface, HBWITDS_EXAMPLE_FULL_SCALE) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS full-scale configuration failed ****");
        return WE_FAIL;
    }

    /* Enable LPF2, select the low-pass path and ODR/4 bandwidth. */
    if (HBWITDS_setFilterPath(sensorInterface, HBWITDS_EXAMPLE_LPF2_ENABLE, HBWITDS_EXAMPLE_LOW_PASS_PATH) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS filter configuration failed ****");
        return WE_FAIL;
    }

    /* Start the accelerometer at 26.667 kHz. */
    if (HBWITDS_setDataRate(sensorInterface, HBWITDS_XL_ODR_26667_HZ) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS data-rate configuration failed ****");
        return WE_FAIL;
    }

    /* The selected LPF2 setting settles within 12 samples (about 0.45 ms at 26.667 kHz).
     * Wait for a value more than 0.45ms = 10 ms*/
    WE_Delay(10);

    /* Optional offset correction: un-comment below if required.
     * Keep the sensor stationary and level; confirm the Z-axis sign.
     * Validate the correction before relying on the result. */
    /*
    int8_t offsets[3] = {0, 0, 0};

    if (HBWITDS_runOffsetCorrection(sensorInterface, HBWITDS_EXAMPLE_FULL_SCALE, +1, offsets) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS offset correction failed ****");
        return WE_FAIL;
    }
    */

    debugPrintln("**** HBWITDS polling mode initialized ****");

    return WE_SUCCESS;
}

/**
 * @brief Measures the sensor level and stationary, and applies the user offsets that correct it.
 * The user offsets are only applied on the low-pass filter path, which this example uses.
 * Fails if an offset is outside the supported range of -127 ... 127 LSB.
 * @param[in]  sensorInterface Pointer to sensor interface.
 * @param[in]  fs Configured full scale (hbwitds_fs_xl_t).
 * @param[in]  zOrientation +1 if Z points up; -1 if Z points down.
 * @param[out] offsets Calculated X, Y, Z offsets.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
static int8_t HBWITDS_runOffsetCorrection(WE_sensorInterface_t* sensorInterface, uint8_t fs, int8_t zOrientation, int8_t offsets[3])
{
    float measuredMg[3];
    float discard[3];

    if ((sensorInterface == NULL) || (offsets == NULL) || ((zOrientation != 1) && (zOrientation != -1)))
    {
        return WE_FAIL;
    }

    /* Measure without any previous correction */
    if (HBWITDS_setOffsetCorrection(sensorInterface, 0U) != WE_SUCCESS)
    {
        return WE_FAIL;
    }

    if (HBWITDS_getAverageAccelerationMg(sensorInterface, fs, 1U, discard) != WE_SUCCESS)
    {
        return WE_FAIL;
    }

    if (HBWITDS_getAverageAccelerationMg(sensorInterface, fs, HBWITDS_OFFSET_SAMPLES, measuredMg) != WE_SUCCESS)
    {
        return WE_FAIL;
    }

    /* Expected: X = 0, Y = 0, Z = +-1000 mg. 2^-10 g/LSB = 1000/1024 mg/LSB. */
    const float expectedMg[3] = {0.0f, 0.0f, 1000.0f * (float)zOrientation};
    const float offsetWeightMg = 1000.0f / 1024.0f;

    for (uint8_t axis = 0U; axis < 3U; axis++)
    {
        long code = lroundf((measuredMg[axis] - expectedMg[axis]) / offsetWeightMg);

        /* Do not silently clip an offset that the register cannot hold. */
        if ((code < -127L) || (code > 127L))
        {
            debugPrintln("**** HBWITDS offset out of range ****");
            return WE_FAIL;
        }

        offsets[axis] = (int8_t)code;
    }

    if (HBWITDS_setOffsetWeight(sensorInterface, 0U) != WE_SUCCESS)
    {
        return WE_FAIL;
    }

    if (HBWITDS_setUserOffsets(sensorInterface, offsets) != WE_SUCCESS)
    {
        return WE_FAIL;
    }

    return HBWITDS_setOffsetCorrection(sensorInterface, 1U);
}

/**
 * @brief Runs the accelerometer self-test (sensor must be stationary).
 * Call after the sensor has been reset. The self-test is always switched off and
 * the accelerometer is powered down on return, also if a measurement failed.
 * @param[in] sensorInterface Pointer to sensor interface.
 * @retval WE_SUCCESS if all axes are within 800..3200 mg; otherwise WE_FAIL.
 */
static int8_t HBWITDS_selfTest(WE_sensorInterface_t* sensorInterface)
{
    float off[3];
    float on[3];
    int8_t result;

    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    debugPrintln("**** HBWITDS Self Test example ****");

    result = HBWITDS_measureSelfTest(sensorInterface, off, on);

    /* Switch the self-test off and power down in every case. */
    if (HBWITDS_setSelfTest(sensorInterface, 0U) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS self-test disable failed ****");
        result = WE_FAIL;
    }

    if (HBWITDS_setDataRate(sensorInterface, HBWITDS_XL_ODR_POWER_DOWN) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS power-down failed ****");
        result = WE_FAIL;
    }

    if (result != WE_SUCCESS)
    {
        return WE_FAIL;
    }

    /* Check each axis and print the result */
    bool xPass = (HBWITDS_checkSelfTestValue(off[0], on[0]) == WE_SUCCESS);
    bool yPass = (HBWITDS_checkSelfTestValue(off[1], on[1]) == WE_SUCCESS);
    bool zPass = (HBWITDS_checkSelfTestValue(off[2], on[2]) == WE_SUCCESS);

    debugPrintln("**** HBWITDS self-test results ****");
    debugPrint("X: ");
    debugPrintln(xPass ? "PASS" : "FAIL");
    debugPrint("Y: ");
    debugPrintln(yPass ? "PASS" : "FAIL");
    debugPrint("Z: ");
    debugPrintln(zPass ? "PASS" : "FAIL");

    return (xPass && yPass && zPass) ? WE_SUCCESS : WE_FAIL;
}

/**
 * @brief Measures the mean acceleration with the self-test off and on.
 * Follows the self-test procedure of AN5444: BDU = 1, FS = +-4 g, ODR = 26.667 kHz,
 * 100 ms settling, the first sample discarded, then HBWITDS_ST_SAMPLES samples averaged.
 * The self-test stays enabled on return; the caller has to switch it off.
 * @param[in]  sensorInterface Pointer to sensor interface.
 * @param[out] off Mean X, Y, Z in mg with the self-test off.
 * @param[out] on Mean X, Y, Z in mg with the self-test on.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
static int8_t HBWITDS_measureSelfTest(WE_sensorInterface_t* sensorInterface, float off[3], float on[3])
{
    float discard[3];

    /* Configure: BDU, +-4 g, 26.667 kHz. The sensor was reset by the initialization. */
    if (HBWITDS_setBlockDataUpdate(sensorInterface, HBWITDS_ENABLE) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS self-test BDU configuration failed ****");
        return WE_FAIL;
    }

    /* The self-test is to be done with a full scale of +-4 g. */
    if (HBWITDS_setFullScale(sensorInterface, HBWITDS_FS_XL_4G) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS self-test full-scale configuration failed ****");
        return WE_FAIL;
    }

    if (HBWITDS_setDataRate(sensorInterface, HBWITDS_XL_ODR_26667_HZ) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS self-test data-rate configuration failed ****");
        return WE_FAIL;
    }

    /* Baseline with the self-test off (first sample discarded) */
    WE_Delay(100);

    if (HBWITDS_getAverageAccelerationMg(sensorInterface, HBWITDS_FS_XL_4G, 1U, discard) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS self-test measurement failed ****");
        return WE_FAIL;
    }

    if (HBWITDS_getAverageAccelerationMg(sensorInterface, HBWITDS_FS_XL_4G, HBWITDS_ST_SAMPLES, off) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS self-test measurement failed ****");
        return WE_FAIL;
    }

    /* Measurement with the self-test on (positive sign) */
    if (HBWITDS_setSelfTest(sensorInterface, 1U) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS self-test enable failed ****");
        return WE_FAIL;
    }

    WE_Delay(100);

    if (HBWITDS_getAverageAccelerationMg(sensorInterface, HBWITDS_FS_XL_4G, 1U, discard) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS self-test measurement failed ****");
        return WE_FAIL;
    }

    if (HBWITDS_getAverageAccelerationMg(sensorInterface, HBWITDS_FS_XL_4G, HBWITDS_ST_SAMPLES, on) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS self-test measurement failed ****");
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Averages accelerometer samples and returns them in mg.
 * @param[in]  sensorInterface Pointer to sensor interface.
 * @param[in]  fs Full scale the sensor is configured for (hbwitds_fs_xl_t).
 * @param[in]  numSamples 1 ... HBWITDS_AVG_MAX_SAMPLES.
 * @param[out] averageMg Mean X, Y, Z in mg.
 * @retval WE_SUCCESS on success; WE_FAIL on invalid argument, SPI error or data-ready timeout.
 */
static int8_t HBWITDS_getAverageAccelerationMg(WE_sensorInterface_t* sensorInterface, uint8_t fs, uint16_t numSamples, float averageMg[3])
{
    int32_t sum[3] = {0, 0, 0};
    int16_t raw[3];

    if ((sensorInterface == NULL) || (averageMg == NULL) || (numSamples == 0U) || (numSamples > HBWITDS_AVG_MAX_SAMPLES))
    {
        return WE_FAIL;
    }

    /* mg per LSB for this full scale (0.0 if fs is invalid) */
    const float mgPerLsb = HBWITDS_convertAccelerationToMg(fs, 1);

    if (mgPerLsb <= 0.0f)
    {
        return WE_FAIL;
    }

    for (uint16_t n = 0U; n < numSamples; n++)
    {
        uint8_t dataReady = 0U;
        const uint32_t startTick = HAL_GetTick();

        /* Wait until a new sample is available */
        while (dataReady == 0U)
        {
            if (HBWITDS_getAccelDataReady(sensorInterface, &dataReady) != WE_SUCCESS)
            {
                return WE_FAIL;
            }

            if (dataReady != 0U)
            {
                break;
            }

            /* Data-ready timeout */
            if ((HAL_GetTick() - startTick) >= HBWITDS_DATA_READY_TIMEOUT_MS)
            {
                return WE_FAIL;
            }

            WE_Delay(1);
        }

        if (HBWITDS_getRawAcceleration(sensorInterface, raw) != WE_SUCCESS)
        {
            return WE_FAIL;
        }

        sum[0] += raw[0];
        sum[1] += raw[1];
        sum[2] += raw[2];
    }

    for (uint8_t axis = 0U; axis < 3U; axis++)
    {
        averageMg[axis] = ((float)sum[axis] / (float)numSamples) * mgPerLsb;
    }

    return WE_SUCCESS;
}

/**
 * @brief Configures the accelerometer for wake-up detection.
 * Call after the sensor has completed power-up and reset.
 * Uses the slope filter, a latched interrupt and the INT_0 pin (active high, push-pull).
 * INT_1 has to be connected to the MCU pin ITDS_INT0 (rising edge interrupt).
 * @param[in] sensorInterface Pointer to sensor interface.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
static int8_t HBWITDS_wakeUpInit(WE_sensorInterface_t* sensorInterface)
{
    hbwitds_wake_up_src_t discardedSource;

    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    debugPrintln("**** HBWITDS Wake-up example ****");
    debugPrintln("Note that for this example to work, the following pin/interrupt configuration is required:");
    debugPrintln("* INT_1 to PB0 (ITDS_INT1), rising edge only");

    /* Select all three axes while the sensor is in power-down. */
    if (HBWITDS_setAxisMode(sensorInterface, HBWITDS_AXIS_XYZ) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS axis configuration failed ****");
        return WE_FAIL;
    }

    /* Select the full scale. The wake-up threshold is a fraction of the full scale. */
    if (HBWITDS_setFullScale(sensorInterface, HBWITDS_EXAMPLE_FULL_SCALE) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS full-scale configuration failed ****");
        return WE_FAIL;
    }

    /* Use the slope filter for the wake-up function. */
    if (HBWITDS_setWakeUpFilter(sensorInterface, 0U) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS wake-up filter configuration failed ****");
        return WE_FAIL;
    }

    /* Set the weight of the wake-up threshold. */
    if (HBWITDS_setWakeUpThresholdWeight(sensorInterface, HBWITDS_EXAMPLE_WAKEUP_THRESHOLD_WEIGHT) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS wake-up threshold weight configuration failed ****");
        return WE_FAIL;
    }

    /* Set the wake-up threshold. */
    if (HBWITDS_setWakeUpThreshold(sensorInterface, HBWITDS_EXAMPLE_WAKEUP_THRESHOLD) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS wake-up threshold configuration failed ****");
        return WE_FAIL;
    }

    /* Set the minimum duration of a wake-up event. */
    if (HBWITDS_setWakeUpDuration(sensorInterface, HBWITDS_EXAMPLE_WAKEUP_DURATION) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS wake-up duration configuration failed ****");
        return WE_FAIL;
    }

    /* Latched mode: the interrupt stays active until WAKE_UP_SRC is read. */
    if (HBWITDS_setLatchedInterrupt(sensorInterface, HBWITDS_ENABLE) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS latched interrupt configuration failed ****");
        return WE_FAIL;
    }

    /* Interrupts are active high and push-pull. */
    if (HBWITDS_setInterruptPinConfig(sensorInterface, 0U, 0U) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS interrupt pin configuration failed ****");
        return WE_FAIL;
    }

    /* Enable the wake-up interrupt logic. */
    if (HBWITDS_setInterruptsEnable(sensorInterface, HBWITDS_ENABLE) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS interrupt enable failed ****");
        return WE_FAIL;
    }

    /* Start the accelerometer at 26.667 kHz. */
    if (HBWITDS_setDataRate(sensorInterface, HBWITDS_XL_ODR_26667_HZ) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS data-rate configuration failed ****");
        return WE_FAIL;
    }

    /* Wait for more than one sample, then clear the events caused by the start-up. */
    WE_Delay(HBWITDS_EXAMPLE_WAKEUP_SETTLE_MS);

    if (HBWITDS_getWakeUpSource(sensorInterface, &discardedSource) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS wake-up source read failed ****");
        return WE_FAIL;
    }

    wakeUp = false;

    /* Route the wake-up event to INT_1. */
    if (HBWITDS_routeWakeUpToInt1(sensorInterface, HBWITDS_ENABLE) != WE_SUCCESS)
    {
        debugPrintln("**** HBWITDS wake-up routing failed ****");
        return WE_FAIL;
    }

    debugPrintln("**** HBWITDS wake-up mode initialized ****");

    return WE_SUCCESS;
}

/**
 * @brief Checks for a wake-up event and prints the axes that exceeded the threshold.
 * The wake-up interrupt sets a flag. The source register is read only after the interrupt,
 * because reading it in latched mode resets the embedded function and releases the INT_0 pin.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
static int8_t HBWITDS_checkWakeUp(void)
{
    hbwitds_wake_up_src_t source;

    if (!wakeUp)
    {
        return WE_SUCCESS;
    }

    wakeUp = false;

    if (HBWITDS_getWakeUpSource(&itds, &source) != WE_SUCCESS)
    {
        return WE_FAIL;
    }

    /* Check if a wake-up event has occurred (at least one axis exceeded the threshold). */
    if (source.wuIa != 0U)
    {
        debugPrint("Wake-up event in direction ");

        if (source.xWu != 0U)
        {
            debugPrint("x");
        }

        if (source.yWu != 0U)
        {
            debugPrint("y");
        }

        if (source.zWu != 0U)
        {
            debugPrint("z");
        }

        debugPrintln("");
    }

    return WE_SUCCESS;
}

#if defined(STM32L432xx)
void HAL_GPIO_EXTI_Rising_Callback(uint16_t GPIO_Pin);
void HAL_GPIO_EXTI_Falling_Callback(uint16_t GPIO_Pin);

/* The L4 HAL has a single EXTI callback. Split it into a rising and a falling edge callback. */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (HAL_GPIO_ReadPin(ITDS_INT1_GPIO_Port, GPIO_Pin) == GPIO_PIN_SET)
    {
        HAL_GPIO_EXTI_Rising_Callback(GPIO_Pin);
    }
    else
    {
        HAL_GPIO_EXTI_Falling_Callback(GPIO_Pin);
    }
}
#endif

void HAL_GPIO_EXTI_Rising_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == ITDS_INT1_Pin)
    {
        /* Wake-up interrupt - toggle LED */
        HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);

        /* Trigger event handling in the main loop. */
        wakeUp = true;
    }
}

void HAL_GPIO_EXTI_Falling_Callback(uint16_t GPIO_Pin) { UNUSED(GPIO_Pin); }
