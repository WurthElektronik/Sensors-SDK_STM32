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
 * @brief Driver file for the WSEN-ITDS-2533030301601 sensor.
 */

#include "WSEN_ITDS_2533030301601.h"
#include <math.h>
#include <platform.h>
#include <string.h>

/**
 * @brief Default sensor interface configuration.
 */
static WE_sensorInterface_t itdsDefaultSensorInterface = {
    .sensorType = WE_HBWITDS, .interfaceType = WE_spi, .options = {.i2c = {.address = 0, .burstMode = 0, .protocol = 0, .useRegAddrMsbForMultiBytesRead = 0, .reserved = 0}, .spi = {.chipSelectPort = 0, .chipSelectPin = 0, .burstMode = 0, .duplexMode = 1, .dma = 1, .reserved = 0, .sensorSpecificSettings = NULL}, .readTimeout = 1000, .writeTimeout = 1000}, .handle = 0};

/**
 * @brief Read data from sensor.
 * @param[in] sensorInterface Pointer to sensor interface
 * @param[in] regAdr Address of register to read from
 * @param[in] numBytesToRead Number of bytes to be read
 * @param[out] data Target buffer
 * @return Error Code
 */
static inline int8_t ITDS_ReadReg(WE_sensorInterface_t* sensorInterface, uint8_t regAdr, uint16_t numBytesToRead, uint8_t* data) { return WE_ReadReg(sensorInterface, regAdr, numBytesToRead, data); }

/**
 * @brief Write data to sensor.
 * @param[in] sensorInterface Pointer to sensor interface
 * @param[in] regAdr Address of register to write to
 * @param[in] numBytesToWrite Number of bytes to be written
 * @param[in] data Source buffer
 * @return Error Code
 */
static inline int8_t ITDS_WriteReg(WE_sensorInterface_t* sensorInterface, uint8_t regAdr, uint16_t numBytesToWrite, uint8_t* data) { return WE_WriteReg(sensorInterface, regAdr, numBytesToWrite, data); }

/**
 * @brief Duplex communication with SPI.
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] numBytes Number of bytes to be transmitted/received.
 * @param[in] txData Transmit buffer.
 * @param[out] rxData Receive buffer.
 * @return Error Code.
 */
static inline int8_t HBWITDS_SPITransceive(WE_sensorInterface_t* sensorInterface, uint16_t numBytes, uint8_t* txData, uint8_t* rxData) { return WE_SPITransceive(sensorInterface, numBytes, txData, rxData); }

/**
 * @brief Duplex communication with SPI via DMA (non-blocking).
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] numBytes Number of bytes to be transmitted/received.
 * @param[in] txData Transmit buffer.
 * @param[out] rxData Receive buffer.
 * @return Error Code.
 */
static inline int8_t HBWITDS_SPITransceive_DMA(WE_sensorInterface_t* sensorInterface, uint16_t numBytes, uint8_t* txData, uint8_t* rxData) { return WE_SPITransceive_DMA(sensorInterface, numBytes, txData, rxData); }

/**
 * @brief Returns the default sensor interface configuration.
 * @param[out] sensorInterface Sensor interface configuration (output parameter)
 * @return Error code
 */
int8_t HBWITDS_getDefaultInterface(WE_sensorInterface_t* sensorInterface)
{
    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    *sensorInterface = itdsDefaultSensorInterface;
    return WE_SUCCESS;
}

/**
 * @brief Checks whether a FIFO DMA read is currently in progress.
 * @retval 1 if a previous FIFO DMA transfer is still in progress, 0 if idle/ready to start.
 */
uint8_t HBWITDS_isFifoDmaBusy(void) { return (WE_isDmaTransferComplete() == 0U) ? 1U : 0U; }

/**
 * @brief Start a non-blocking (DMA) burst read of the FIFO output registers.
 *
 * Starts reading len bytes beginning at FIFO_DATA_OUT_TAG (0x78) via DMA.
 * The transfer is asynchronous: this function returns as soon as the DMA
 * transfer has been started, not once data has arrived. Completion is
 * detected by polling HBWITDS_isFifoDmaBusy() (0 = finished); then check
 * the result with WE_getDmaTransferResult().
 *
 * txBuf and rxBuf must each be at least (len + 1) bytes and must remain
 * valid/unmodified until the transfer completes.
 *
 * @param[in]  sensorInterface Pointer to sensor interface.
 * @param[in]  len Number of FIFO bytes to read (must be a multiple of 7, i.e. TAG + 6 data bytes per word).
 * @param[in]  txBuf Transmit buffer, size >= len + 1. txBuf[0] is set by this function.
 * @param[out] rxBuf Receive buffer, size >= len + 1. rxBuf[0] is the dummy byte, rxBuf[1..len] is FIFO data.
 * @retval Error code
 */
int8_t HBWITDS_readFifoStart_DMA(WE_sensorInterface_t* sensorInterface, uint16_t len, uint8_t* txBuf, uint8_t* rxBuf)
{
    if ((sensorInterface == NULL) || (txBuf == NULL) || (rxBuf == NULL))
    {
        return WE_FAIL;
    }

    if ((len == 0U) || ((len % HBWITDS_FIFO_WORD_SIZE) != 0U))
    {
        return WE_FAIL;
    }

    memset(txBuf, 0, (size_t)len + 1U);
    txBuf[0] = HBWITDS_FIFO_DATA_OUT_TAG | 0x80;

    return HBWITDS_SPITransceive_DMA(sensorInterface, len + 1, txBuf, rxBuf);
}

/**
 * @brief Reads current FIFO status (word count and overrun flag).
 * @param[in] sensorInterface Pointer to sensor interface
 * @param[out] fifoBytesAvailable Number of unread FIFO bytes (word count * 7)
 * @param[out] overrun 1 if FIFO overrun latched, 0 otherwise
 * @retval Error code
 */
int8_t HBWITDS_getFifoStatus(WE_sensorInterface_t* sensorInterface, uint16_t* fifoBytesAvailable, uint8_t* overrun)
{
    if ((sensorInterface == NULL) || (fifoBytesAvailable == NULL) || (overrun == NULL))
    {
        return WE_FAIL;
    }

    uint8_t tx_data[3] = {HBWITDS_FIFO_STATUS1 | 0x80, 0x00, 0x00};
    uint8_t rx_data[3] = {0};

    if (HBWITDS_SPITransceive(sensorInterface, 3, tx_data, rx_data) != WE_SUCCESS)
    {
        return WE_FAIL;
    }

    hbwitds_fifo_status1_t status1;
    hbwitds_fifo_status2_t status2;
    *((uint8_t*)&status1) = rx_data[1];
    *((uint8_t*)&status2) = rx_data[2];

    uint16_t diffFifoWords = ((uint16_t)status2.diffFifo << 8) | status1.diffFifo;

    *fifoBytesAvailable = diffFifoWords * HBWITDS_FIFO_WORD_SIZE;
    *overrun = status2.fifoOvrLatched;

    return WE_SUCCESS;
}

/**
 * @brief Blocking FIFO read: starts a DMA burst (if enough data is ready)
 *        and waits for it to finish. Times out via WE_checkDmaTransferFailure().
 * @note  If STOP_ON_WTM is enabled, the watermark must be at least 5 words (35 bytes).
 *        With a smaller watermark the FIFO never reaches the minimum read size and this
 *        function returns WE_SUCCESS with bytesRead = 0 on every call.
 * @param[in]  sensorInterface Pointer to sensor interface.
 * @param[in]  txBuf Tx buffer, size >= MAX_FIFO_BYTES + 1.
 * @param[out] rxBuf Rx buffer, size >= MAX_FIFO_BYTES + 1.
 * @param[out] bytesRead Bytes of FIFO payload placed in rxBuf[1..bytesRead].
 *             0 = nothing read this call.
 * @retval WE_SUCCESS Idle / not enough data yet / read completed OK.
 * @retval WE_FAIL FIFO overrun, SPI/DMA error, or DMA timeout.
 */
int8_t HBWITDS_readFifoLoop_DMA(WE_sensorInterface_t* sensorInterface, uint8_t* txBuf, uint8_t* rxBuf, uint16_t* bytesRead)
{
    uint16_t bytesAvailable = 0U;
    uint16_t bytesToRead = 0U;
    uint8_t overrun = 0U;

    /* --- check all pointers --- */
    if ((sensorInterface == NULL) || (txBuf == NULL) || (rxBuf == NULL) || (bytesRead == NULL))
    {
        return WE_FAIL;
    }

    *bytesRead = 0U;

    /* --- a transfer is still running: come back later --- */
    if (HBWITDS_isFifoDmaBusy() != 0U)
    {
        return WE_SUCCESS;
    }

    /* --- how much data is in the FIFO? --- */
    if (HBWITDS_getFifoStatus(sensorInterface, &bytesAvailable, &overrun) != WE_SUCCESS)
    {
        return WE_FAIL;
    }

    if (overrun != 0U)
    {
        return WE_FAIL;
    }

    /* --- not enough yet: wait for more --- */
    if (bytesAvailable < HBWITDS_RX_FIFO_BULK_MIN)
    {
        return WE_SUCCESS;
    }

    /* Read the biggest safe chunk instead of nothing --- */
    bytesToRead = bytesAvailable;
    if (bytesToRead > HBWITDS_MAX_FIFO_BYTES)
    {
        bytesToRead = HBWITDS_MAX_FIFO_BYTES;
    }
    /* keep it a whole number of 7-byte FIFO words */
    bytesToRead -= bytesToRead % HBWITDS_FIFO_WORD_SIZE;

    if (bytesToRead == 0U)
    {
        return WE_SUCCESS;
    }

    /* --- start the DMA read --- */
    if (HBWITDS_readFifoStart_DMA(sensorInterface, bytesToRead, txBuf, rxBuf) != WE_SUCCESS)
    {
        return WE_FAIL;
    }

    /* Poll the DMA transfer without delaying;
     * WE_checkDmaTransferFailure() detects a DMA error or timeout and initiates
     * recovery; a nonzero return means the transfer failed. */
    while (WE_isDmaTransferComplete() == 0U)
    {
        if (WE_checkDmaTransferFailure(sensorInterface) != 0U)
        {
            /* Already aborted internally by WE_checkDmaTransferFailure(). */
            return WE_FAIL;
        }
    }

    /* --- Finished, but did it finish OK? --- */
    if (WE_getDmaTransferResult() != WE_SUCCESS)
    {
        return WE_FAIL;
    }

    /* Data is now in rxBuf[1] .. rxBuf[bytesToRead]. rxBuf[0] is a dummy byte. */
    *bytesRead = bytesToRead;
    return WE_SUCCESS;
}

/**
 * @brief Read the device ID
 * @param[in] sensorInterface Pointer to sensor interface
 * @param[out] deviceID The returned device ID.
 * @retval Error code
 */
int8_t HBWITDS_getDeviceID(WE_sensorInterface_t* sensorInterface, uint8_t* deviceID)
{
    if ((sensorInterface == NULL) || (deviceID == NULL))
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2] = {HBWITDS_DEVICE_ID | 0x80, 0x00};
    uint8_t rx_data[2] = {0x00, 0x00};

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    *deviceID = rx_data[1];
    return WE_SUCCESS;
}

/**
 * @brief initialize the sensor
 * @param[in] sensorInterface Pointer to sensor interface
 * @retval Error code
 */
int8_t HBWITDS_sensorInit(WE_sensorInterface_t* sensorInterface)
{
    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    uint8_t deviceID = 0;

    if (WE_SUCCESS != HBWITDS_reset(sensorInterface))
    {
        return WE_FAIL;
    }

    if (WE_SUCCESS != HBWITDS_getDeviceID(sensorInterface, &deviceID))
    {
        return WE_FAIL;
    }

    if (deviceID != HBWITDS_ID)
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Reset the sensor (CTRL_3.SW_RESET) and wait until the reset has finished.
 * @param[in] sensorInterface Pointer to sensor interface.
 * @retval WE_SUCCESS on success; WE_FAIL on SPI error or reset timeout.
 */
int8_t HBWITDS_reset(WE_sensorInterface_t* sensorInterface)
{
    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    /* Step 1: Read CTRL_3 register */
    tx_data[0] = HBWITDS_CTRL_3 | 0x80;
    tx_data[1] = 0x00;

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    /* Step 2: Cast received byte to struct */
    hbwitds_ctrl_3_t ctrl_3;
    *((uint8_t*)&ctrl_3) = rx_data[1];

    /* Step 3: Set SW_RESET bit */
    ctrl_3.swReset = 1;

    tx_data[0] = HBWITDS_CTRL_3 & 0x7F;
    tx_data[1] = *((uint8_t*)&ctrl_3);

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    /* Poll until reset bit is cleared */
    uint8_t reset_status = 1U;
    uint8_t retries = HBWITDS_RESET_MAX_POLLS;
    do
    {
        /* Platform-specific delay */
        WE_Delay(HBWITDS_RESET_POLL_DELAY_MS);

        tx_data[0] = HBWITDS_CTRL_3 | 0x80;
        tx_data[1] = 0x00;

        if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
        {
            return WE_FAIL;
        }

        /* Check sw_reset bit */
        reset_status = rx_data[1] & 0x01U;
    } while ((reset_status != 0U) && (--retries > 0U));

    return (reset_status == 0U) ? WE_SUCCESS : WE_FAIL;
}

/**
 * @brief Set the Block Data Update (BDU) bit in CTRL_3 register.
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] enable BDU enable flag. 0: continuous update; 1: block update.
 * @retval Error code
 */
int8_t HBWITDS_setBlockDataUpdate(WE_sensorInterface_t* sensorInterface, uint8_t enable)
{
    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    /* Step 1: Read CTRL_3 register */
    tx_data[0] = HBWITDS_CTRL_3 | 0x80;
    tx_data[1] = 0x00;

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    /* Step 2: Cast received byte to struct */
    hbwitds_ctrl_3_t ctrl_3;
    *((uint8_t*)&ctrl_3) = rx_data[1];

    /* Step 3: Modify BDU bit */
    ctrl_3.bdu = (enable != 0) ? 1 : 0;

    /* Step 4: Write back modified register */
    tx_data[0] = HBWITDS_CTRL_3 & 0x7F;
    tx_data[1] = *((uint8_t*)&ctrl_3);

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Set the accelerometer output data rate via XL_EN field in CTRL_1.
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] odr Output data rate. 000: power-down; 101: 26.667 kHz.
 * @retval Error code
 */
int8_t HBWITDS_setDataRate(WE_sensorInterface_t* sensorInterface, uint8_t odr)
{
    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    /* Only power-down and 26.667 kHz are allowed. */
    if ((odr != HBWITDS_XL_ODR_POWER_DOWN) && (odr != HBWITDS_XL_ODR_26667_HZ))
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    /* Read CTRL_1 */
    tx_data[0] = HBWITDS_CTRL_1 | 0x80;
    tx_data[1] = 0x00;

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_ctrl_1_t ctrl_1;
    *((uint8_t*)&ctrl_1) = rx_data[1];

    /* Set ODR (xlEn field) */
    ctrl_1.xlEn = odr;

    tx_data[0] = HBWITDS_CTRL_1 & 0x7F;
    tx_data[1] = *((uint8_t*)&ctrl_1);

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Set the accelerometer full-scale range via FS_XL field in CTRL_1.
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] fs Full-scale selection. 00: +-2g; 01: +-16g; 10: +-4g; 11: +-8g.
 * @retval Error code
 */
int8_t HBWITDS_setFullScale(WE_sensorInterface_t* sensorInterface, uint8_t fs)
{
    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    if (fs > HBWITDS_FS_XL_8G)
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_CTRL_1 | 0x80;
    tx_data[1] = 0x00;

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_ctrl_1_t ctrl_1;
    *((uint8_t*)&ctrl_1) = rx_data[1];

    /* Set full scale (fsXl field) */
    ctrl_1.fsXl = fs;

    tx_data[0] = HBWITDS_CTRL_1 & 0x7F;
    tx_data[1] = *((uint8_t*)&ctrl_1);

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Configure the accelerometer digital filter path in CTRL_1 and CTRL_8.
 * @param[in] sensorInterface  Pointer to sensor interface.
 * @param[in] ctrl1xlConfig    CTRL_1 filter settings. bit[1]: LPF2_XL_EN.
 * @param[in] ctrl8xlConfig    CTRL_8 filter settings. bit[7:5]: HPCF_XL; bit[4]: HP_REF_MODE_XL; bit[2]: FDS.
 * @retval Error code.
 */
int8_t HBWITDS_setFilterPath(WE_sensorInterface_t* sensorInterface, uint8_t ctrl1xlConfig, uint8_t ctrl8xlConfig)
{
    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];
    hbwitds_reg_t reg;

    /* Step 1: Read CTRL_1 */
    tx_data[0] = HBWITDS_CTRL_1 | 0x80;
    tx_data[1] = 0x00;
    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    /* Step 2: Modify LPF2_XL_EN bit only — preserve all other CTRL_1 fields */
    reg.byte = rx_data[1];
    reg.ctrl_1.lpf2XlEn = (ctrl1xlConfig & 0x02) >> 1;

    /* Step 3: Write back CTRL_1 */
    tx_data[0] = HBWITDS_CTRL_1 & 0x7F;
    tx_data[1] = reg.byte;
    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    /* Step 4: Read CTRL_8 */
    tx_data[0] = HBWITDS_CTRL_8 | 0x80;
    tx_data[1] = 0x00;
    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    /* Step 5: Modify filter bits only — preserve all other CTRL_8 fields */
    reg.byte = rx_data[1];
    reg.ctrl_8.fds = (ctrl8xlConfig & 0x04) >> 2;
    reg.ctrl_8.hpRefModeXl = (ctrl8xlConfig & 0x10) >> 4;
    reg.ctrl_8.hpcfXl = (ctrl8xlConfig & 0xE0) >> 5;

    /* Step 6: Write back CTRL_8 */
    tx_data[0] = HBWITDS_CTRL_8 & 0x7F;
    tx_data[1] = reg.byte;
    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Get the accelerometer data-ready flag (XLDA) from STATUS.
 * @param[in]  sensorInterface Pointer to sensor interface.
 * @param[out] dataReady 1: new data available; 0: no new data.
 * @retval Error code
 */
int8_t HBWITDS_getAccelDataReady(WE_sensorInterface_t* sensorInterface, uint8_t* dataReady)
{
    if ((sensorInterface == NULL) || (dataReady == NULL))
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2] = {HBWITDS_STATUS | 0x80, 0x00};
    uint8_t rx_data[2] = {0};

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_status_t status;
    *((uint8_t*)&status) = rx_data[1];

    *dataReady = status.xlda;

    return WE_SUCCESS;
}

/**
 * @brief Read raw X, Y, Z acceleration data from output registers.
 * @param[in]  sensorInterface Pointer to sensor interface.
 * @param[out] data Array of 3 int16_t values (X, Y, Z).
 * @retval Error code
 */
int8_t HBWITDS_getRawAcceleration(WE_sensorInterface_t* sensorInterface, int16_t data[3])
{
    if ((sensorInterface == NULL) || (data == NULL))
    {
        return WE_FAIL;
    }

    uint8_t tx_data[7] = {HBWITDS_X_OUT_L | 0x80};
    uint8_t rx_data[7] = {0};

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 7, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    /* Combine low and high bytes for each axis */
    data[0] = (int16_t)((rx_data[2] << 8) | rx_data[1]);
    data[1] = (int16_t)((rx_data[4] << 8) | rx_data[3]);
    data[2] = (int16_t)((rx_data[6] << 8) | rx_data[5]);

    return WE_SUCCESS;
}

/**
 * @brief Set the active accelerometer axis mode via XL_AXIS_SEL in CTRL_6.
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] axisMode Axis selection. 0: XYZ; 1: X only; 2: Y only; 3: Z only.
 * @retval Error code.
 */
int8_t HBWITDS_setAxisMode(WE_sensorInterface_t* sensorInterface, hbwitds_axis_t axisMode)
{
    if ((sensorInterface == NULL) || (axisMode > HBWITDS_AXIS_Z))
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_CTRL_6 | 0x80;
    tx_data[1] = 0x00;

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_ctrl_6_t ctrl_6;
    *((uint8_t*)&ctrl_6) = rx_data[1];

    /* Set axis mode (xlAxisSel field) 0=3-axis, 1=X, 2=Y, 3=Z */
    ctrl_6.xlAxisSel = axisMode;

    tx_data[0] = HBWITDS_CTRL_6 & 0x7F;
    tx_data[1] = *((uint8_t*)&ctrl_6);

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Enable/disable masking of DRDY until filter settling ends (CTRL_4.DRDY_MASK).
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] enable 0: not masked; nonzero: masked.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_setDataReadyMask(WE_sensorInterface_t* sensorInterface, uint8_t enable)
{
    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_CTRL_4 | 0x80;
    tx_data[1] = 0x00;
    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_ctrl_4_t ctrl_4;
    *((uint8_t*)&ctrl_4) = rx_data[1];
    ctrl_4.drdyMask = (enable != 0) ? 1 : 0;

    tx_data[0] = HBWITDS_CTRL_4 & 0x7F;
    tx_data[1] = *((uint8_t*)&ctrl_4);
    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Set the FIFO watermark threshold (FIFO_CTRL1.WTM[7:0] + FIFO_CTRL2.WTM8).
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] watermark 9-bit watermark value (0-511), in FIFO words.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_setFifoWatermark(WE_sensorInterface_t* sensorInterface, uint16_t watermark)
{
    if ((sensorInterface == NULL) || (watermark > 0x1FF))
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    /* FIFO_CTRL1: WTM[7:0] - full byte, no other fields in this register */
    tx_data[0] = HBWITDS_FIFO_CTRL1 & 0x7F;
    tx_data[1] = (uint8_t)(watermark & 0xFF);
    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    /* FIFO_CTRL2: WTM[8] bit only - preserve STOP_ON_WTM */
    tx_data[0] = HBWITDS_FIFO_CTRL2 | 0x80;
    tx_data[1] = 0x00;
    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_fifo_ctrl2_t fifo_ctrl2;
    *((uint8_t*)&fifo_ctrl2) = rx_data[1];
    fifo_ctrl2.wtm08 = (watermark >> 8) & 0x01;

    tx_data[0] = HBWITDS_FIFO_CTRL2 & 0x7F;
    tx_data[1] = *((uint8_t*)&fifo_ctrl2);
    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Enable/disable stopping the FIFO once watermark is reached (FIFO_CTRL2.STOP_ON_WTM).
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] enable 0: FIFO depth not limited; nonzero: FIFO depth limited to the watermark.
 * @note If enabled, the watermark must be at least (HBWITDS_RX_FIFO_BULK_MIN / HBWITDS_FIFO_WORD_SIZE)
 *       words (currently 5 words). Otherwise, HBWITDS_readFifoLoop_DMA() never reaches its minimum read size
 *       and returns without reading any FIFO data.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_setFifoStopOnWatermark(WE_sensorInterface_t* sensorInterface, uint8_t enable)
{
    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_FIFO_CTRL2 | 0x80;
    tx_data[1] = 0x00;
    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_fifo_ctrl2_t fifo_ctrl2;
    *((uint8_t*)&fifo_ctrl2) = rx_data[1];
    fifo_ctrl2.stopOnWtm = (enable != 0) ? 1 : 0;

    tx_data[0] = HBWITDS_FIFO_CTRL2 & 0x7F;
    tx_data[1] = *((uint8_t*)&fifo_ctrl2);
    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Set the accelerometer FIFO batch data rate (FIFO_CTRL3.BDR_XL[3:0]).
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] bdr 4-bit batch rate code. 0000: not batched; 1010: 26667 Hz.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_setFifoBatchDataRate(WE_sensorInterface_t* sensorInterface, uint8_t bdr)
{
    if ((sensorInterface == NULL) || ((bdr != 0x00U) && (bdr != 0x0AU)))
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_FIFO_CTRL3 | 0x80;
    tx_data[1] = 0x00;
    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_fifo_ctrl3_t fifo_ctrl3;
    *((uint8_t*)&fifo_ctrl3) = rx_data[1];
    fifo_ctrl3.bdrXl = bdr & 0x0F;

    tx_data[0] = HBWITDS_FIFO_CTRL3 & 0x7F;
    tx_data[1] = *((uint8_t*)&fifo_ctrl3);
    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Set the FIFO operating mode (FIFO_CTRL4.FIFO_MODE[2:0]).
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] mode Supported encodings: 0x00, 0x01, 0x03, 0x04, 0x06, 0x07.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_setFifoMode(WE_sensorInterface_t* sensorInterface, uint8_t mode)
{
    if ((sensorInterface == NULL) || ((mode != 0x00U) && (mode != 0x01U) && (mode != 0x03U) && (mode != 0x04U) && (mode != 0x06U) && (mode != 0x07U)))
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_FIFO_CTRL4 | 0x80U;
    tx_data[1] = 0x00U;

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2U, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_fifo_ctrl4_t fifo_ctrl4;
    *((uint8_t*)&fifo_ctrl4) = rx_data[1];

    fifo_ctrl4.fifoMode = mode;

    tx_data[0] = HBWITDS_FIFO_CTRL4 & 0x7FU;
    tx_data[1] = *((uint8_t*)&fifo_ctrl4);

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2U, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Enable/disable the timestamp counter (CTRL_10.TIMESTAMP_EN).
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] enable 0: disabled; nonzero: enabled.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_setTimestampEnable(WE_sensorInterface_t* sensorInterface, uint8_t enable)
{
    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_CTRL_10 | 0x80;
    tx_data[1] = 0x00;
    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_ctrl_10_t ctrl_10;
    *((uint8_t*)&ctrl_10) = rx_data[1];
    ctrl_10.timestampEn = (enable != 0) ? 1 : 0;

    tx_data[0] = HBWITDS_CTRL_10 & 0x7F;
    tx_data[1] = *((uint8_t*)&ctrl_10);
    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Set timestamp batching in the FIFO (FIFO_CTRL4.DEC_TS_BATCH[1:0]).
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] decimation 00: disabled; 01: every batch; 10: every 8 batches;
 *                       11: every 32 batches.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_setFifoTimestampBatching(WE_sensorInterface_t* sensorInterface, uint8_t decimation)
{
    if ((sensorInterface == NULL) || (decimation > 0x03U))
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_FIFO_CTRL4 | 0x80U;
    tx_data[1] = 0x00U;

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2U, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_fifo_ctrl4_t fifo_ctrl4;
    *((uint8_t*)&fifo_ctrl4) = rx_data[1];
    fifo_ctrl4.decTsBatch = decimation;

    tx_data[0] = HBWITDS_FIFO_CTRL4 & 0x7FU;
    tx_data[1] = *((uint8_t*)&fifo_ctrl4);

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2U, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Selects the weight of the accelerometer user offset registers.
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] weight16mg 0: 2^-10 g/LSB; nonzero: 2^-6 g/LSB.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_setOffsetWeight(WE_sensorInterface_t* sensorInterface, uint8_t weight16mg)
{
    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_CTRL_6 | 0x80;
    tx_data[1] = 0x00;

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_ctrl_6_t ctrl_6;
    *((uint8_t*)&ctrl_6) = rx_data[1];

    /* Set user offset weight (usrOffW field), preserve other CTRL_6 fields */
    ctrl_6.usrOffW = (weight16mg != 0U) ? 1U : 0U;

    tx_data[0] = HBWITDS_CTRL_6 & 0x7F;
    tx_data[1] = *((uint8_t*)&ctrl_6);

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Writes the X, Y and Z accelerometer user offsets.
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] offsets Signed two's-complement offsets in range [-127, 127].
 *                    Order is X, Y, Z.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_setUserOffsets(WE_sensorInterface_t* sensorInterface, const int8_t offsets[3])
{
    uint8_t values[3];

    if ((sensorInterface == NULL) || (offsets == NULL))
    {
        return WE_FAIL;
    }

    for (uint8_t axis = 0U; axis < 3U; axis++)
    {
        if ((offsets[axis] < -127) || (offsets[axis] > 127))
        {
            return WE_FAIL;
        }

        values[axis] = (uint8_t)offsets[axis];
    }

    /* X/Y/Z offset registers are consecutive: 0x73, 0x74, 0x75. */
    return ITDS_WriteReg(sensorInterface, HBWITDS_X_OFS_USR, 3U, values);
}

/**
 * @brief Reads the X, Y and Z accelerometer user offsets.
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[out] offsets Signed two's-complement offsets, order X, Y, Z.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_getUserOffsets(WE_sensorInterface_t* sensorInterface, int8_t offsets[3])
{
    uint8_t values[3];

    if ((sensorInterface == NULL) || (offsets == NULL))
    {
        return WE_FAIL;
    }

    if (ITDS_ReadReg(sensorInterface, HBWITDS_X_OFS_USR, 3U, values) != WE_SUCCESS)
    {
        return WE_FAIL;
    }

    for (uint8_t axis = 0U; axis < 3U; axis++)
    {
        offsets[axis] = (int8_t)values[axis];
    }

    return WE_SUCCESS;
}

/**
 * @brief Enables or disables accelerometer user offset correction.
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] enable 0: bypass correction; nonzero: enable correction.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_setOffsetCorrection(WE_sensorInterface_t* sensorInterface, uint8_t enable)
{
    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_CTRL_7 | 0x80;
    tx_data[1] = 0x00;

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_ctrl_7_t ctrl_7;
    *((uint8_t*)&ctrl_7) = rx_data[1];

    /* Set USR_OFF_ON_OUT (bit 1), preserve other CTRL_7 fields */
    ctrl_7.usrOffOnOut = (enable != 0U) ? 1U : 0U;

    tx_data[0] = HBWITDS_CTRL_7 & 0x7F;
    tx_data[1] = *((uint8_t*)&ctrl_7);

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Sets the accelerometer self-test mode.
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] mode 0: off; 1: positive sign; 2: negative sign.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_setSelfTest(WE_sensorInterface_t* sensorInterface, uint8_t mode)
{
    if ((sensorInterface == NULL) || (mode > 2U))
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_CTRL_5 | 0x80;
    tx_data[1] = 0x00;

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_ctrl_5_t ctrl_5;
    *((uint8_t*)&ctrl_5) = rx_data[1];

    /* Set self-test mode (stXl field), preserve other CTRL_5 fields */
    ctrl_5.stXl = mode;

    tx_data[0] = HBWITDS_CTRL_5 & 0x7F;
    tx_data[1] = *((uint8_t*)&ctrl_5);

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Sets the wake-up threshold WK_THS[5:0] in WAKE_UP_THS.
 * 1 LSB = FS / 2^6 if WAKE_THS_W = 0, FS / 2^8 if WAKE_THS_W = 1. The threshold applies to the absolute value.
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] threshold Threshold, 0 ... 63.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_setWakeUpThreshold(WE_sensorInterface_t* sensorInterface, uint8_t threshold)
{
    if ((sensorInterface == NULL) || (threshold > 63U))
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_WAKE_UP_THS | 0x80;
    tx_data[1] = 0x00;

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_wake_up_ths_t wake_up_ths;
    *((uint8_t*)&wake_up_ths) = rx_data[1];

    /* Set WK_THS[5:0], preserve other WAKE_UP_THS fields */
    wake_up_ths.wkThs = threshold;

    tx_data[0] = HBWITDS_WAKE_UP_THS & 0x7F;
    tx_data[1] = *((uint8_t*)&wake_up_ths);

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Sets the weight of 1 LSB of the wake-up threshold (WAKE_THS_W in WAKE_UP_DUR).
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] weight 0: 1 LSB = FS / 2^6; 1: 1 LSB = FS / 2^8.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_setWakeUpThresholdWeight(WE_sensorInterface_t* sensorInterface, uint8_t weight)
{
    if ((sensorInterface == NULL) || (weight > 1U))
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_WAKE_UP_DUR | 0x80;
    tx_data[1] = 0x00;

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_wake_up_dur_t wake_up_dur;
    *((uint8_t*)&wake_up_dur) = rx_data[1];

    /* Set WAKE_THS_W, preserve other WAKE_UP_DUR fields */
    wake_up_dur.wakeThsW = weight;

    tx_data[0] = HBWITDS_WAKE_UP_DUR & 0x7F;
    tx_data[1] = *((uint8_t*)&wake_up_dur);

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Sets the minimum duration of a wake-up event (WAKE_DUR[1:0] in WAKE_UP_DUR).
 * 1 LSB = 1 ODR period (37.5 us at 26.667 kHz).
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] duration Duration, 0 ... 3.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_setWakeUpDuration(WE_sensorInterface_t* sensorInterface, uint8_t duration)
{
    if ((sensorInterface == NULL) || (duration > 3U))
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_WAKE_UP_DUR | 0x80;
    tx_data[1] = 0x00;

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_wake_up_dur_t wake_up_dur;
    *((uint8_t*)&wake_up_dur) = rx_data[1];

    /* Set WAKE_DUR[1:0], preserve other WAKE_UP_DUR fields */
    wake_up_dur.wakeDur = duration;

    tx_data[0] = HBWITDS_WAKE_UP_DUR & 0x7F;
    tx_data[1] = *((uint8_t*)&wake_up_dur);

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Selects the filter used by the wake-up and activity/inactivity functions (SLOPE_FDS in SLOPE_EN).
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] useHighPass 0: slope filter (default); nonzero: high-pass filter.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_setWakeUpFilter(WE_sensorInterface_t* sensorInterface, uint8_t useHighPass)
{
    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_SLOPE_EN | 0x80;
    tx_data[1] = 0x00;

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_slope_en_t slope_en;
    *((uint8_t*)&slope_en) = rx_data[1];

    /* Set SLOPE_FDS, preserve other SLOPE_EN fields */
    slope_en.slopeFds = (useHighPass != 0U) ? 1U : 0U;

    tx_data[0] = HBWITDS_SLOPE_EN & 0x7F;
    tx_data[1] = *((uint8_t*)&slope_en);

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Enables or disables the latched interrupt mode (LIR in SLOPE_EN).
 * If enabled, the interrupt stays active until the source register is read.
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] enable 0: pulsed interrupt; nonzero: latched interrupt.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_setLatchedInterrupt(WE_sensorInterface_t* sensorInterface, uint8_t enable)
{
    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_SLOPE_EN | 0x80;
    tx_data[1] = 0x00;

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_slope_en_t slope_en;
    *((uint8_t*)&slope_en) = rx_data[1];

    /* Set LIR, preserve other SLOPE_EN fields */
    slope_en.lir = (enable != 0U) ? 1U : 0U;

    tx_data[0] = HBWITDS_SLOPE_EN & 0x7F;
    tx_data[1] = *((uint8_t*)&slope_en);

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Enables or disables the wake-up and activity/inactivity interrupt logic (INTERRUPTS_ENABLE).
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] enable 0: disabled; nonzero: enabled.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_setInterruptsEnable(WE_sensorInterface_t* sensorInterface, uint8_t enable)
{
    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_INTERRUPTS_EN | 0x80;
    tx_data[1] = 0x00;

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_interrupts_en_t interrupts_en;
    *((uint8_t*)&interrupts_en) = rx_data[1];

    /* Set INTERRUPTS_ENABLE, preserve other INTERRUPTS_EN fields */
    interrupts_en.interruptsEnable = (enable != 0U) ? 1U : 0U;

    tx_data[0] = HBWITDS_INTERRUPTS_EN & 0x7F;
    tx_data[1] = *((uint8_t*)&interrupts_en);

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Sets polarity and output type of the interrupt pins (H_LACTIVE and PP_OD in CTRL_3).
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] activeLow 0: interrupt pins active high; nonzero: active low.
 * @param[in] openDrain 0: push-pull; nonzero: open-drain.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_setInterruptPinConfig(WE_sensorInterface_t* sensorInterface, uint8_t activeLow, uint8_t openDrain)
{
    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_CTRL_3 | 0x80;
    tx_data[1] = 0x00;

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_ctrl_3_t ctrl_3;
    *((uint8_t*)&ctrl_3) = rx_data[1];

    /* Set H_LACTIVE and PP_OD, preserve other CTRL_3 fields */
    ctrl_3.hLactive = (activeLow != 0U) ? 1U : 0U;
    ctrl_3.ppOd = (openDrain != 0U) ? 1U : 0U;

    tx_data[0] = HBWITDS_CTRL_3 & 0x7F;
    tx_data[1] = *((uint8_t*)&ctrl_3);

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Routes the wake-up event to the INT_0 pin (INT0_WU in MD0_CFG).
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] enable 0: routing disabled; nonzero: routing enabled.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_routeWakeUpToInt0(WE_sensorInterface_t* sensorInterface, uint8_t enable)
{
    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_MD0_CFG | 0x80;
    tx_data[1] = 0x00;

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_md0_cfg_t md0_cfg;
    *((uint8_t*)&md0_cfg) = rx_data[1];

    /* Set INT0_WU, preserve other MD0_CFG fields */
    md0_cfg.int0Wu = (enable != 0U) ? 1U : 0U;

    tx_data[0] = HBWITDS_MD0_CFG & 0x7F;
    tx_data[1] = *((uint8_t*)&md0_cfg);

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Route the wake-up event to the INT_1 pin (MD1_CFG.INT1_WU).
 * @param[in] sensorInterface Pointer to sensor interface.
 * @param[in] enable 0: routing disabled; nonzero: routing enabled.
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_routeWakeUpToInt1(WE_sensorInterface_t* sensorInterface, uint8_t enable)
{
    if (sensorInterface == NULL)
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_MD1_CFG | 0x80;
    tx_data[1] = 0x00;
    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    hbwitds_md1_cfg_t md1_cfg;
    *((uint8_t*)&md1_cfg) = rx_data[1];
    md1_cfg.int1Wu = (enable != 0) ? 1 : 0;

    tx_data[0] = HBWITDS_MD1_CFG & 0x7F;
    tx_data[1] = *((uint8_t*)&md1_cfg);
    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    return WE_SUCCESS;
}

/**
 * @brief Reads the wake-up source register WAKE_UP_SRC.
 * Reading this register also clears a latched wake-up interrupt.
 * @param[in]  sensorInterface Pointer to sensor interface.
 * @param[out] source WAKE_UP_SRC content (WU_IA, X_WU, Y_WU, Z_WU, sleep flags).
 * @retval WE_SUCCESS on success; otherwise WE_FAIL.
 */
int8_t HBWITDS_getWakeUpSource(WE_sensorInterface_t* sensorInterface, hbwitds_wake_up_src_t* source)
{
    if ((sensorInterface == NULL) || (source == NULL))
    {
        return WE_FAIL;
    }

    uint8_t tx_data[2];
    uint8_t rx_data[2];

    tx_data[0] = HBWITDS_WAKE_UP_SRC | 0x80;
    tx_data[1] = 0x00;

    if (WE_SUCCESS != HBWITDS_SPITransceive(sensorInterface, 2, tx_data, rx_data))
    {
        return WE_FAIL;
    }

    *((uint8_t*)source) = rx_data[1];

    return WE_SUCCESS;
}

#ifdef WE_USE_FLOAT
/**
 * @brief Checks that the self-test output change of one axis is within HBWITDS_ST_MIN_MG ... HBWITDS_ST_MAX_MG.
 *        Valid for a stationary sensor tested at +-4 g or higher.
 * @param[in] offMg Mean acceleration with self-test off [mg].
 * @param[in] onMg  Mean acceleration with self-test on [mg].
 * @retval WE_SUCCESS if HBWITDS_ST_MIN_MG <= |onMg - offMg| <= HBWITDS_ST_MAX_MG; otherwise WE_FAIL.
 */
int8_t HBWITDS_checkSelfTestValue(float offMg, float onMg)
{
    float diff = fabsf(onMg - offMg);

    if ((diff >= HBWITDS_ST_MIN_MG) && (diff <= HBWITDS_ST_MAX_MG))
    {
        return WE_SUCCESS;
    }

    return WE_FAIL;
}

/**
 * @brief Accelerometer sensitivity lookup table in mg/LSB, indexed by the
 *        FS_XL[1:0] register-bit value (see hbwitds_fs_xl_t).
 */
static const float hbwitdsSensitivityMgPerLsb[4] = {
    [HBWITDS_FS_XL_2G] = 0.061f,
    [HBWITDS_FS_XL_16G] = 0.488f,
    [HBWITDS_FS_XL_4G] = 0.122f,
    [HBWITDS_FS_XL_8G] = 0.244f,
};

/**
 * @brief Convert a raw accelerometer output value to mg.
 * @param[in] fs Full-scale selection the raw value was captured with (see hbwitds_fs_xl_t / FS_XL[1:0]).
 * @param[in] rawValue Raw 16-bit accelerometer output.
 * @return Acceleration in mg. Returns 0.0f for an invalid full-scale value.
 */
float HBWITDS_convertAccelerationToMg(uint8_t fs, int16_t rawValue)
{
    if (fs >= (sizeof(hbwitdsSensitivityMgPerLsb) / sizeof(hbwitdsSensitivityMgPerLsb[0])))
    {
        return 0.0f;
    }

    return (float)rawValue * hbwitdsSensitivityMgPerLsb[fs];
}

#endif /* WE_USE_FLOAT */
