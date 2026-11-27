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
 * COPYRIGHT (c) 2022 Würth Elektronik eiSos GmbH & Co. KG
 *
 ***************************************************************************************************
 */

/**
 * @file
 * @brief Contains platform-specific functions.
 */

#include <platform.h>

#include "usart.h"
#include <string.h>

#ifdef STM32L432xx
#include "stm32l4xx_hal.h"
#endif

#ifdef STM32G031xx
#include "stm32g0xx_hal.h"
#endif

#ifdef HAL_SPI_MODULE_ENABLED
#include "spi.h"
#endif /* HAL_SPI_MODULE_ENABLED */

#ifdef HAL_I2C_MODULE_ENABLED
static HAL_StatusTypeDef I2Cx_ReadBytes(I2C_HandleTypeDef* handle, uint8_t addr, uint16_t reg, uint16_t numBytesToRead, WE_i2cProtocol_t protocol, uint16_t timeout, uint8_t* value);
static HAL_StatusTypeDef I2Cx_WriteBytes(I2C_HandleTypeDef* handle, uint8_t addr, uint16_t reg, uint16_t numBytesToWrite, WE_i2cProtocol_t protocol, uint16_t timeout, uint8_t* value);
#endif /* HAL_I2C_MODULE_ENABLED */

#ifdef HAL_SPI_MODULE_ENABLED
static HAL_StatusTypeDef SPIx_ReadBytes(SPI_HandleTypeDef* handle, GPIO_TypeDef* chipSelectPort, uint16_t chipSelectPin, uint8_t reg, uint16_t numBytesToRead, uint16_t timeout, uint8_t* value);
static HAL_StatusTypeDef SPIx_WriteBytes(SPI_HandleTypeDef* handle, GPIO_TypeDef* chipSelectPort, uint16_t chipSelectPin, uint8_t reg, uint16_t numBytesToWrite, uint16_t timeout, uint8_t* value);
static HAL_StatusTypeDef SPIx_TransceiveBytes(SPI_HandleTypeDef* handle, GPIO_TypeDef* chipSelectPort, uint16_t chipSelectPin, uint16_t numBytes, uint16_t timeout, uint8_t* txData, uint8_t* rxData);
/* One SDK DMA transfer can be active at a time. */
static volatile uint8_t dmaActive = 0U;
static GPIO_TypeDef* volatile dmaChipSelectPort = NULL;
static volatile uint16_t dmaChipSelectPin = 0U;
/* WE_SUCCESS only if the last DMA transfer finished correctly. */
static volatile int8_t dmaTransferResult = WE_SUCCESS;
/* Tick (ms) when the current DMA transfer was started. */
static uint32_t dmaStartTick = 0U;
/* SPI handle that owns the active DMA transfer */
static SPI_HandleTypeDef* volatile dmaOwnerHandle = NULL;
/* Set when a DMA error or timeout needs foreground abort recovery. */
static volatile uint8_t dmaRecoveryPending = 0U;
static void WE_finishDmaTransfer(int8_t result);
static HAL_StatusTypeDef WE_recoverSpiDma(SPI_HandleTypeDef* hspi);
static uint8_t WE_isSpiBusBusy(SPI_HandleTypeDef* hspi);
#endif /* HAL_SPI_MODULE_ENABLED */

/**
 * @brief Duplex communication with SPI.
 * @param[in] interface Sensor interface
 * @param[in] numBytes Number of bytes to write and read
 * @param[in] txData Pointer to transmit data buffer
 * @param[out] rxData Pointer to receive data buffer
 * @retval Error code
 */
inline int8_t WE_SPITransceive(WE_sensorInterface_t* interface, uint16_t numBytes, uint8_t* txData, uint8_t* rxData)
{
    HAL_StatusTypeDef status = HAL_ERROR;

    switch (interface->interfaceType)
    {
        case WE_spi:
        {
#ifdef HAL_SPI_MODULE_ENABLED

            /* Only burstMode == 1 is implemented for duplex mode */
            if ((interface->options.spi.duplexMode == 1) && (interface->options.spi.burstMode == 1))
            {
                status = SPIx_TransceiveBytes((SPI_HandleTypeDef*)interface->handle, (GPIO_TypeDef*)interface->options.spi.chipSelectPort, interface->options.spi.chipSelectPin, numBytes, interface->options.readTimeout, txData, rxData);
            }
#endif /* HAL_SPI_MODULE_ENABLED */
            break;
        }

        case WE_i2c:
        default:
        {
            break;
        }
    }

    return status == HAL_OK ? WE_SUCCESS : WE_FAIL;
}

#ifdef HAL_SPI_MODULE_ENABLED
/**
 * @brief Ends the active DMA transfer: releases CS, stores the result and marks the transfer idle.
 * The result is written before dmaActive is cleared, so it is valid as soon as the transfer is idle.
 * @param[in] result WE_SUCCESS or WE_FAIL
 */
static void WE_finishDmaTransfer(int8_t result)
{
    HAL_GPIO_WritePin(dmaChipSelectPort, dmaChipSelectPin, GPIO_PIN_SET);
    dmaTransferResult = result;
    dmaRecoveryPending = 0U;
    dmaOwnerHandle = NULL;
    dmaActive = 0U;
}

/**
 * @brief Returns 1 if the SPI bus is in use (DMA active, recovery pending or HAL not READY).
 */
static uint8_t WE_isSpiBusBusy(SPI_HandleTypeDef* hspi) { return ((dmaActive != 0U) || (dmaRecoveryPending != 0U) || (hspi->State != HAL_SPI_STATE_READY)) ? 1U : 0U; }

/**
 * @brief Stops both SPI DMA channels and resets the SPI handle to READY (foreground only).
 * Does not rely on HAL_SPI_Abort(), which can skip a busy channel after an RX DMA error.
 * @retval HAL_OK if both channels are confirmed stopped, HAL_ERROR otherwise (state unchanged).
 */
static HAL_StatusTypeDef WE_recoverSpiDma(SPI_HandleTypeDef* hspi)
{
    if (hspi == NULL)
    {
        return HAL_ERROR;
    }

    DMA_HandleTypeDef* channels[2] = {hspi->hdmatx, hspi->hdmarx};

    /* 1. Stop SPI from issuing further DMA requests. */
    CLEAR_BIT(hspi->Instance->CR2, SPI_CR2_TXDMAEN | SPI_CR2_RXDMAEN);

    /* 2. Abort only channels that are still busy. */
    for (uint8_t i = 0U; i < 2U; i++)
    {
        if ((channels[i] != NULL) && (HAL_DMA_GetState(channels[i]) == HAL_DMA_STATE_BUSY))
        {
            (void)HAL_DMA_Abort(channels[i]);
        }
    }

    /* 3. Do NOT force the state: confirm both channels really stopped. */
    for (uint8_t i = 0U; i < 2U; i++)
    {
        if ((channels[i] != NULL) && (HAL_DMA_GetState(channels[i]) == HAL_DMA_STATE_BUSY))
        {
            return HAL_ERROR; /* caller keeps dmaActive and recovery pending */
        }
        if (channels[i] != NULL)
        {
            channels[i]->ErrorCode = HAL_DMA_ERROR_NONE;
        }
    }

    /* 4. Clean up the peripheral so the next transfer starts fresh.
     * Read and discard any stale data remaining in the SPI receive FIFO.
     * Continue until RXNE clears or a maximum of 8 reads has been performed.
     * The 8-read limit acts as a safety guard against an infinite loop and
     * exceeds the FIFO depth of the supported STM32 SPI peripherals.
     */
    __HAL_SPI_DISABLE(hspi);
    __HAL_SPI_CLEAR_OVRFLAG(hspi);
    for (uint8_t i = 0U; (i < 8U) && (__HAL_SPI_GET_FLAG(hspi, SPI_FLAG_RXNE) != RESET); i++)
    {
        (void)*((__IO uint8_t*)&hspi->Instance->DR); /* flush RX FIFO */
    }

    hspi->ErrorCode = HAL_SPI_ERROR_NONE;
    hspi->State = HAL_SPI_STATE_READY;
    __HAL_UNLOCK(hspi);

    return HAL_OK;
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef* hspi)
{

    if ((dmaActive != 0U) && (dmaRecoveryPending == 0U) && (hspi == dmaOwnerHandle))
    {
        WE_finishDmaTransfer(WE_SUCCESS);
    }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef* hspi)
{

    if ((dmaActive != 0U) && (hspi == dmaOwnerHandle))
    {
        dmaRecoveryPending = 1U;
        dmaTransferResult = WE_FAIL;
        /* Keep dmaActive set. Do not report completion yet. */
    }
}
#endif /* HAL_SPI_MODULE_ENABLED */

/**
 * @brief Checks whether the last SPI DMA transfer has completed.
 * @retval 1 if no transfer is in progress (idle/complete), 0 if a transfer is still in progress.
 */
uint8_t WE_isDmaTransferComplete(void)
{
#ifdef HAL_SPI_MODULE_ENABLED
    return (dmaActive == 0U) ? 1U : 0U;
#else
    /* SPI DMA not available in this build - always report "complete" */
    return 1U;
#endif
}

/* Returns WE_SUCCESS if the last completed SPI DMA transfer succeeded, else WE_FAIL.
 * Only valid after WE_isDmaTransferComplete() returns 1. */
int8_t WE_getDmaTransferResult(void)
{
#ifdef HAL_SPI_MODULE_ENABLED
    return dmaTransferResult;
#else
    return WE_FAIL;
#endif
}

/* Checks whether the active SPI DMA transfer has failed.
 * Detects a DMA error or timeout, initiates abort/recovery, and returns
 * nonzero so the caller can treat the transfer as failed. */
uint8_t WE_checkDmaTransferFailure(WE_sensorInterface_t* sensorInterface)
{
#ifdef HAL_SPI_MODULE_ENABLED
    if ((sensorInterface == NULL) || (dmaActive == 0U))
    {
        return 0U; /* nothing running, or caller passed garbage */
    }

    if ((SPI_HandleTypeDef*)sensorInterface->handle != dmaOwnerHandle)
    {
        return 0U;
    }

    /* A DMA error needs cleanup now; don't wait for the timeout. */
    if (dmaRecoveryPending != 0U)
    {
        (void)WE_SPIAbort_DMA(sensorInterface);
        return 1U;
    }

    if ((HAL_GetTick() - dmaStartTick) < sensorInterface->options.readTimeout)
    {
        return 0U; /* still within budget */
    }

    /* Timed out - abort and release CS right here, so callers don't have to. */
    (void)WE_SPIAbort_DMA(sensorInterface);
    return 1U;
#else
    (void)sensorInterface;
    return 0U;
#endif
}

/* Aborts the in-progress SPI DMA transfer for this interface and drives CS high.
 * Marks the DMA result as WE_FAIL; the RX buffer must not be used afterwards. */
int8_t WE_SPIAbort_DMA(WE_sensorInterface_t* interface)
{
#ifdef HAL_SPI_MODULE_ENABLED
    if ((interface == NULL) || (interface->interfaceType != WE_spi) || (interface->handle == NULL))
    {
        return WE_FAIL;
    }

    /* Check transfer ownership and mark recovery atomically so that
     * the completion callback cannot finish the transfer between the
     * validation checks and the recovery state update.
     */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if ((dmaActive == 0U) || ((SPI_HandleTypeDef*)interface->handle != dmaOwnerHandle))
    {
        /* Restore the previous interrupt state. */
        __set_PRIMASK(primask);
        return WE_FAIL;
    }

    /* Prevent a completion callback from reporting success during recovery. */
    dmaRecoveryPending = 1U;
    dmaTransferResult = WE_FAIL;

    __set_PRIMASK(primask);

    /* Call from foreground context, not from a HAL interrupt callback. */
    HAL_StatusTypeDef status = WE_recoverSpiDma((SPI_HandleTypeDef*)interface->handle);

    if (status != HAL_OK)
    {
        /* Cleanup not confirmed: keep dmaActive and dmaRecoveryPending set
         * so recovery can be retried later.
         */
        HAL_GPIO_WritePin(dmaChipSelectPort, dmaChipSelectPin, GPIO_PIN_SET);
        return WE_FAIL;
    }

    /* Recovery succeeded: release CS and mark transfer idle. */
    WE_finishDmaTransfer(WE_FAIL);
    return WE_SUCCESS;

#else
    (void)interface;
    return WE_FAIL;
#endif
}

/**
 * @brief Starts a duplex SPI transfer via DMA (non-blocking).
 * @param[in] interface Sensor interface
 * @param[in] numBytes Number of bytes to write and read
 * @param[in] txData Pointer to transmit data buffer (must remain valid until transfer completes)
 * @param[out] rxData Pointer to receive data buffer (must remain valid until transfer completes)
 * @retval Error code
 */
int8_t WE_SPITransceive_DMA(WE_sensorInterface_t* interface, uint16_t numBytes, uint8_t* txData, uint8_t* rxData)
{
    HAL_StatusTypeDef status = HAL_ERROR;

    if ((NULL == interface) || (NULL == txData) || (NULL == rxData) || (0 == numBytes))
    {
        return WE_FAIL;
    }

    switch (interface->interfaceType)
    {
        case WE_spi:
        {
#ifdef HAL_SPI_MODULE_ENABLED
            /* Only burstMode == 1 duplex is supported for DMA, same restriction as WE_SPITransceive */
            if ((interface->options.spi.duplexMode == 1) && (interface->options.spi.burstMode == 1) && (interface->options.spi.dma == 1))
            {
                SPI_HandleTypeDef* hspi = (SPI_HandleTypeDef*)interface->handle;

                /* Bus reservation check: do not start a transfer while DMA,
            	 * recovery, or HAL state owns the SPI peripheral.
            	 */
                if ((hspi == NULL) || WE_isSpiBusBusy(hspi))
                {
                    return WE_FAIL;
                }

                dmaTransferResult = WE_FAIL;

                dmaChipSelectPort = (GPIO_TypeDef*)interface->options.spi.chipSelectPort;

                dmaChipSelectPin = interface->options.spi.chipSelectPin;

                dmaOwnerHandle = hspi;

                dmaStartTick = HAL_GetTick();
                dmaActive = 1U;

                HAL_GPIO_WritePin(dmaChipSelectPort, dmaChipSelectPin, GPIO_PIN_RESET);

                status = HAL_SPI_TransmitReceive_DMA(hspi, txData, rxData, numBytes);

                if (status == HAL_BUSY)
                {
                    /* This request was not accepted. Do not abort the existing HAL transfer. */
                    WE_finishDmaTransfer(WE_FAIL);
                }
                else if (status != HAL_OK)
                {
                    /* A partial setup may have occurred; recover before releasing tracking. */
                    (void)WE_SPIAbort_DMA(interface);
                }
            }
#endif /* HAL_SPI_MODULE_ENABLED */
            break;
        }

        case WE_i2c:
        default:
        {
            break;
        }
    }

    return status == HAL_OK ? WE_SUCCESS : WE_FAIL;
}

/**
 * @brief Read data starting from the addressed register
 * @param[in] interface Sensor interface
 * @param[in] regAdr The register address to read from
 * @param[in] numBytesToRead Number of bytes to read
 * @param[out] data The read data will be stored here
 * @retval Error code
 */
inline int8_t WE_ReadReg(WE_sensorInterface_t* interface, uint8_t regAdr, uint16_t numBytesToRead, uint8_t* data)
{
    HAL_StatusTypeDef status = HAL_OK;

    if ((0 == numBytesToRead) || (NULL == data) || (NULL == interface))
    {
        return WE_FAIL;
    }

    switch (interface->interfaceType)
    {
        case WE_i2c:
        {
#ifdef HAL_I2C_MODULE_ENABLED
            if ((interface->options.i2c.burstMode == 1) || (numBytesToRead == 1))
            {
                if ((numBytesToRead > 1) && interface->options.i2c.useRegAddrMsbForMultiBytesRead)
                {
                    /* Register address most significant bit is used to enable multi bytes read */
                    regAdr |= 1 << 7;
                }
                status = I2Cx_ReadBytes((I2C_HandleTypeDef*)interface->handle, interface->options.i2c.address << 1, /* stm32 needs shifted value */
                                        (uint16_t)regAdr, numBytesToRead, interface->options.i2c.protocol, interface->options.readTimeout, data);
            }
            else
            {
                for (uint16_t i = 0; (i < numBytesToRead) && (status == HAL_OK); i++)
                {
                    status = I2Cx_ReadBytes((I2C_HandleTypeDef*)interface->handle, interface->options.i2c.address << 1, /* stm32 needs shifted value */
                                            regAdr + i, 1, interface->options.i2c.protocol, interface->options.readTimeout, data + i);
                }
            }
#else
            status = HAL_ERROR;
#endif /* HAL_I2C_MODULE_ENABLED */
            break;
        }

        case WE_spi:
        {
#ifdef HAL_SPI_MODULE_ENABLED
            if ((interface->options.spi.burstMode == 1) || (numBytesToRead == 1))
            {
                status = SPIx_ReadBytes((SPI_HandleTypeDef*)interface->handle, (GPIO_TypeDef*)interface->options.spi.chipSelectPort, interface->options.spi.chipSelectPin, regAdr, numBytesToRead, interface->options.readTimeout, data);
            }
            else
            {
                for (uint16_t i = 0; (i < numBytesToRead) && (status == HAL_OK); i++)
                {
                    status = SPIx_ReadBytes((SPI_HandleTypeDef*)interface->handle, (GPIO_TypeDef*)interface->options.spi.chipSelectPort, interface->options.spi.chipSelectPin, regAdr + i, 1, interface->options.readTimeout, data + i);
                }
            }
#else
            status = HAL_ERROR;
#endif /* HAL_SPI_MODULE_ENABLED */
            break;
        }

        default:
        {
            status = HAL_ERROR;
            break;
        }
    }

    return status == HAL_OK ? WE_SUCCESS : WE_FAIL;
}

/**
 * @brief Write data starting from the addressed register
 * @param[in] interface Sensor interface
 * @param[in] regAdr Address of register to be written
 * @param[in] numBytesToWrite Number of bytes to write
 * @param[in] data Data to be written
 * @retval Error code
 */
inline int8_t WE_WriteReg(WE_sensorInterface_t* interface, uint8_t regAdr, uint16_t numBytesToWrite, uint8_t* data)
{
    HAL_StatusTypeDef status = HAL_OK;

    if ((0 == numBytesToWrite) || (NULL == data) || (NULL == interface))
    {
        return WE_FAIL;
    }

    switch (interface->interfaceType)
    {
        case WE_i2c:
        {
#ifdef HAL_I2C_MODULE_ENABLED
            if (interface->options.i2c.burstMode == 1 || numBytesToWrite == 1)
            {
                status = I2Cx_WriteBytes((I2C_HandleTypeDef*)interface->handle, interface->options.i2c.address << 1, /* stm32 needs shifted value */
                                         regAdr, numBytesToWrite, interface->options.i2c.protocol, interface->options.writeTimeout, data);
            }
            else
            {
                for (uint16_t i = 0; (i < numBytesToWrite) && (status == HAL_OK); i++)
                {
                    status = I2Cx_WriteBytes((I2C_HandleTypeDef*)interface->handle, interface->options.i2c.address << 1, /* stm32 needs shifted value */
                                             regAdr + i, 1, interface->options.i2c.protocol, interface->options.writeTimeout, data + i);
                }
            }
#else
            status = HAL_ERROR;
#endif /* HAL_I2C_MODULE_ENABLED */
            break;
        }

        case WE_spi:
        {
#ifdef HAL_SPI_MODULE_ENABLED
            if (interface->options.spi.burstMode == 1 || numBytesToWrite == 1)
            {
                status = SPIx_WriteBytes((SPI_HandleTypeDef*)interface->handle, (GPIO_TypeDef*)interface->options.spi.chipSelectPort, interface->options.spi.chipSelectPin, regAdr, numBytesToWrite, interface->options.writeTimeout, data);
            }
            else
            {
                for (uint16_t i = 0; (i < numBytesToWrite) && (status == HAL_OK); i++)
                {
                    status = SPIx_WriteBytes((SPI_HandleTypeDef*)interface->handle, (GPIO_TypeDef*)interface->options.spi.chipSelectPort, interface->options.spi.chipSelectPin, regAdr + i, 1, interface->options.writeTimeout, data + i);
                }
            }
#else
            status = HAL_ERROR;
#endif /* HAL_SPI_MODULE_ENABLED */
            break;
        }

        default:
        {
            status = HAL_ERROR;
            break;
        }
    }

    return status == HAL_OK ? WE_SUCCESS : WE_FAIL;
}

/**
 * @brief Checks if the sensor interface is ready.
 * @param[in] interface Sensor interface
 * @return WE_SUCCESS if interface is ready, WE_FAIL if not.
 */
int8_t WE_isSensorInterfaceReady(WE_sensorInterface_t* interface)
{
    if ((NULL == interface) || (NULL == interface->handle))
    {
        return WE_FAIL;
    }

    switch (interface->interfaceType)
    {
        case WE_i2c:
        {
#ifdef HAL_I2C_MODULE_ENABLED
            return (HAL_OK == HAL_I2C_IsDeviceReady((I2C_HandleTypeDef*)interface->handle, interface->options.i2c.address << 1, 64, 5000)) ? WE_SUCCESS : WE_FAIL;
#else
            return WE_FAIL;
#endif
        }

        case WE_spi:
        {
#ifdef HAL_SPI_MODULE_ENABLED
            return WE_SUCCESS;
#else
            return WE_FAIL;
#endif
        }

        default:
        {
            return WE_FAIL;
        }
    }
}

#ifdef HAL_I2C_MODULE_ENABLED

/**
 * @brief Reads bytes from I2C
 * @param[in] handle I2C handle
 * @param[in] addr I2C address
 * @param[in] reg Register address
 * @param[in] numBytesToRead Number of bytes to read
 * @param[in] protocol I2C protocol
 * @param[in] timeout Timeout for read operation
 * @param[out] value Pointer to data buffer
 * @retval HAL status
 */
static HAL_StatusTypeDef I2Cx_ReadBytes(I2C_HandleTypeDef* handle, uint8_t addr, uint16_t reg, uint16_t numBytesToRead, WE_i2cProtocol_t protocol, uint16_t timeout, uint8_t* value)
{
    switch (protocol)
    {
        case WE_i2cProtocol_RegisterBased:
        {
            return HAL_I2C_Mem_Read(handle, addr, reg, I2C_MEMADD_SIZE_8BIT, value, numBytesToRead, timeout);
        }
        case WE_i2cProtocol_Raw:
        {
            return HAL_I2C_Master_Receive(handle, addr, value, numBytesToRead, timeout);
        }
        default:
        {
            return HAL_ERROR;
        }
    }
}

/**
 * @brief Writes bytes to I2C.
 * @param[in] handle I2C handle
 * @param[in] addr I2C address
 * @param[in] reg The target register address to write
 * @param[in] numBytesToWrite Number of bytes to write
 * @param[in] protocol I2C protocol
 * @param[in] timeout Timeout for write operation
 * @param[in] value The target register value to be written
 * @retval HAL status
 */
static HAL_StatusTypeDef I2Cx_WriteBytes(I2C_HandleTypeDef* handle, uint8_t addr, uint16_t reg, uint16_t numBytesToWrite, WE_i2cProtocol_t protocol, uint16_t timeout, uint8_t* value)
{
    switch (protocol)
    {
        case WE_i2cProtocol_RegisterBased:
        {
            return HAL_I2C_Mem_Write(handle, addr, reg, I2C_MEMADD_SIZE_8BIT, value, numBytesToWrite, timeout);
        }
        case WE_i2cProtocol_Raw:
        {
            return HAL_I2C_Master_Transmit(handle, addr, value, numBytesToWrite, timeout);
        }
        default:
        {
            return HAL_ERROR;
        }
    }
}

#endif /* HAL_I2C_MODULE_ENABLED */

/**
* @brief Delay function.
*
* @param[in] delay: Delay in milliseconds
*/
void WE_Delay(uint32_t delay) { HAL_Delay(delay); }

#ifdef HAL_SPI_MODULE_ENABLED
/**
 * @brief Reads bytes from SPI.
 * @param[in] handle SPI handle
 * @param[in] chipSelectPort Port of pin used for chip select
 * @param[in] chipSelectPin Pin used for chip select
 * @param[in] reg Register address
 * @param[in] numBytesToRead Number of bytes to read
 * @param[in] timeout Timeout for read operation
 * @param[out] value Pointer to data buffer
 * @retval HAL status
 */
static HAL_StatusTypeDef SPIx_ReadBytes(SPI_HandleTypeDef* handle, GPIO_TypeDef* chipSelectPort, uint16_t chipSelectPin, uint8_t reg, uint16_t numBytesToRead, uint16_t timeout, uint8_t* value)
{
    /* Do not touch CS while a DMA transfer or recovery owns the bus. */
    if (WE_isSpiBusBusy(handle))
    {
        return HAL_BUSY;
    }

    HAL_GPIO_WritePin(chipSelectPort, chipSelectPin, GPIO_PIN_RESET);
    /* Bit 7 has to be 0 for write and 1 for read operations */
    uint8_t header = reg | (1 << 7);

    HAL_StatusTypeDef status = HAL_SPI_Transmit(handle, &header, 1, timeout);
    if (status != HAL_OK)
    {
        HAL_GPIO_WritePin(chipSelectPort, chipSelectPin, GPIO_PIN_SET);
        return status;
    }
    status = HAL_SPI_Receive(handle, value, numBytesToRead, timeout);
    HAL_GPIO_WritePin(chipSelectPort, chipSelectPin, GPIO_PIN_SET);
    return status;
}

/**
 * @brief Writes bytes to SPI.
 * @param[in] handle SPI handle
 * @param[in] chipSelectPort Port of pin used for chip select
 * @param[in] chipSelectPin Pin used for chip select
 * @param[in] reg The target register address to write
 * @param[in] numBytesToWrite Number of bytes to write
 * @param[in] timeout Timeout for write operation
 * @param[in] value The target register value to be written
 * @retval HAL status
 */
static HAL_StatusTypeDef SPIx_WriteBytes(SPI_HandleTypeDef* handle, GPIO_TypeDef* chipSelectPort, uint16_t chipSelectPin, uint8_t reg, uint16_t numBytesToWrite, uint16_t timeout, uint8_t* value)
{
    /* Do not touch CS while a DMA transfer or recovery owns the bus. */
    if (WE_isSpiBusBusy(handle))
    {
        return HAL_BUSY;
    }

    HAL_GPIO_WritePin(chipSelectPort, chipSelectPin, GPIO_PIN_RESET);
    /* Bit 7 has to be 0 for write and 1 for read operations */
    uint8_t header = reg & ~(1 << 7);

    HAL_StatusTypeDef status = HAL_SPI_Transmit(handle, &header, 1, timeout);
    if (status != HAL_OK)
    {
        HAL_GPIO_WritePin(chipSelectPort, chipSelectPin, GPIO_PIN_SET);
        return status;
    }
    status = HAL_SPI_Transmit(handle, value, numBytesToWrite, timeout);
    HAL_GPIO_WritePin(chipSelectPort, chipSelectPin, GPIO_PIN_SET);
    return status;
}

/**
 * @brief Writes and reads bytes via SPI.
 * @param[in] handle SPI handle
 * @param[in] chipSelectPort Port of pin used for chip select
 * @param[in] chipSelectPin Pin used for chip select
 * @param[in] numBytes Number of bytes to write and read
 * @param[in] timeout Timeout for the SPI operation
 * @param[in] txData Pointer to transmit data buffer
 * @param[out] rxData Pointer to receive data buffer
 * @retval HAL status
 */
static HAL_StatusTypeDef SPIx_TransceiveBytes(SPI_HandleTypeDef* handle, GPIO_TypeDef* chipSelectPort, uint16_t chipSelectPin, uint16_t numBytes, uint16_t timeout, uint8_t* txData, uint8_t* rxData)
{
    /* Do not touch CS while a DMA transfer or recovery owns the bus. */
    if (WE_isSpiBusBusy(handle))
    {
        return HAL_BUSY;
    }

    HAL_StatusTypeDef status = HAL_OK;
    HAL_GPIO_WritePin(chipSelectPort, chipSelectPin, GPIO_PIN_RESET);

    status = HAL_SPI_TransmitReceive(handle, txData, rxData, numBytes, timeout);
    if (status != HAL_OK)
    {
        HAL_GPIO_WritePin(chipSelectPort, chipSelectPin, GPIO_PIN_SET);
        return status;
    }
    HAL_GPIO_WritePin(chipSelectPort, chipSelectPin, GPIO_PIN_SET);
    return status;
}

#endif /* HAL_SPI_MODULE_ENABLED */

/* Debug output functions */
void debugPrint(char _out[]) { HAL_UART_Transmit(&huart2, (uint8_t*)_out, strlen(_out), 10); }

void debugPrintln(char _out[])
{
    HAL_UART_Transmit(&huart2, (uint8_t*)_out, strlen(_out), 10);
    char newline[2] = "\r\n";
    HAL_UART_Transmit(&huart2, (uint8_t*)newline, 2, 10);
}
