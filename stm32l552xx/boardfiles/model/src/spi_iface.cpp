#include "spi_iface.hpp"

ISpi *ISpi::deviceList = nullptr;

ISpi::ISpi(GPIO_TypeDef *csGPIOPort, uint16_t csGPIOPin, SPI_HandleTypeDef *hspi):
	csGPIOPort(csGPIOPort),
	csGPIOPin(csGPIOPin), 
	hspi(hspi) {}

ZP_Error ISpi::csLow() {
	if (csGPIOPort == nullptr) return ZP_ERROR_NULLPTR; 
	if (csGPIOPin == 0) return ZP_ERROR_INVALID_ARG;
	HAL_GPIO_WritePin(csGPIOPort, csGPIOPin, GPIO_PIN_RESET);
	return ZP_ERROR_OK;
}

ZP_Error ISpi::csHigh() {
	if (csGPIOPort == nullptr) return ZP_ERROR_NULLPTR;
	if (csGPIOPin == 0) return ZP_ERROR_INVALID_ARG;
	HAL_GPIO_WritePin(csGPIOPort, csGPIOPin, GPIO_PIN_SET);
	return ZP_ERROR_OK;
}

ZP_Error ISpi::transmit(uint8_t *txBuf, uint16_t size, uint32_t timeout) {
	if (txBuf == nullptr || hspi == nullptr) return ZP_ERROR_NULLPTR;

	ZP_Error csErr = csLow();
	if (csErr != ZP_ERROR_OK) return csErr;
	HAL_StatusTypeDef status = HAL_SPI_Transmit(hspi, txBuf, size, timeout);
	csErr = csHigh();
	if (csErr != ZP_ERROR_OK) return csErr;

	return halToZpError(status, hspi->ErrorCode);
}

ZP_Error ISpi::transceive(uint8_t *txBuf, uint8_t *rxBuf, uint16_t size, uint32_t timeout) {
	if (txBuf == nullptr || rxBuf == nullptr || hspi == nullptr) return ZP_ERROR_NULLPTR;

	ZP_Error csErr = csLow();
	if (csErr != ZP_ERROR_OK) return csErr;
	HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(hspi, txBuf, rxBuf, size, timeout);
	csErr = csHigh();
	if (csErr != ZP_ERROR_OK) return csErr;

	return halToZpError(status, hspi->ErrorCode);
}

ZP_Error ISpi::transceiveDMA(uint8_t *txBuf, uint8_t *rxBuf, uint16_t size) {
	if (txBuf == nullptr || rxBuf == nullptr || hspi == nullptr) return ZP_ERROR_NULLPTR;
	if (!callback) return ZP_ERROR_NOT_READY;
	// Check before csLow so two devices on the same bus are never selected together
	if (hspi->State != HAL_SPI_STATE_READY) return ZP_ERROR_EXT_API | ZP_ERROR_BUSY;

	ZP_Error csErr = csLow();
	if (csErr != ZP_ERROR_OK) return csErr;
	dmaActive = true;
	HAL_StatusTypeDef status = HAL_SPI_TransmitReceive_DMA(hspi, txBuf, rxBuf, size);
	if (status != HAL_OK) {
		dmaActive = false;
		csErr = csHigh();
		if (csErr != ZP_ERROR_OK) return csErr;
	}

	return halToZpError(status, hspi->ErrorCode);
}

ZP_Error ISpi::registerCallback(SpiCallback_t newCallback) {
	if (hspi == nullptr || !newCallback) return ZP_ERROR_NULLPTR;

	if (HAL_SPI_RegisterCallback(hspi, HAL_SPI_TX_RX_COMPLETE_CB_ID, txRxCpltHandler) != HAL_OK ||
		HAL_SPI_RegisterCallback(hspi, HAL_SPI_ERROR_CB_ID, errorHandler) != HAL_OK) {
		return ZP_ERROR_EXT_API | ZP_ERROR_FAIL;
	}

	// Only add to the list on the first registration
	if (!callback) {
		nextDevice = deviceList;
		deviceList = this;
	}
	callback = newCallback;
	return ZP_ERROR_OK;
}

void ISpi::txRxCpltHandler(SPI_HandleTypeDef *hspi) {
	finishTransfer(hspi, ZP_ERROR_OK);
}

void ISpi::errorHandler(SPI_HandleTypeDef *hspi) {
	finishTransfer(hspi, halToZpError(HAL_ERROR, hspi->ErrorCode));
}

void ISpi::finishTransfer(SPI_HandleTypeDef *hspi, ZP_Error status) {
	// HAL only reports which bus finished, dmaActive tells which device was using it
	for (ISpi *device = deviceList; device != nullptr; device = device->nextDevice) {
		if (device->hspi == hspi && device->dmaActive) {
			// Clear first, the callback may start another transfer
			device->dmaActive = false;
			status |= device->csHigh();
			device->callback(status);
			return;
		}
	}
}