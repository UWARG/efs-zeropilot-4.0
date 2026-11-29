#include "uart_port_config.hpp"

ZP_Error uart_usart_init(Uart_Port_Config_t* port_config)
{
    port_config->huart->Instance = port_config->instance;
    port_config->huart->Init.BaudRate = port_config->BaudRate;
    port_config->huart->Init.WordLength = UART_WORDLENGTH_8B;
    port_config->huart->Init.StopBits = UART_STOPBITS_1;
    port_config->huart->Init.Parity = UART_PARITY_NONE;
    port_config->huart->Init.Mode = port_config->Mode;
    port_config->huart->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    port_config->huart->Init.OverSampling = UART_OVERSAMPLING_16;
    port_config->huart->Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    port_config->huart->Init.ClockPrescaler = UART_PRESCALER_DIV1;
    port_config->huart->AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

    if (HAL_UART_Init(port_config->huart) != HAL_OK) {
        return ZP_ERROR_NOT_READY;
    }
    if (HAL_UARTEx_SetTxFifoThreshold(port_config->huart, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK){
        return ZP_ERROR_CONFIG || ZP_ERROR_INVALID_ARG || ZP_ERROR_RESOURCE_UNAVAILABLE;
    }
    if (HAL_UARTEx_SetRxFifoThreshold(port_config->huart, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
    {
        return ZP_ERROR_CONFIG || ZP_ERROR_INVALID_ARG || ZP_ERROR_RESOURCE_UNAVAILABLE;
    }
    if (HAL_UARTEx_DisableFifoMode(port_config->huart) != HAL_OK)
    {
        return ZP_ERROR_NOT_READY || ZP_ERROR_BUSY;
    }
}
