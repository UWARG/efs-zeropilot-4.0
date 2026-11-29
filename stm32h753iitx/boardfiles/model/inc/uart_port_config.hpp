#pragma once

#include "stm32h7xx_hal.h"
#include "stm32h753xx.h"
#include "zp_error.h"

typedef struct {
    UART_HandleTypeDef* huart;
    USART_TypeDef* instance;
    uint32_t BaudRate;
    uint32_t Mode;
} Uart_Port_Config_t;

ZP_Error uart_usart_init(Uart_Port_Config_t* port_config);