#ifndef DUE_COMPAT_H
#define DUE_COMPAT_H
/* Small C boundary around the Arduino C++ runtime. Not an STM32 HAL port. */
#include <stdint.h>
#include <sam.h>
/* The Due core's old CMSIS omits the Cortex-M3 DWT register declaration. */
#ifndef DWT
typedef struct { volatile uint32_t CTRL, CYCCNT; } DueDwtRegisters;
#define DWT ((DueDwtRegisters *)0xe0001000u)
#define DWT_CTRL_CYCCNTENA_Msk 1u
#endif
#define GPIO_PIN_RESET 0
#define GPIO_PIN_SET 1
void HAL_Init(void);
uint32_t HAL_GetTick(void);
int HAL_GPIO_ReadPin(unsigned port, unsigned pin);
void HAL_GPIO_WritePin(unsigned port, unsigned pin, int value);
void DueTransportInit(void);
void DueTransportPoll(void);
uint8_t DueCliTransmit(uint8_t *data, uint16_t len);
int DueMonitorTransmit(const uint8_t *data, uint16_t len);
int DueServoMain(void);
#endif
