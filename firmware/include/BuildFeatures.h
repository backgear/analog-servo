#ifndef BUILD_FEATURES_H
#define BUILD_FEATURES_H

/* Flash capacity, not MCU family, decides whether tuning, excitation, and
 * the second CLI transport are available. Keep this header HAL-independent
 * so standalone modules and the coordinator use the same feature policy. */
#if defined(STM32F103xB) && !defined(FLASH_IS_SCARCE)
#ifndef ANALOG_SERVO_HAS_AUTOTUNE
#define ANALOG_SERVO_HAS_AUTOTUNE
#endif
#ifndef ANALOG_SERVO_HAS_UART
#define ANALOG_SERVO_HAS_UART
#endif
#ifndef ANALOG_SERVO_HAS_EXCITATION
#define ANALOG_SERVO_HAS_EXCITATION
#endif
#endif

#if defined(FLASH_IS_SCARCE) && \
    (defined(ANALOG_SERVO_HAS_AUTOTUNE) || defined(ANALOG_SERVO_HAS_UART) || \
     defined(ANALOG_SERVO_HAS_EXCITATION))
#error "FLASH_IS_SCARCE excludes autotune/RLS, excitation, and the UART CLI"
#endif

#endif
