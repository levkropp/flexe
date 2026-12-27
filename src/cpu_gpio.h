/* CPU GPIO port of the ESP32-S3 ("dedicated GPIO" in ESP-IDF): eight outputs
 * and eight inputs per core that the EE.*_GPIO_* instructions and the
 * GPIO_OUT user register access directly, routed by the GPIO matrix. */
#ifndef FLEXE_CPU_GPIO_H
#define FLEXE_CPU_GPIO_H

#include "gpio.h"
#include "xtensa.h"

#define FLEXE_CPU_GPIO_CHANNELS 8u
#define FLEXE_CPU_GPIO_CORES    2u
#define FLEXE_TARGET_EXTENSION_CPU_GPIO UINT32_C(0x4350474F) /* "CPGO" */

typedef struct {
    uint16_t output_signal[FLEXE_CPU_GPIO_CORES][FLEXE_CPU_GPIO_CHANNELS];
    uint16_t input_signal[FLEXE_CPU_GPIO_CORES][FLEXE_CPU_GPIO_CHANNELS];
} flexe_cpu_gpio_desc_t;

typedef struct flexe_cpu_gpio flexe_cpu_gpio_t;

/* Returns NULL when the target has no CPU GPIO port. */
flexe_cpu_gpio_t *flexe_cpu_gpio_create(const flexe_target_desc_t *target,
                                        flexe_gpio_t *gpio);
void flexe_cpu_gpio_destroy(flexe_cpu_gpio_t *port);

/* Bind each core's port and publish its current output levels. */
void flexe_cpu_gpio_attach_cpus(flexe_cpu_gpio_t *port, xtensa_cpu_t *cpu0,
                                xtensa_cpu_t *cpu1);

#endif /* FLEXE_CPU_GPIO_H */
