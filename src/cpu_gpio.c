#include "cpu_gpio.h"

#include <stdlib.h>

#include "target.h"

typedef struct {
    const uint16_t *output_signal;
    const uint16_t *input_signal;
    flexe_gpio_t *gpio;
    xtensa_cpu_t *cpu;
} cpu_gpio_core_t;

struct flexe_cpu_gpio {
    cpu_gpio_core_t core[FLEXE_CPU_GPIO_CORES];
};

static void cpu_gpio_output(void *ctx, uint32_t levels, uint32_t changed)
{
    cpu_gpio_core_t *core = ctx;
    for (unsigned channel = 0u; channel < FLEXE_CPU_GPIO_CHANNELS; channel++)
        if ((changed >> channel) & 1u)
            flexe_gpio_drive_output_signal(core->gpio,
                                           core->output_signal[channel],
                                           (levels >> channel) & 1u, 1);
}

static uint32_t cpu_gpio_input(void *ctx)
{
    const cpu_gpio_core_t *core = ctx;
    uint32_t levels = 0u;
    for (unsigned channel = 0u; channel < FLEXE_CPU_GPIO_CHANNELS; channel++)
        if (flexe_gpio_input_signal_level(core->gpio,
                                          core->input_signal[channel]) > 0)
            levels |= 1u << channel;
    return levels;
}

static void cpu_gpio_bind(cpu_gpio_core_t *core, xtensa_cpu_t *cpu)
{
    if (core->cpu && core->cpu != cpu &&
        core->cpu->cpu_gpio_ctx == core) {
        core->cpu->cpu_gpio_out = NULL;
        core->cpu->cpu_gpio_in = NULL;
        core->cpu->cpu_gpio_ctx = NULL;
    }
    core->cpu = cpu;
    if (!cpu) return;
    cpu->cpu_gpio_out = cpu_gpio_output;
    cpu->cpu_gpio_in = cpu_gpio_input;
    cpu->cpu_gpio_ctx = core;
    cpu_gpio_output(core, cpu->pie.gpio_out, 0xFFu);
}

flexe_cpu_gpio_t *flexe_cpu_gpio_create(const flexe_target_desc_t *target,
                                        flexe_gpio_t *gpio)
{
    const flexe_cpu_gpio_desc_t *desc =
        flexe_target_extension(target, FLEXE_TARGET_EXTENSION_CPU_GPIO);
    if (!desc || !gpio) return NULL;
    flexe_cpu_gpio_t *port = calloc(1u, sizeof(*port));
    if (!port) return NULL;
    for (unsigned i = 0u; i < FLEXE_CPU_GPIO_CORES; i++) {
        port->core[i].output_signal = desc->output_signal[i];
        port->core[i].input_signal = desc->input_signal[i];
        port->core[i].gpio = gpio;
        for (unsigned channel = 0u; channel < FLEXE_CPU_GPIO_CHANNELS;
             channel++) {
            flexe_gpio_set_output_signal_modeled(
                gpio, desc->output_signal[i][channel]);
            flexe_gpio_drive_output_signal(
                gpio, desc->output_signal[i][channel], 0, 1);
        }
    }
    return port;
}

void flexe_cpu_gpio_destroy(flexe_cpu_gpio_t *port)
{
    free(port);
}

void flexe_cpu_gpio_attach_cpus(flexe_cpu_gpio_t *port, xtensa_cpu_t *cpu0,
                                xtensa_cpu_t *cpu1)
{
    if (!port) return;
    cpu_gpio_bind(&port->core[0], cpu0);
    cpu_gpio_bind(&port->core[1], cpu1);
}
