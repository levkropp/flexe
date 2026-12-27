/* ESP32-S3 vector instructions (EE.*, LD.QR, ST.QR, MV.QR). */
#include "test_helpers.h"
#include "cpu_gpio.h"
#include "firmware_scan.h"
#include "gpio.h"
#include "guest_call.h"
#include "peripherals.h"
#include "pie.h"
#include "pie_silicon_vectors.h"
#include "savestate.h"
#include "target.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifndef _MSC_VER
#include <unistd.h>
#include "jit.h"
#endif

#define S3_CODE 0x40378000u
#define S3_DATA 0x3FCA0000u

static bool s3_setup(xtensa_cpu_t *cpu)
{
    const flexe_target_desc_t *s3 =
        flexe_target_by_id(FLEXE_TARGET_ESP32S3);
    xtensa_cpu_init_for_target(cpu, s3);
    cpu->mem = mem_create_for_target(s3);
    cpu->pc = S3_CODE;
    cpu->ps = 1u << 18;
    cpu->windowstart = 1u;
    cpu->cpenable = 0xFFu;
    cpu->running = true;
    return cpu->mem != NULL;
}

static uint32_t put_insn(xtensa_cpu_t *cpu, uint32_t addr, uint32_t insn)
{
    unsigned length = (insn & 0xEu) == 0xEu ? 4u : (insn & 8u) ? 2u : 3u;
    for (unsigned i = 0u; i < length; i++)
        mem_write8(cpu->mem, addr + i, (uint8_t)(insn >> (8u * i)));
    return addr + length;
}

/* ===== Replay of the board measurements ===== */

/* State words: 0 a2-a11, 10 SAR, 11 SAR_BYTE, 12 FFT_BIT_WIDTH, 13 ACCX,
 * 15 QACC_H, 20 QACC_L, 25 UA_STATE, 29 GPIO_OUT, 32 Q0-Q7, 64 F0-F15 and
 * 80 memory, which a2 and a3 point into. */
#define STATE_WORDS 160u
#define STATE_MEMORY 80u

static uint32_t random_state;

static uint32_t next_random(void)
{
    random_state ^= random_state << 13;
    random_state ^= random_state >> 17;
    random_state ^= random_state << 5;
    return random_state * 2654435761u;
}

static uint32_t next_value(void)
{
    static const uint32_t edge[] = {
        0, 1, 0xFFFFFFFFu, 0x80000000u, 0x7FFFFFFFu, 0x80008000u,
        0x7FFF7FFFu, 0x7F7F7F7Fu, 0x80808080u, 0x00FF00FFu, 0xFF00FF00u,
        0x0000FFFFu, 0x8000u, 0x7FFFu, 0x80u, 0x7F80807Fu,
    };
    uint32_t kind = next_random() >> 28;
    if (kind < 4u) return edge[next_random() >> 28];
    if (kind < 6u) {
        uint32_t value = next_random();
        return value >> (next_random() >> 27);
    }
    if (kind < 7u) return next_random() & 0x000F000Fu;
    if (kind < 8u) return next_random() & 0x07070707u;
    return next_random();
}

static void build_state(uint32_t *st, unsigned number, unsigned round,
                        bool indexed)
{
    static const uint16_t extreme[] = {
        0x8000, 0x8000, 0x7FFF, 0, 0xFFFF, 1, 0x8000, 0x8001,
    };
    uint32_t memory = PIE_SILICON_STATE + STATE_MEMORY * 4u;
    random_state = (0x9E3779B9u + PIE_SILICON_SEED * 0x1000193u) *
                       (uint32_t)(number + 1u) ^
                   (uint32_t)(round + 1u) * 0x85EBCA6Bu;
    if (!random_state) random_state = 1u;
    memset(st, 0, STATE_WORDS * sizeof(*st));
    st[0] = memory + 128u + (next_random() >> 28);
    st[1] = memory + 128u + (next_random() >> 28);
    for (unsigned i = 2u; i < 10u; i++) st[i] = next_value();
    if (next_random() & 1u) st[2] = next_random() & 63u;
    st[10] = (next_random() & 3u) ? 31u : 63u;
    st[10] &= next_random();
    st[11] = next_random() & 15u;
    st[12] = next_random() & 15u;
    st[13] = next_value();
    st[14] = next_value() & 0xFFu;
    for (unsigned i = 15u; i < 29u; i++) st[i] = next_value();
    st[29] = next_random() & 0xFFu;
    if (!(next_random() & 3u))
        for (unsigned i = 15u; i < 25u; i++)
            st[i] = (next_random() & 1u) ? 0u : 0xFFFFFFFFu;
    for (unsigned i = 32u; i < 64u; i++) st[i] = next_value();
    for (unsigned i = 64u; i < 80u; i++) st[i] = next_random();
    for (unsigned i = 80u; i < 152u; i++) st[i] = next_value();
    if (!(next_random() & 7u))
        for (unsigned i = 32u; i < 64u; i++)
            st[i] = (next_random() & 1u) ? 0x7FFF7FFFu : 0x80008000u;
    if (!(next_random() & 3u)) {
        for (unsigned i = 32u; i < 64u; i++) {
            uint32_t low = extreme[next_random() >> 29];
            st[i] = low | (uint32_t)extreme[next_random() >> 29] << 16;
        }
        if (next_random() & 1u) st[10] = next_random() & 31u;
    }
    if (!(next_random() & 15u))
        for (unsigned i = 32u; i < 64u; i += 1u + (next_random() & 1u))
            st[i] = 0u;
    if (indexed) /* EE.LDXQ.32 and EE.STXQ.32 index memory with Q7 */
        for (unsigned i = 60u; i < 64u; i++) st[i] &= 0x00070007u;
}

/* State word that holds each PIE user register. */
static unsigned user_register_word(int ur)
{
    return ur < 2 ? 13u + (unsigned)ur : ur < 12 ? 13u + (unsigned)ur :
           ur == 12 ? 29u : ur == 13 ? 11u : ur == 14 ? 12u :
           25u + (unsigned)(ur - 15);
}

static void load_state(xtensa_cpu_t *cpu, const uint32_t *st)
{
    for (int i = 0; i < 10; i++) ar_write(cpu, i + 2, st[i]);
    cpu->sar = st[10];
    for (int ur = 0; ur <= XT_UR_PIE_LAST; ur++)
        xtensa_pie_wur(cpu, ur, st[user_register_word(ur)]);
    memcpy(cpu->pie.q, &st[32], sizeof(cpu->pie.q));
    memcpy(cpu->fr, &st[64], sizeof(cpu->fr));
    for (unsigned i = STATE_MEMORY; i < STATE_WORDS; i++)
        mem_write32(cpu->mem, PIE_SILICON_STATE + i * 4u, st[i]);
}

static void save_state(xtensa_cpu_t *cpu, uint32_t *st)
{
    for (int i = 0; i < 10; i++) st[i] = ar_read(cpu, i + 2);
    st[10] = cpu->sar;
    for (int ur = 0; ur <= XT_UR_PIE_LAST; ur++)
        st[user_register_word(ur)] = xtensa_pie_rur(cpu, ur);
    memcpy(&st[32], cpu->pie.q, sizeof(cpu->pie.q));
    memcpy(&st[64], cpu->fr, sizeof(cpu->fr));
    for (unsigned i = STATE_MEMORY; i < STATE_WORDS; i++)
        st[i] = mem_read32(cpu->mem, PIE_SILICON_STATE + i * 4u);
}

TEST(pie_results_match_silicon)
{
    xtensa_cpu_t cpu;
    ASSERT_TRUE(s3_setup(&cpu));
    for (size_t n = 0; n < sizeof(pie_silicon) / sizeof(pie_silicon[0]); n++) {
        uint32_t insn = pie_silicon[n].insn, st[STATE_WORDS];
        uint32_t next = put_insn(&cpu, S3_CODE, insn);
        char text[96];
        xtensa_disasm(&cpu, S3_CODE, text, sizeof(text));
        bool indexed = !strncmp(text, "ee.ldxq", 7) ||
                       !strncmp(text, "ee.stxq", 7);
        uint32_t hash = 2166136261u;
        for (unsigned round = 0; round < PIE_SILICON_ROUNDS; round++) {
            build_state(st, pie_silicon[n].number, round, indexed);
            load_state(&cpu, st);
            cpu.pc = S3_CODE;
            xtensa_step(&cpu);
            save_state(&cpu, st);
            for (unsigned i = 0; i < STATE_WORDS; i++) {
                hash = (hash ^ st[i]) * 16777619u;
                hash ^= hash >> 15;
            }
        }
        if (cpu.pc != next || hash != pie_silicon[n].hash)
            fprintf(stderr, "  %s\n", text);
        ASSERT_EQ(cpu.pc, next);
        ASSERT_EQ(hash, pie_silicon[n].hash);
    }
    mem_destroy(cpu.mem);
}

/* ===== Coprocessor enables ===== */

static int step_cause(xtensa_cpu_t *cpu, uint32_t insn)
{
    put_insn(cpu, S3_CODE, insn);
    cpu->pc = S3_CODE;
    cpu->ps = 1u << 18;
    cpu->exccause = 0xFFu;
    cpu->epc[0] = 0u;
    cpu->exception = false;
    cpu->running = true;
    xtensa_step(cpu);
    if (cpu->exccause != 0xFFu) ASSERT_EQ(cpu->epc[0], S3_CODE);
    return cpu->exccause == 0xFFu ? -1 : (int)cpu->exccause;
}

TEST(pie_coprocessor_faults_match_silicon)
{
    xtensa_cpu_t cpu;
    ASSERT_TRUE(s3_setup(&cpu));
    ar_write(&cpu, 2, S3_DATA);
    ar_write(&cpu, 3, S3_DATA);
    cpu.cpenable = 0u;
    cpu.coprocessor_faults = true;
    for (size_t n = 0; n < sizeof(pie_silicon) / sizeof(pie_silicon[0]); n++) {
        unsigned needed = pie_silicon[n].coprocessors;
        int expected = needed == 8u ? 35 : needed == 1u ? 32 : -1;
        int cause = step_cause(&cpu, pie_silicon[n].insn);
        if (cause != expected)
            fprintf(stderr, "  insn 0x%08X\n", pie_silicon[n].insn);
        ASSERT_EQ(cause, expected);
    }
    mem_destroy(cpu.mem);
}

/* ===== Decoding ===== */

TEST(pie_decodes_and_disassembles)
{
    static const struct { uint32_t insn; unsigned length; const char *text; }
    cases[] = {
        { 0xF080512Eu, 4u,
          "ee.vmulas.s16.accx.ld.ip\tq0, a2, 16, q1, q3" },
        { 0xCD76F4u, 3u, "ee.srcmb.s16.qacc\tq0, a15, 1" },
        { 0x8D2434u, 3u, "ee.vld.128.xp\tq0, a3, a4" },
        { 0x8A01A4u, 3u, "ee.vst.128.ip\tq0, a10, 16" },
        { 0x7E5324u, 3u, "ee.srs.accx\ta3, a2, 1" },
    };
    xtensa_cpu_t cpu;
    ASSERT_TRUE(s3_setup(&cpu));
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        char text[96];
        put_insn(&cpu, S3_CODE, cases[i].insn);
        ASSERT_EQ(xtensa_disasm(&cpu, S3_CODE, text, sizeof(text)),
                  cases[i].length);
        if (strcmp(text, cases[i].text))
            fprintf(stderr, "  got \"%s\"\n", text);
        ASSERT_TRUE(strcmp(text, cases[i].text) == 0);
    }

    /* Undefined encodings raise IllegalInstruction instead of being skipped
     * or split into shorter ones, as all 300 tried on an ESP32-S3 did. */
    static const uint32_t undefined[] = {
        0xF6CED90Eu, 0xF729B4CFu, 0xE779C47Fu, 0xFDB17F5Eu,
        0xE05004u, 0xFF4A04u, 0xB05714u, 0xBFDD44u,
    };
    for (size_t i = 0; i < sizeof(undefined) / sizeof(undefined[0]); i++)
        ASSERT_EQ(step_cause(&cpu, undefined[i]), EXCCAUSE_ILLEGAL);
    mem_destroy(cpu.mem);

    /* The ESP32 has neither the unit nor 4-byte instructions. */
    setup(&cpu);
    ASSERT_FALSE(cpu.has_pie);
    put_insn(&cpu, BASE, 0xF080512Eu);
    cpu.pc = BASE;
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.pc, BASE + 2u);
    teardown(&cpu);
}

TEST(pie_four_byte_fetch_crosses_pages)
{
    xtensa_cpu_t cpu;
    ASSERT_TRUE(s3_setup(&cpu));
    for (uint32_t before = 1u; before < 4u; before++) {
        uint32_t pc = S3_CODE + 0x1000u - before;
        put_insn(&cpu, pc, 0xF080512Eu);
        ar_write(&cpu, 2, S3_DATA + 0x200u);
        mem_write32(cpu.mem, S3_DATA + 0x200u, 0x1234u + before);
        cpu.pc = pc;
        xtensa_step(&cpu);
        ASSERT_EQ(cpu.pc, pc + 4u);
        ASSERT_EQ(cpu.pie.q[0].u32[0], 0x1234u + before);
        ASSERT_EQ(ar_read(&cpu, 2), S3_DATA + 0x210u);
    }
    mem_destroy(cpu.mem);
}

TEST(pie_operands_raise_window_overflow)
{
    static const struct { uint32_t insn; unsigned need; } cases[] = {
        { 0xF080512Eu, 0u }, /* ee.vmulas.s16.accx.ld.ip q0, a2, ... */
        { 0x8D2434u, 1u },   /* ee.vld.128.xp q0, a3, a4 */
        { 0x8A01A4u, 2u },   /* ee.vst.128.ip q0, a10, 16 */
        { 0xCD76F4u, 3u },   /* ee.srcmb.s16.qacc q0, a15, 1 */
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
        ASSERT_EQ(xtensa_pie_window_need(
                      cases[i].insn,
                      (cases[i].insn & 0xEu) == 0xEu ? 4 : 3),
                  cases[i].need);

    xtensa_cpu_t cpu;
    ASSERT_TRUE(s3_setup(&cpu));
    cpu.real_window_vectors = true;
    cpu.vecbase = S3_CODE + 0x4000u;
    seed_canonical_window_vectors(&cpu, cpu.vecbase);
    ar_write(&cpu, 3, (1u << 0) | (1u << 2) | (1u << 4));
    uint32_t next = put_insn(&cpu, S3_CODE, 0x134930u); /* wsr.windowstart a3 */
    put_insn(&cpu, next, 0x8A01A4u);
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.pc, next);
    xtensa_step(&cpu); /* a10 belongs to the live window two quads up */
    ASSERT_EQ(cpu.epc[0], next);
    ASSERT_TRUE(XT_PS_EXCM(cpu.ps));
    ASSERT_EQ(cpu.pc, cpu.vecbase + VECOFS_WINDOW_OVERFLOW8);
    mem_destroy(cpu.mem);
}

TEST(firmware_scan_steps_over_four_byte_instructions)
{
    xtensa_cpu_t cpu;
    ASSERT_TRUE(s3_setup(&cpu));
    /* EE.VMULAS.S16.ACCX.LD.IP then NOP.N: a scan that split the first one
     * would end inside the second. */
    put_insn(&cpu, put_insn(&cpu, S3_CODE, 0xF080512Eu), 0xF03Du);
    ASSERT_TRUE(firmware_xtensa_crc32_matches(cpu.mem, S3_CODE, 6u,
                                              0x06DF5CD7u));
    ASSERT_FALSE(firmware_xtensa_crc32_matches(cpu.mem, S3_CODE, 5u, 0u));
    mem_destroy(cpu.mem);
}

/* ===== State ownership ===== */

static void fill_pie(xtensa_cpu_t *cpu, uint8_t seed)
{
    for (unsigned i = 0; i < 8u; i++)
        memset(&cpu->pie.q[i], seed + (int)i, sizeof(cpu->pie.q[i]));
    memset(&cpu->pie.ua_state, seed ^ 0x55, sizeof(cpu->pie.ua_state));
    memset(cpu->pie.qacc, seed ^ 0xAA, sizeof(cpu->pie.qacc));
    cpu->pie.accx = UINT64_C(0x8000000000) | seed;
    cpu->pie.sar_byte = seed & 15u;
    cpu->pie.fft_bit_width = (seed >> 4) & 15u;
}

TEST(guest_call_preserves_vector_state)
{
    xtensa_cpu_t cpu;
    ASSERT_TRUE(s3_setup(&cpu));
    uint32_t pc = put_insn(&cpu, S3_CODE, 0x004136u); /* entry a1, 32 */
    pc = put_insn(&cpu, pc, 0xDDFFA4u);               /* ee.zero.q q3 */
    put_insn(&cpu, pc, 0xF01Du);                      /* retw.n */
    cpu.pc = S3_CODE + 0x100u;
    cpu.vecbase = S3_CODE + 0x4000u;
    seed_canonical_window_vectors(&cpu, cpu.vecbase);
    fill_pie(&cpu, 0x37);
    /* The call borrows a task that does not own the coprocessor. Taking the
     * lazy-switch exception here would hand the registers to it. */
    cpu.coprocessor_faults = true;
    cpu.cpenable = 0u;
    ASSERT_EQ(guest_call8(&cpu, S3_CODE, NULL, 0u, 100u, NULL), 0);
    ASSERT_EQ(cpu.cpenable, 0u);
    ASSERT_EQ(cpu.pie.q[3].u32[0], 0x3A3A3A3Au);
    ASSERT_EQ(cpu.pie.q[3].u32[3], 0x3A3A3A3Au);
    mem_destroy(cpu.mem);
}

/* Fast GPIO instructions drive pads through the GPIO matrix, per core. */
TEST(cpu_gpio_port_routes_through_the_matrix)
{
    const flexe_target_desc_t *s3 =
        flexe_target_by_id(FLEXE_TARGET_ESP32S3);
    const flexe_cpu_gpio_desc_t *desc =
        flexe_target_extension(s3, FLEXE_TARGET_EXTENSION_CPU_GPIO);
    ASSERT_TRUE(desc != NULL);
    ASSERT_TRUE(flexe_target_extension(
                    flexe_target_by_id(FLEXE_TARGET_ESP32),
                    FLEXE_TARGET_EXTENSION_CPU_GPIO) == NULL);
    xtensa_cpu_t core[2];
    ASSERT_TRUE(s3_setup(&core[0]));
    core[1] = core[0];
    core[1].core_id = 1;
    esp32_periph_t *periph = periph_create(core[0].mem);
    ASSERT_TRUE(periph != NULL);
    if (!desc || !periph) return;
    periph_attach_cpus(periph, &core[0], &core[1]);

    const uint32_t gpio = s3->gpio.base;
    for (unsigned i = 0; i < 2u; i++) {
        /* Channel 3 drives pad 4 + i, and channel 2 reads it back. */
        unsigned pin = 4u + i;
        mem_write32(core[0].mem, gpio + 0x554u + pin * 4u,
                    desc->output_signal[i][3]);
        mem_write32(core[0].mem, gpio + 0x154u +
                    desc->input_signal[i][2] * 4u, pin | (1u << 7));
        mem_write32(core[0].mem, s3->io_mux.base +
                    s3->io_mux.gpio_register_offset[pin],
                    s3->io_mux.input_enable_mask |
                    (1u << s3->io_mux.function_shift));
    }
    for (unsigned i = 0; i < 2u; i++) {
        int pin = 4 + (int)i, other = 5 - (int)i;
        ASSERT_EQ(periph_gpio_pin_level(periph, pin), 0);
        ASSERT_EQ(step_cause(&core[i], 0x754094u), -1); /* set 9 */
        ASSERT_EQ(core[i].pie.gpio_out, 9u);
        ASSERT_EQ(periph_gpio_pin_level(periph, pin), 1);
        ASSERT_EQ(periph_gpio_pin_level(periph, other), 0);
        ASSERT_EQ(step_cause(&core[i], 0x764014u), -1); /* clear 1 */
        ASSERT_EQ(periph_gpio_pin_level(periph, pin), 1);
        ASSERT_EQ(step_cause(&core[i], 0x650854u), -1); /* get a5 */
        ASSERT_EQ(ar_read(&core[i], 5), 1u << 2);
        ar_write(&core[i], 5, 0u);
        ASSERT_EQ(step_cause(&core[i], 0xF30C50u), -1); /* wur.gpio_out a5 */
        ASSERT_EQ(periph_gpio_pin_level(periph, pin), 0);
        ASSERT_EQ(step_cause(&core[i], 0x650854u), -1);
        ASSERT_EQ(ar_read(&core[i], 5), 0u);
    }
    periph_destroy(periph);
    mem_destroy(core[0].mem);
}

#ifndef _MSC_VER
TEST(savestate_round_trips_vector_state)
{
    char path[] = "/tmp/flexe-pie-savestate-XXXXXX";
    int fd = mkstemp(path);
    ASSERT_TRUE(fd >= 0);
    close(fd);
    xtensa_cpu_t saved, restored;
    ASSERT_TRUE(s3_setup(&saved));
    ASSERT_TRUE(s3_setup(&restored));
    fill_pie(&saved, 0x42);
    ASSERT_EQ(savestate_save(&saved, NULL, path, "pie-unit"), 0);
    ASSERT_EQ(savestate_restore(&restored, NULL, path), 0);
    ASSERT_EQ(memcmp(&saved.pie, &restored.pie, sizeof(saved.pie)), 0);
    unlink(path);
    mem_destroy(saved.mem);
    mem_destroy(restored.mem);
}

/* Translated blocks hand vector instructions and user registers to the
 * interpreter and must continue correctly after them. */
TEST(jit_runs_vector_loops_like_the_interpreter)
{
    static const uint32_t loop[] = {
        0x01C662u,   /* addi a6, a6, 1 */
        0xF30060u,   /* wur.accx_0 a6 */
        0xF088412Eu, /* ee.vmulas.s16.accx.ld.ip q1, a2, 16, q1, q1 */
        0xE37000u,   /* rur.accx_0 a7 */
        0x808870u,   /* add a8, a8, a7 */
        0xFFC992u,   /* addi a9, a9, -1 */
        0xFE9956u,   /* bnez a9, loop */
        0xFFFF06u,   /* j . */
    };
    enum { TRIPS = 400, STEPS = TRIPS * 7 };
    xtensa_cpu_t cpu[2];
    for (unsigned n = 0; n < 2u; n++) {
        ASSERT_TRUE(s3_setup(&cpu[n]));
        uint32_t pc = S3_CODE;
        for (size_t i = 0; i < sizeof(loop) / sizeof(loop[0]); i++)
            pc = put_insn(&cpu[n], pc, loop[i]);
        for (uint32_t i = 0; i < TRIPS * 4u; i++)
            mem_write32(cpu[n].mem, S3_DATA + i * 4u, i * 0x9E3779B1u);
        ar_write(&cpu[n], 2, S3_DATA);
        ar_write(&cpu[n], 9, TRIPS);
        cpu[n]._pc_written = true;
    }
    for (int i = 0; i < STEPS; i++) xtensa_step(&cpu[0]);
    jit_state_t *jit = jit_init();
    ASSERT_TRUE(jit != NULL);
    jit_install_hook(jit, &cpu[1]);
    /* Batch ends are where the translator samples for hot code. */
    for (int ran = 0; ran < STEPS;)
        ran += jit_run(jit, &cpu[1], STEPS - ran < 25 ? STEPS - ran : 25);
    ASSERT_EQ(cpu[0].pc, S3_CODE + 22u);
    ASSERT_EQ(cpu[1].pc, cpu[0].pc);
    ASSERT_TRUE(ar_read(&cpu[0], 8) != 0u);
    for (int i = 2; i < 10; i++)
        ASSERT_EQ(ar_read(&cpu[1], i), ar_read(&cpu[0], i));
    ASSERT_EQ(memcmp(&cpu[0].pie, &cpu[1].pie, sizeof(cpu[0].pie)), 0);
    ASSERT_TRUE(jit_get_stats(jit)->blocks_compiled > 0u);
    jit_destroy(jit);
    mem_destroy(cpu[0].mem);
    mem_destroy(cpu[1].mem);
}
#endif

void run_pie_tests(void)
{
    TEST_SUITE("pie");
    RUN_TEST(pie_results_match_silicon);
    RUN_TEST(pie_coprocessor_faults_match_silicon);
    RUN_TEST(pie_decodes_and_disassembles);
    RUN_TEST(pie_four_byte_fetch_crosses_pages);
    RUN_TEST(pie_operands_raise_window_overflow);
    RUN_TEST(firmware_scan_steps_over_four_byte_instructions);
    RUN_TEST(guest_call_preserves_vector_state);
    RUN_TEST(cpu_gpio_port_routes_through_the_matrix);
#ifndef _MSC_VER
    RUN_TEST(savestate_round_trips_vector_state);
    RUN_TEST(jit_runs_vector_loops_like_the_interpreter);
#endif
}
