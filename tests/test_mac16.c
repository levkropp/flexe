/*
 * Tests for MAC16 multiply-accumulate instructions.
 *
 * Instruction words are GNU as output for the ESP32, written out rather than
 * built from fields so the tests cannot share a decoding mistake with the
 * emulator. Expected results follow the ISA and were checked against QEMU.
 */
#include "test_helpers.h"
#include <string.h>

typedef struct {
    const char *text;
    uint32_t insn;
    uint32_t acclo, acchi; /* expected; acchi is the stored eight bits */
} mac16_case_t;

/* a2 = 0x0003FFFE (h 3, l -2), a3 = 0x00050007 (h 5, l 7)
 * m0 = 0x000B000D, m1 = 0xFFFF0011, m2 = 0x00130017, m3 = 0x001D001F
 * ACC starts at 100. */
static void mac16_setup(xtensa_cpu_t *cpu) {
    setup(cpu);
    ar_write(cpu, 2, 0x0003FFFEu);
    ar_write(cpu, 3, 0x00050007u);
    cpu->mr[0] = 0x000B000Du;
    cpu->mr[1] = 0xFFFF0011u;
    cpu->mr[2] = 0x00130017u;
    cpu->mr[3] = 0x001D001Fu;
    cpu->acclo = 100;
    cpu->acchi = 0;
}

TEST(exec_mac16_operands_and_halves) {
    static const mac16_case_t cases[] = {
        {"umul.aa.ll\ta2, a3", 0x700234, 0xFFFEu * 7u, 0x00},
        {"mul.aa.ll\ta2, a3",  0x740234, (uint32_t)-14, 0xFF},
        {"mul.aa.hl\ta2, a3",  0x750234, 21, 0x00},
        {"mul.aa.lh\ta2, a3",  0x760234, (uint32_t)-10, 0xFF},
        {"mul.aa.hh\ta2, a3",  0x770234, 15, 0x00},
        {"mula.aa.ll\ta2, a3", 0x780234, 86, 0x00},
        {"muls.aa.ll\ta2, a3", 0x7C0234, 114, 0x00},
        {"mul.ad.ll\ta2, m2",  0x340204, (uint32_t)-46, 0xFF},
        {"mul.ad.ll\ta2, m3",  0x340244, (uint32_t)-62, 0xFF},
        {"mul.da.ll\tm0, a3",  0x640034, 91, 0x00},
        {"mul.da.ll\tm1, a3",  0x644034, 119, 0x00},
        {"mul.dd.ll\tm0, m2",  0x240004, 299, 0x00},
        {"mul.dd.ll\tm1, m3",  0x244044, 527, 0x00},
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        xtensa_cpu_t cpu; mac16_setup(&cpu);
        char text[64] = "";
        put_insn3(&cpu, BASE, cases[i].insn);
        xtensa_disasm(&cpu, BASE, text, sizeof(text));
        ASSERT_EQ(strcmp(text, cases[i].text), 0);
        xtensa_step(&cpu);
        ASSERT_EQ(cpu.acclo, cases[i].acclo);
        ASSERT_EQ(cpu.acchi, cases[i].acchi);
        ASSERT_EQ(cpu.pc, BASE + 3u);
        teardown(&cpu);
    }
}

/* The base moves by four before the load, in both directions. */
TEST(exec_mac16_loads_update_base_first) {
    static const struct { uint32_t insn; int step; } cases[] = {
        {0x803204, 4},  /* ldinc m3, a2 */
        {0x903204, -4}, /* lddec m3, a2 */
    };
    for (unsigned i = 0; i < 2; i++) {
        xtensa_cpu_t cpu; mac16_setup(&cpu);
        uint32_t addr = BASE + 0x100;
        ar_write(&cpu, 2, addr);
        mem_write32(cpu.mem, addr, 0x11111111u);
        mem_write32(cpu.mem, addr + (uint32_t)cases[i].step, 0xDEADBEEFu);
        put_insn3(&cpu, BASE, cases[i].insn);
        xtensa_step(&cpu);
        ASSERT_EQ(cpu.mr[3], 0xDEADBEEFu);
        ASSERT_EQ(ar_read(&cpu, 2), addr + (uint32_t)cases[i].step);
        ASSERT_EQ(cpu.acclo, 100);
        teardown(&cpu);
    }
}

/* The parallel load may overwrite the MR being multiplied; the product uses
 * the old value. */
TEST(exec_mac16_multiply_with_load) {
    xtensa_cpu_t cpu; mac16_setup(&cpu);
    uint32_t addr = BASE + 0x100;
    ar_write(&cpu, 2, addr);
    mem_write32(cpu.mem, addr + 4, 0xDEADBEEFu);
    put_insn3(&cpu, BASE, 0x485234); /* mula.da.ll.ldinc m1, a2, m1, a3 */
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.acclo, 100 + 17 * 7);
    ASSERT_EQ(cpu.mr[1], 0xDEADBEEFu);
    ASSERT_EQ(ar_read(&cpu, 2), addr + 4);
    teardown(&cpu);

    mac16_setup(&cpu);
    ar_write(&cpu, 2, addr);
    mem_write32(cpu.mem, addr - 4, 0xCAFEBABEu);
    put_insn3(&cpu, BASE, 0x184244); /* mula.dd.ll.lddec m0, a2, m1, m3 */
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.acclo, 100 + 17 * 31);
    ASSERT_EQ(cpu.mr[0], 0xCAFEBABEu);
    ASSERT_EQ(ar_read(&cpu, 2), addr - 4);
    teardown(&cpu);
}

/* Same op1/op2 as MUL.AA.HL, but r is nonzero: this is an ESP32-S3 EE.*
 * instruction and must not touch the accumulator. */
TEST(exec_mac16_rejects_nonzero_reserved_field) {
    xtensa_cpu_t cpu; mac16_setup(&cpu);
    put_insn3(&cpu, BASE, 0x754F44); /* ee.set_bit_gpio_out 244 */
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.acclo, 100);
    ASSERT_EQ(cpu.acchi, 0);
    teardown(&cpu);
}

/* Adding to a negative accumulator sign-extends its upper byte. */
TEST(exec_mac16_accumulates_onto_negative) {
    xtensa_cpu_t cpu;
    mac16_setup(&cpu);
    cpu.acclo = 0xFFFFFFF0u; /* -16 */
    cpu.acchi = 0xFFu;
    put_insn3(&cpu, BASE, 0x780234); /* mula.aa.ll a2, a3: -14 */
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.acclo, (uint32_t)-30);
    ASSERT_EQ(cpu.acchi, 0xFFu);
    put_insn3(&cpu, BASE + 3u, 0x7F0234); /* muls.aa.hh a2, a3: 15 */
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.acclo, (uint32_t)-45);
    ASSERT_EQ(cpu.acchi, 0xFFu);
    teardown(&cpu);
}

TEST(exec_acc_overflow_40bit) {
    xtensa_cpu_t cpu; mac16_setup(&cpu);
    cpu.acclo = 0xFFFFFFF0;
    cpu.acchi = 0x7F; /* largest positive 40-bit range */
    put_insn3(&cpu, BASE, 0x780234); /* mula.aa.ll a2, a3 */
    ar_write(&cpu, 2, 1);
    ar_write(&cpu, 3, 0x20);
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.acclo, 0x00000010);
    ASSERT_EQ(cpu.acchi, 0x80);

    /* RSR.ACCHI sign-extends the eight stored bits. */
    put_insn3(&cpu, BASE + 3u, 0x031140); /* rsr a4, acchi */
    xtensa_step(&cpu);
    ASSERT_EQ(ar_read(&cpu, 4), 0xFFFFFF80u);
    teardown(&cpu);
}

void run_mac16_tests(void) {
    TEST_SUITE("MAC16 Instructions");
    RUN_TEST(exec_mac16_operands_and_halves);
    RUN_TEST(exec_mac16_loads_update_base_first);
    RUN_TEST(exec_mac16_multiply_with_load);
    RUN_TEST(exec_mac16_rejects_nonzero_reserved_field);
    RUN_TEST(exec_mac16_accumulates_onto_negative);
    RUN_TEST(exec_acc_overflow_40bit);
}
