/*
 * Tests for FP arithmetic, comparisons, conversions, conditional moves,
 * indexed loads/stores, and div/sqrt helper instructions.
 */
#include "test_helpers.h"
#include <string.h>
#include <math.h>

/* Helper: build RRR encoding for FP ops (op0=0) */
/* rrr() already defined in test_helpers.h: rrr(op2, op1, r, s, t) */

/* float bit helpers */
static uint32_t f2b(float f) { uint32_t b; memcpy(&b, &f, 4); return b; }
static float b2f(uint32_t b) { float f; memcpy(&f, &b, 4); return f; }

static void set_fr(xtensa_cpu_t *cpu, int n, float val) {
    memcpy(&cpu->fr[n], &val, 4);
}

static uint32_t get_fr_bits(xtensa_cpu_t *cpu, int n) {
    uint32_t b; memcpy(&b, &cpu->fr[n], 4); return b;
}

static void step_fp(xtensa_cpu_t *cpu, uint32_t insn) {
    cpu->pc = BASE;
    put_insn3(cpu, BASE, insn);
    xtensa_step(cpu);
}

/* ===== Basic Arithmetic ===== */

TEST(exec_add_s_basic) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, 1.5f);
    set_fr(&cpu, 2, 2.5f);
    /* ADD.S f3, f1, f2: op2=0, op1=10, r=3, s=1, t=2 */
    put_insn3(&cpu, BASE, rrr(0, 10, 3, 1, 2));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(4.0f));
    teardown(&cpu);
}

TEST(exec_sub_s_basic) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, 5.0f);
    set_fr(&cpu, 2, 3.0f);
    /* SUB.S f3, f1, f2: op2=1, op1=10 */
    put_insn3(&cpu, BASE, rrr(1, 10, 3, 1, 2));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(2.0f));
    teardown(&cpu);
}

TEST(exec_mul_s_basic) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, 3.0f);
    set_fr(&cpu, 2, 4.0f);
    /* MUL.S f3, f1, f2: op2=2, op1=10 */
    put_insn3(&cpu, BASE, rrr(2, 10, 3, 1, 2));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(12.0f));
    teardown(&cpu);
}

TEST(exec_madd_s_basic) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 3, 1.0f);  /* accumulator */
    set_fr(&cpu, 1, 2.0f);
    set_fr(&cpu, 2, 3.0f);
    /* MADD.S f3, f1, f2: op2=4, op1=10 → f3 = 1.0 + 2.0*3.0 = 7.0 */
    put_insn3(&cpu, BASE, rrr(4, 10, 3, 1, 2));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(7.0f));
    teardown(&cpu);
}

TEST(exec_msub_s_basic) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 3, 10.0f);
    set_fr(&cpu, 1, 2.0f);
    set_fr(&cpu, 2, 3.0f);
    /* MSUB.S f3, f1, f2: op2=5, op1=10 → f3 = 10.0 - 2.0*3.0 = 4.0 */
    put_insn3(&cpu, BASE, rrr(5, 10, 3, 1, 2));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(4.0f));
    teardown(&cpu);
}

TEST(exec_maddn_s_basic) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 3, 1.0f);
    set_fr(&cpu, 1, 2.0f);
    set_fr(&cpu, 2, 3.0f);
    /* MADDN.S f3, f1, f2: f3 = 1.0 + 2.0*3.0 = 7.0 */
    put_insn3(&cpu, BASE, rrr(6, 10, 3, 1, 2));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(7.0f));
    teardown(&cpu);
}

TEST(exec_add_s_negative) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, -2.5f);
    set_fr(&cpu, 2, 1.0f);
    put_insn3(&cpu, BASE, rrr(0, 10, 3, 1, 2));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(-1.5f));
    teardown(&cpu);
}

TEST(exec_mul_s_zero) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, 42.0f);
    set_fr(&cpu, 2, 0.0f);
    put_insn3(&cpu, BASE, rrr(2, 10, 3, 1, 2));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(0.0f));
    teardown(&cpu);
}

/* ===== Data Movement ===== */

TEST(exec_mov_s) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, 3.14f);
    /* MOV.S f3, f1: op2=15, op1=10, r=3, s=1, t=0 */
    put_insn3(&cpu, BASE, rrr(15, 10, 3, 1, 0));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(3.14f));
    teardown(&cpu);
}

TEST(exec_abs_s_positive) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, 5.0f);
    /* ABS.S f3, f1: op2=15, op1=10, r=3, s=1, t=1 */
    put_insn3(&cpu, BASE, rrr(15, 10, 3, 1, 1));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(5.0f));
    teardown(&cpu);
}

TEST(exec_abs_s_negative) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, -7.0f);
    put_insn3(&cpu, BASE, rrr(15, 10, 3, 1, 1));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(7.0f));
    teardown(&cpu);
}

TEST(exec_neg_s) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, 4.0f);
    /* NEG.S f3, f1: op2=15, op1=10, r=3, s=1, t=6 */
    put_insn3(&cpu, BASE, rrr(15, 10, 3, 1, 6));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(-4.0f));
    teardown(&cpu);
}

TEST(exec_rfr_basic) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 2, 1.5f);
    /* RFR a3, f2: op2=15, op1=10, r=3, s=2, t=4 */
    put_insn3(&cpu, BASE, rrr(15, 10, 3, 2, 4));
    xtensa_step(&cpu);
    ASSERT_EQ(ar_read(&cpu, 3), f2b(1.5f));
    teardown(&cpu);
}

TEST(exec_wfr_basic) {
    xtensa_cpu_t cpu; setup(&cpu);
    ar_write(&cpu, 2, f2b(2.5f));
    /* WFR f3, a2: op2=15, op1=10, r=3, s=2, t=5 */
    put_insn3(&cpu, BASE, rrr(15, 10, 3, 2, 5));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(2.5f));
    teardown(&cpu);
}

TEST(exec_wfr_rfr_roundtrip) {
    xtensa_cpu_t cpu; setup(&cpu);
    uint32_t bits = 0xDEADBEEF;
    ar_write(&cpu, 4, bits);
    /* WFR f5, a4 */
    put_insn3(&cpu, BASE, rrr(15, 10, 5, 4, 5));
    xtensa_step(&cpu);
    /* RFR a6, f5 */
    cpu.pc = BASE;
    put_insn3(&cpu, BASE, rrr(15, 10, 6, 5, 4));
    xtensa_step(&cpu);
    ASSERT_EQ(ar_read(&cpu, 6), bits);
    teardown(&cpu);
}

/* ===== Conversions ===== */

TEST(exec_float_s_basic) {
    xtensa_cpu_t cpu; setup(&cpu);
    ar_write(&cpu, 2, 42);
    /* FLOAT.S f3, a2, 0: op2=12, op1=10, r=3, s=2, t=0 */
    put_insn3(&cpu, BASE, rrr(12, 10, 3, 2, 0));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(42.0f));
    teardown(&cpu);
}

TEST(exec_float_s_negative) {
    xtensa_cpu_t cpu; setup(&cpu);
    ar_write(&cpu, 2, (uint32_t)(int32_t)-7);
    /* FLOAT.S f3, a2, 0 */
    put_insn3(&cpu, BASE, rrr(12, 10, 3, 2, 0));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(-7.0f));
    teardown(&cpu);
}

TEST(exec_float_s_scale) {
    xtensa_cpu_t cpu; setup(&cpu);
    ar_write(&cpu, 2, 100);
    /* FLOAT.S f3, a2, 2: scale by 2^(-2) → 100 * 0.25 = 25.0 */
    put_insn3(&cpu, BASE, rrr(12, 10, 3, 2, 2));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(25.0f));
    teardown(&cpu);
}

TEST(exec_trunc_s_basic) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 2, 3.7f);
    /* TRUNC.S a4, f2, 0: op2=9, op1=10, r=4, s=2, t=0 */
    put_insn3(&cpu, BASE, rrr(9, 10, 4, 2, 0));
    xtensa_step(&cpu);
    ASSERT_EQ(ar_read(&cpu, 4), 3);
    teardown(&cpu);
}

TEST(exec_trunc_s_negative) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 2, -3.7f);
    put_insn3(&cpu, BASE, rrr(9, 10, 4, 2, 0));
    xtensa_step(&cpu);
    ASSERT_EQ(ar_read(&cpu, 4), (uint32_t)(int32_t)-3);
    teardown(&cpu);
}

TEST(exec_round_s) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 2, 3.5f);
    /* ROUND.S a4, f2, 0: op2=8, op1=10, r=4, s=2, t=0 */
    put_insn3(&cpu, BASE, rrr(8, 10, 4, 2, 0));
    xtensa_step(&cpu);
    ASSERT_EQ(ar_read(&cpu, 4), 4);
    teardown(&cpu);
}

TEST(exec_floor_s) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 2, 3.7f);
    /* FLOOR.S a4, f2, 0: op2=10, op1=10, r=4, s=2, t=0 */
    put_insn3(&cpu, BASE, rrr(10, 10, 4, 2, 0));
    xtensa_step(&cpu);
    ASSERT_EQ(ar_read(&cpu, 4), 3);
    teardown(&cpu);
}

TEST(exec_ceil_s) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 2, 3.2f);
    /* CEIL.S a4, f2, 0: op2=11, op1=10, r=4, s=2, t=0 */
    put_insn3(&cpu, BASE, rrr(11, 10, 4, 2, 0));
    xtensa_step(&cpu);
    ASSERT_EQ(ar_read(&cpu, 4), 4);
    teardown(&cpu);
}

TEST(exec_ufloat_s) {
    xtensa_cpu_t cpu; setup(&cpu);
    ar_write(&cpu, 2, 100);
    /* UFLOAT.S f3, a2, 0: op2=13, op1=10, r=3, s=2, t=0 */
    put_insn3(&cpu, BASE, rrr(13, 10, 3, 2, 0));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(100.0f));
    teardown(&cpu);
}

TEST(exec_utrunc_s) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 2, 100.5f);
    ar_write(&cpu, 0, 0x81234567u);
    /* Use a high destination register, matching GCC's real MCPWM output. */
    put_insn3(&cpu, BASE, rrr(14, 10, 10, 2, 0));
    char disasm[64];
    xtensa_disasm(&cpu, BASE, disasm, sizeof(disasm));
    ASSERT_TRUE(strstr(disasm, "utrunc.s\ta10, f2, 0") != NULL);
    xtensa_step(&cpu);
    ASSERT_EQ(ar_read(&cpu, 10), 100);
    ASSERT_EQ(ar_read(&cpu, 0), 0x81234567u);
    teardown(&cpu);
}

/* Out-of-range and NaN inputs saturate as the ISA defines, on every host. */
TEST(exec_float_to_int_edges) {
    enum { ROUND = 0x8A3100, TRUNC = 0x9A3100, UTRUNC = 0xEA3100 }; /* a3, f1, 0 */
    static const struct { uint32_t insn, in, out; } cases[] = {
        {ROUND,  0x40200000u, 2},           /*  2.5: ties to even */
        {ROUND,  0x40600000u, 4},           /*  3.5 */
        {ROUND,  0xC0200000u, 0xFFFFFFFEu}, /* -2.5 */
        {ROUND,  0x7FC00000u, 0x7FFFFFFFu}, /* NaN */
        {TRUNC,  0x7FC00000u, 0x7FFFFFFFu},
        {TRUNC,  0x4F000000u, 0x7FFFFFFFu}, /* 2^31 */
        {TRUNC,  0xCF000000u, 0x80000000u}, /* -2^31 */
        {TRUNC,  0xFF800000u, 0x80000000u}, /* -inf */
        {UTRUNC, 0x4F000000u, 0x80000000u},
        {UTRUNC, 0x4F800000u, 0xFFFFFFFFu}, /* 2^32 */
        {UTRUNC, 0x7FC00000u, 0xFFFFFFFFu},
        {UTRUNC, 0xC1800000u, 0xFFFFFFF0u}, /* -16.0 */
        {UTRUNC, 0xFF800000u, 0x80000000u},
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        xtensa_cpu_t cpu; setup(&cpu);
        memcpy(&cpu.fr[1], &cases[i].in, 4);
        put_insn3(&cpu, BASE, cases[i].insn);
        xtensa_step(&cpu);
        ASSERT_EQ(ar_read(&cpu, 3), cases[i].out);
        teardown(&cpu);
    }
}

/* (1 + 2^-12)^2 - (1 + 2^-11) is exactly 2^-24, but 0 if the product is
 * rounded before the addition. */
TEST(exec_madd_msub_round_once) {
    static const struct { uint32_t insn, acc, out; } cases[] = {
        {0x4A1230, 0xBF801000u, 0x33800000u}, /* madd.s f1, f2, f3 */
        {0x5A1230, 0x3F801000u, 0xB3800000u}, /* msub.s f1, f2, f3 */
    };
    for (unsigned i = 0; i < 2; i++) {
        xtensa_cpu_t cpu; setup(&cpu);
        const uint32_t factor = 0x3F800800u;
        uint32_t result;
        memcpy(&cpu.fr[1], &cases[i].acc, 4);
        memcpy(&cpu.fr[2], &factor, 4);
        memcpy(&cpu.fr[3], &factor, 4);
        put_insn3(&cpu, BASE, cases[i].insn);
        xtensa_step(&cpu);
        memcpy(&result, &cpu.fr[1], 4);
        ASSERT_EQ(result, cases[i].out);
        teardown(&cpu);
    }
}

/* Which NaN an operation returns, measured on an ESP32-S3: the accumulator
 * first, then FR[t], then FR[s], quieted and with its sign kept. */
TEST(exec_nan_selection_matches_silicon) {
    enum { ADD = 0x0A1230, SUB = 0x1A1230, MUL = 0x2A1230,
           MADD = 0x4A1230, MSUB = 0x5A1230, MADDN = 0x6A1230 };
    static const struct { uint32_t insn, acc, s, t, out; } cases[] = {
        {ADD,   0,           0x7FC11111u, 0xFFC22222u, 0xFFC22222u},
        {SUB,   0,           0xFFC00000u, 0x7FC00000u, 0x7FC00000u},
        {MUL,   0,           0x7F833333u, 0x3F800000u, 0x7FC33333u},
        {ADD,   0,           0x7F800000u, 0xFF800000u, 0x7FC00000u},
        {MUL,   0,           0x00000000u, 0xFF800000u, 0x7FC00000u},
        {MADD,  0x7FC11111u, 0x3F800000u, 0x7F833333u, 0x7FC11111u},
        {MADD,  0x32D09E74u, 0x7F800001u, 0xFFA12345u, 0xFFE12345u},
        {MADD,  0xFFA44444u, 0x00000000u, 0x7F800000u, 0xFFE44444u},
        {MSUB,  0xCA4F5BDBu, 0x7FC00000u, 0xBF800000u, 0x7FC00000u},
        {MSUB,  0x00000000u, 0xFFA12345u, 0xC828B067u, 0xFFE12345u},
        {MADDN, 0x7FC11111u, 0x3F800000u, 0x7F833333u, 0x7FC11111u},
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        xtensa_cpu_t cpu; setup(&cpu);
        uint32_t result;
        memcpy(&cpu.fr[1], &cases[i].acc, 4);
        memcpy(&cpu.fr[2], &cases[i].s, 4);
        memcpy(&cpu.fr[3], &cases[i].t, 4);
        put_insn3(&cpu, BASE, cases[i].insn); /* op f1, f2, f3 */
        xtensa_step(&cpu);
        memcpy(&result, &cpu.fr[1], 4);
        ASSERT_EQ(result, cases[i].out);
        teardown(&cpu);
    }
}

TEST(exec_trunc_s_scale) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 2, 3.75f);
    put_insn3(&cpu, BASE, rrr(9, 10, 4, 2, 2));
    xtensa_step(&cpu);
    ASSERT_EQ(ar_read(&cpu, 4), 15);
    teardown(&cpu);
}

/* ===== Comparisons ===== */

TEST(exec_oeq_s_equal) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, 2.0f);
    set_fr(&cpu, 2, 2.0f);
    cpu.br = 0;
    /* OEQ.S b3, f1, f2: op2=2, op1=11, r=3, s=1, t=2 */
    put_insn3(&cpu, BASE, rrr(2, 11, 3, 1, 2));
    xtensa_step(&cpu);
    ASSERT_EQ((cpu.br >> 3) & 1, 1);
    teardown(&cpu);
}

TEST(exec_oeq_s_notequal) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, 2.0f);
    set_fr(&cpu, 2, 3.0f);
    cpu.br = 0xFF;
    put_insn3(&cpu, BASE, rrr(2, 11, 3, 1, 2));
    xtensa_step(&cpu);
    ASSERT_EQ((cpu.br >> 3) & 1, 0);
    teardown(&cpu);
}

TEST(exec_olt_s_less) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, 1.0f);
    set_fr(&cpu, 2, 2.0f);
    cpu.br = 0;
    /* OLT.S b0, f1, f2: op2=4, op1=11 */
    put_insn3(&cpu, BASE, rrr(4, 11, 0, 1, 2));
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.br & 1, 1);
    teardown(&cpu);
}

TEST(exec_ole_s_equal) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, 1.0f);
    set_fr(&cpu, 2, 1.0f);
    cpu.br = 0;
    /* OLE.S b0, f1, f2: op2=6, op1=11 */
    put_insn3(&cpu, BASE, rrr(6, 11, 0, 1, 2));
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.br & 1, 1);
    teardown(&cpu);
}

TEST(exec_un_s_nan) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, b2f(0x7FC00000)); /* NaN */
    set_fr(&cpu, 2, 1.0f);
    cpu.br = 0;
    /* UN.S b0, f1, f2: op2=1, op1=11 */
    put_insn3(&cpu, BASE, rrr(1, 11, 0, 1, 2));
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.br & 1, 1);
    teardown(&cpu);
}

TEST(exec_un_s_normal) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, 1.0f);
    set_fr(&cpu, 2, 2.0f);
    cpu.br = 0xFF;
    put_insn3(&cpu, BASE, rrr(1, 11, 0, 1, 2));
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.br & 1, 0);
    teardown(&cpu);
}

/* ===== Conditional FP Moves ===== */

TEST(exec_moveqz_s_taken) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, 5.0f);
    set_fr(&cpu, 3, 0.0f);
    ar_write(&cpu, 4, 0); /* condition: ar[t] == 0 */
    /* MOVEQZ.S f3, f1, a4: op2=8, op1=11, r=3, s=1, t=4 */
    put_insn3(&cpu, BASE, rrr(8, 11, 3, 1, 4));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(5.0f));
    teardown(&cpu);
}

TEST(exec_moveqz_s_not) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, 5.0f);
    set_fr(&cpu, 3, 0.0f);
    ar_write(&cpu, 4, 1); /* condition: ar[t] != 0, no move */
    put_insn3(&cpu, BASE, rrr(8, 11, 3, 1, 4));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(0.0f));
    teardown(&cpu);
}

TEST(exec_movnez_s) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, 5.0f);
    set_fr(&cpu, 3, 0.0f);
    ar_write(&cpu, 4, 1);
    /* MOVNEZ.S f3, f1, a4: op2=9, op1=11 */
    put_insn3(&cpu, BASE, rrr(9, 11, 3, 1, 4));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(5.0f));
    teardown(&cpu);
}

TEST(exec_movltz_s) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, 5.0f);
    set_fr(&cpu, 3, 0.0f);
    ar_write(&cpu, 4, (uint32_t)(int32_t)-1);
    /* MOVLTZ.S f3, f1, a4: op2=10, op1=11 */
    put_insn3(&cpu, BASE, rrr(10, 11, 3, 1, 4));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(5.0f));
    teardown(&cpu);
}

TEST(exec_movgez_s) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, 5.0f);
    set_fr(&cpu, 3, 0.0f);
    ar_write(&cpu, 4, 0);
    /* MOVGEZ.S f3, f1, a4: op2=11, op1=11 */
    put_insn3(&cpu, BASE, rrr(11, 11, 3, 1, 4));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(5.0f));
    teardown(&cpu);
}

TEST(exec_movf_s_taken) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, 5.0f);
    set_fr(&cpu, 3, 0.0f);
    cpu.br = 0; /* b2 = 0 → MOVF taken */
    /* MOVF.S f3, f1, b2: op2=12, op1=11, r=3, s=1, t=2 */
    put_insn3(&cpu, BASE, rrr(12, 11, 3, 1, 2));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(5.0f));
    teardown(&cpu);
}

TEST(exec_movt_s_taken) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, 5.0f);
    set_fr(&cpu, 3, 0.0f);
    cpu.br = (1u << 2); /* b2 = 1 → MOVT taken */
    /* MOVT.S f3, f1, b2: op2=13, op1=11, r=3, s=1, t=2 */
    put_insn3(&cpu, BASE, rrr(13, 11, 3, 1, 2));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(5.0f));
    teardown(&cpu);
}

/* ===== Indexed FP Loads/Stores ===== */

TEST(exec_lsx_basic) {
    xtensa_cpu_t cpu; setup(&cpu);
    uint32_t addr = BASE + 0x200;
    ar_write(&cpu, 4, addr);
    ar_write(&cpu, 5, 8); /* offset */
    float val = 6.28f;
    mem_write32(cpu.mem, addr + 8, f2b(val));
    /* LSX f3, a4, a5: op2=0, op1=8, r=3, s=4, t=5 */
    put_insn3(&cpu, BASE, rrr(0, 8, 3, 4, 5));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(6.28f));
    teardown(&cpu);
}

TEST(exec_ssx_basic) {
    xtensa_cpu_t cpu; setup(&cpu);
    uint32_t addr = BASE + 0x200;
    ar_write(&cpu, 4, addr);
    ar_write(&cpu, 5, 12);
    set_fr(&cpu, 3, 9.81f);
    /* SSX f3, a4, a5: op2=4, op1=8, r=3, s=4, t=5 */
    put_insn3(&cpu, BASE, rrr(4, 8, 3, 4, 5));
    xtensa_step(&cpu);
    ASSERT_EQ(mem_read32(cpu.mem, addr + 12), f2b(9.81f));
    teardown(&cpu);
}

TEST(exec_lsxp_post_update) {
    xtensa_cpu_t cpu; setup(&cpu);
    uint32_t addr = BASE + 0x200;
    ar_write(&cpu, 4, addr);
    ar_write(&cpu, 5, 16); /* post-increment */
    mem_write32(cpu.mem, addr, f2b(1.23f));
    /* LSXP f3, a4, a5: op2=1, op1=8, r=3, s=4, t=5 */
    put_insn3(&cpu, BASE, rrr(1, 8, 3, 4, 5));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(1.23f));
    ASSERT_EQ(ar_read(&cpu, 4), addr + 16);
    teardown(&cpu);
}

TEST(exec_ssxp_post_update) {
    xtensa_cpu_t cpu; setup(&cpu);
    uint32_t addr = BASE + 0x200;
    ar_write(&cpu, 4, addr);
    ar_write(&cpu, 5, 8);
    set_fr(&cpu, 3, 4.56f);
    /* SSXP f3, a4, a5: op2=5, op1=8, r=3, s=4, t=5 */
    put_insn3(&cpu, BASE, rrr(5, 8, 3, 4, 5));
    xtensa_step(&cpu);
    ASSERT_EQ(mem_read32(cpu.mem, addr), f2b(4.56f));
    ASSERT_EQ(ar_read(&cpu, 4), addr + 8);
    teardown(&cpu);
}

/* ===== Div/Sqrt helpers (basic validation via full sequence) ===== */

TEST(exec_recip0_s) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 2, 4.0f);
    /* RECIP0.S f3, f2: op2=15, op1=10, r=3, s=2, t=8 */
    put_insn3(&cpu, BASE, rrr(15, 10, 3, 2, 8));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(0.25f));
    teardown(&cpu);
}

TEST(exec_sqrt0_s) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 2, 4.0f);
    /* SQRT0.S f3, f2: op2=15, op1=10, r=3, s=2, t=9 */
    put_insn3(&cpu, BASE, rrr(15, 10, 3, 2, 9));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(2.0f));
    teardown(&cpu);
}

TEST(exec_const_s) {
    xtensa_cpu_t cpu; setup(&cpu);
    /* CONST.S f3, 1: should load 1.0f. op2=15, op1=10, r=3, s=1, t=3 */
    put_insn3(&cpu, BASE, rrr(15, 10, 3, 1, 3));
    xtensa_step(&cpu);
    ASSERT_EQ(get_fr_bits(&cpu, 3), f2b(1.0f));
    teardown(&cpu);
}

TEST(exec_libgcc_divsf3_sequence) {
    xtensa_cpu_t cpu; setup(&cpu);

    /*
     * ESP32 libgcc's complete __divsf3 sequence, with the same operands used
     * by Marauder when converting MicroNMEA's fixed-point latitude to degrees.
     */
    set_fr(&cpu, 1, 48125000.0f);
    set_fr(&cpu, 2, 1000000.0f);
    step_fp(&cpu, rrr(15, 10, 3, 2, 7));  /* div0.s   f3, f2 */
    step_fp(&cpu, rrr(15, 10, 4, 2, 11)); /* nexp01.s f4, f2 */
    step_fp(&cpu, rrr(15, 10, 5, 1, 3));  /* const.s  f5, 1 */
    step_fp(&cpu, rrr(6, 10, 5, 4, 3));   /* maddn.s  f5, f4, f3 */
    step_fp(&cpu, rrr(15, 10, 6, 3, 0));  /* mov.s    f6, f3 */
    step_fp(&cpu, rrr(15, 10, 7, 2, 0));  /* mov.s    f7, f2 */
    step_fp(&cpu, rrr(15, 10, 2, 1, 11)); /* nexp01.s f2, f1 */
    step_fp(&cpu, rrr(6, 10, 6, 5, 6));   /* maddn.s  f6, f5, f6 */
    step_fp(&cpu, rrr(15, 10, 5, 1, 3));  /* const.s  f5, 1 */
    step_fp(&cpu, rrr(15, 10, 0, 0, 3));  /* const.s  f0, 0 */
    step_fp(&cpu, rrr(15, 10, 8, 2, 6));  /* neg.s    f8, f2 */
    step_fp(&cpu, rrr(6, 10, 5, 4, 6));   /* maddn.s  f5, f4, f6 */
    step_fp(&cpu, rrr(6, 10, 0, 8, 3));   /* maddn.s  f0, f8, f3 */
    step_fp(&cpu, rrr(15, 10, 7, 1, 13)); /* mkdadj.s f7, f1 */
    step_fp(&cpu, rrr(6, 10, 6, 5, 6));   /* maddn.s  f6, f5, f6 */
    step_fp(&cpu, rrr(6, 10, 8, 4, 0));   /* maddn.s  f8, f4, f0 */
    step_fp(&cpu, rrr(15, 10, 3, 1, 3));  /* const.s  f3, 1 */
    step_fp(&cpu, rrr(6, 10, 3, 4, 6));   /* maddn.s  f3, f4, f6 */
    step_fp(&cpu, rrr(6, 10, 0, 8, 6));   /* maddn.s  f0, f8, f6 */
    step_fp(&cpu, rrr(15, 10, 2, 2, 6));  /* neg.s    f2, f2 */
    step_fp(&cpu, rrr(6, 10, 6, 3, 6));   /* maddn.s  f6, f3, f6 */
    step_fp(&cpu, rrr(6, 10, 2, 4, 0));   /* maddn.s  f2, f4, f0 */
    step_fp(&cpu, rrr(15, 10, 0, 7, 15)); /* addexpm.s f0, f7 */
    step_fp(&cpu, rrr(15, 10, 6, 7, 14)); /* addexp.s  f6, f7 */
    step_fp(&cpu, rrr(7, 10, 0, 2, 6));   /* divn.s    f0, f2, f6 */

    ASSERT_EQ(get_fr_bits(&cpu, 0), f2b(48.125f));
    teardown(&cpu);
}

TEST(exec_mksadj_sequence_result) {
    xtensa_cpu_t cpu; setup(&cpu);
    set_fr(&cpu, 1, 81.0f);
    set_fr(&cpu, 7, 123.0f);
    step_fp(&cpu, rrr(15, 10, 7, 1, 12)); /* mksadj.s f7, f1 */
    step_fp(&cpu, rrr(15, 10, 0, 7, 15)); /* addexpm.s f0, f7 */
    step_fp(&cpu, rrr(7, 10, 0, 2, 6));   /* divn.s f0, f2, f6 */
    ASSERT_EQ(get_fr_bits(&cpu, 0), f2b(9.0f));
    teardown(&cpu);
}

/* ===== Disassembly Spot Checks ===== */

TEST(disasm_add_s) {
    xtensa_cpu_t cpu; setup(&cpu);
    put_insn3(&cpu, BASE, rrr(0, 10, 3, 1, 2));
    char buf[64];
    xtensa_disasm(&cpu, BASE, buf, sizeof(buf));
    ASSERT_TRUE(strstr(buf, "add.s") != NULL);
    teardown(&cpu);
}

TEST(disasm_oeq_s) {
    xtensa_cpu_t cpu; setup(&cpu);
    put_insn3(&cpu, BASE, rrr(2, 11, 3, 1, 2));
    char buf[64];
    xtensa_disasm(&cpu, BASE, buf, sizeof(buf));
    ASSERT_TRUE(strstr(buf, "oeq.s") != NULL);
    teardown(&cpu);
}

TEST(disasm_lsx) {
    xtensa_cpu_t cpu; setup(&cpu);
    put_insn3(&cpu, BASE, rrr(0, 8, 3, 4, 5));
    char buf[64];
    xtensa_disasm(&cpu, BASE, buf, sizeof(buf));
    ASSERT_TRUE(strstr(buf, "lsx") != NULL);
    teardown(&cpu);
}

void run_fp_arith_tests(void) {
    TEST_SUITE("FP Arithmetic & Comparisons");
    /* Arithmetic */
    RUN_TEST(exec_add_s_basic);
    RUN_TEST(exec_sub_s_basic);
    RUN_TEST(exec_mul_s_basic);
    RUN_TEST(exec_madd_s_basic);
    RUN_TEST(exec_msub_s_basic);
    RUN_TEST(exec_maddn_s_basic);
    RUN_TEST(exec_add_s_negative);
    RUN_TEST(exec_mul_s_zero);
    /* Data movement */
    RUN_TEST(exec_mov_s);
    RUN_TEST(exec_abs_s_positive);
    RUN_TEST(exec_abs_s_negative);
    RUN_TEST(exec_neg_s);
    RUN_TEST(exec_rfr_basic);
    RUN_TEST(exec_wfr_basic);
    RUN_TEST(exec_wfr_rfr_roundtrip);
    /* Conversions */
    RUN_TEST(exec_float_s_basic);
    RUN_TEST(exec_float_s_negative);
    RUN_TEST(exec_float_s_scale);
    RUN_TEST(exec_trunc_s_basic);
    RUN_TEST(exec_trunc_s_negative);
    RUN_TEST(exec_trunc_s_scale);
    RUN_TEST(exec_round_s);
    RUN_TEST(exec_float_to_int_edges);
    RUN_TEST(exec_madd_msub_round_once);
    RUN_TEST(exec_nan_selection_matches_silicon);
    RUN_TEST(exec_floor_s);
    RUN_TEST(exec_ceil_s);
    RUN_TEST(exec_ufloat_s);
    RUN_TEST(exec_utrunc_s);
    /* Comparisons */
    RUN_TEST(exec_oeq_s_equal);
    RUN_TEST(exec_oeq_s_notequal);
    RUN_TEST(exec_olt_s_less);
    RUN_TEST(exec_ole_s_equal);
    RUN_TEST(exec_un_s_nan);
    RUN_TEST(exec_un_s_normal);
    /* Conditional moves */
    RUN_TEST(exec_moveqz_s_taken);
    RUN_TEST(exec_moveqz_s_not);
    RUN_TEST(exec_movnez_s);
    RUN_TEST(exec_movltz_s);
    RUN_TEST(exec_movgez_s);
    RUN_TEST(exec_movf_s_taken);
    RUN_TEST(exec_movt_s_taken);
    /* Indexed loads/stores */
    RUN_TEST(exec_lsx_basic);
    RUN_TEST(exec_ssx_basic);
    RUN_TEST(exec_lsxp_post_update);
    RUN_TEST(exec_ssxp_post_update);
    /* Div/sqrt helpers */
    RUN_TEST(exec_recip0_s);
    RUN_TEST(exec_sqrt0_s);
    RUN_TEST(exec_const_s);
    RUN_TEST(exec_libgcc_divsf3_sequence);
    RUN_TEST(exec_mksadj_sequence_result);
    /* Disassembly */
    RUN_TEST(disasm_add_s);
    RUN_TEST(disasm_oeq_s);
    RUN_TEST(disasm_lsx);
}
