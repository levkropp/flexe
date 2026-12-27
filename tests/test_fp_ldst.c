/*
 * Tests for FP load/store and user register (FCR/FSR) instructions.
 */
#include "test_helpers.h"
#include <string.h>

/*
 * LSCI encoding: op0=3
 * byte0 = [t:op0] = (t<<4)|3
 * byte1 = [r:s]   = (r<<4)|s
 * byte2 = imm8
 */
static uint32_t lsci(int subop, int s, int t, int imm8) {
    return (uint32_t)(((imm8 & 0xFF) << 16) | (subop << 12) | (s << 8) | (t << 4) | 3);
}

/* ===== LSI ===== */

TEST(exec_lsi_basic) {
    xtensa_cpu_t cpu; setup(&cpu);
    /* LSI f2, a4, 8: lr=0, ls=4, lt=2, imm8=2 (offset=2*4=8) */
    put_insn3(&cpu, BASE, lsci(0, 4, 2, 2));
    uint32_t addr = BASE + 0x100;
    ar_write(&cpu, 4, addr);
    float val = 3.14f;
    uint32_t bits;
    memcpy(&bits, &val, 4);
    mem_write32(cpu.mem, addr + 8, bits);
    xtensa_step(&cpu);
    uint32_t result;
    memcpy(&result, &cpu.fr[2], 4);
    ASSERT_EQ(result, bits);
    teardown(&cpu);
}

/* ===== SSI ===== */

TEST(exec_ssi_basic) {
    xtensa_cpu_t cpu; setup(&cpu);
    /* SSI f2, a4, 0: lr=4, ls=4, lt=2, imm8=0 */
    put_insn3(&cpu, BASE, lsci(4, 4, 2, 0));
    uint32_t addr = BASE + 0x100;
    ar_write(&cpu, 4, addr);
    float val = 2.718f;
    uint32_t bits;
    memcpy(&bits, &val, 4);
    memcpy(&cpu.fr[2], &bits, 4);
    xtensa_step(&cpu);
    ASSERT_EQ(mem_read32(cpu.mem, addr), bits);
    teardown(&cpu);
}

/* ===== LSI/SSI roundtrip ===== */

TEST(exec_lsi_ssi_roundtrip) {
    xtensa_cpu_t cpu; setup(&cpu);
    uint32_t addr = BASE + 0x200;
    ar_write(&cpu, 4, addr);

    /* Store a known float */
    float val = -1.5f;
    uint32_t bits;
    memcpy(&bits, &val, 4);
    memcpy(&cpu.fr[3], &bits, 4);

    /* SSI f3, a4, 0 */
    put_insn3(&cpu, BASE, lsci(4, 4, 3, 0));
    xtensa_step(&cpu);

    /* Clear f3 */
    memset(&cpu.fr[3], 0, 4);

    /* LSI f3, a4, 0 */
    cpu.pc = BASE;
    put_insn3(&cpu, BASE, lsci(0, 4, 3, 0));
    xtensa_step(&cpu);

    uint32_t result;
    memcpy(&result, &cpu.fr[3], 4);
    ASSERT_EQ(result, bits);
    teardown(&cpu);
}

/* ===== LSIP / SSIP =====
 * ESP32 and ESP32-S3 have the post-increment forms: the access uses the old
 * base and the offset is added afterwards. The pre-increment LSIU/SSIU of
 * older Xtensa FPUs share the encoding but exist on neither chip. */

TEST(exec_lsip_post_increment) {
    xtensa_cpu_t cpu; setup(&cpu);
    put_insn3(&cpu, BASE, 0x038513); /* lsip f1, a5, 12 */
    uint32_t addr = BASE + 0x100;
    ar_write(&cpu, 5, addr);
    mem_write32(cpu.mem, addr, 0x41200000u);      /* 10.0f */
    mem_write32(cpu.mem, addr + 12, 0x3F800000u); /* must not be used */
    xtensa_step(&cpu);
    uint32_t result;
    memcpy(&result, &cpu.fr[1], 4);
    ASSERT_EQ(result, 0x41200000u);
    ASSERT_EQ(ar_read(&cpu, 5), addr + 12);
    teardown(&cpu);
}

TEST(exec_ssip_post_increment) {
    xtensa_cpu_t cpu; setup(&cpu);
    put_insn3(&cpu, BASE, 0x01C513); /* ssip f1, a5, 4 */
    uint32_t addr = BASE + 0x100;
    ar_write(&cpu, 5, addr);
    mem_write32(cpu.mem, addr + 4, 0x12345678u);
    uint32_t bits = 0x40A00000u; /* 5.0f */
    memcpy(&cpu.fr[1], &bits, 4);
    xtensa_step(&cpu);
    ASSERT_EQ(mem_read32(cpu.mem, addr), bits);
    ASSERT_EQ(mem_read32(cpu.mem, addr + 4), 0x12345678u);
    ASSERT_EQ(ar_read(&cpu, 5), addr + 4);
    teardown(&cpu);
}

/* ===== RUR/WUR user registers ===== */

/*
 * RUR at: op2=14, op1=3, destination=r, user register=(s<<4)|t.
 * For example, rur.f64r_lo a3 is encoded as bytes A0 3E E3.
 */
static uint32_t rur_insn(int ur, int dest_r) {
    int s = (ur >> 4) & 0xF;
    int t = ur & 0xF;
    return rrr(14, 3, dest_r, s, t);
}

/*
 * WUR at: op2=15, op1=3, source=t, user register=(r<<4)|s.
 */
static uint32_t wur_insn(int ur, int src_t) {
    int r = (ur >> 4) & 0xF;
    int s = ur & 0xF;
    return rrr(15, 3, r, s, src_t);
}

TEST(exec_rur_fcr) {
    xtensa_cpu_t cpu; setup(&cpu);
    cpu.fcr = 0x0000001F;
    put_insn3(&cpu, BASE, rur_insn(XT_UR_FCR, 3));
    xtensa_step(&cpu);
    ASSERT_EQ(ar_read(&cpu, 3), 0x0000001F);
    teardown(&cpu);
}

TEST(exec_wur_fcr) {
    xtensa_cpu_t cpu; setup(&cpu);
    ar_write(&cpu, 3, 0x0000000F);
    put_insn3(&cpu, BASE, wur_insn(XT_UR_FCR, 3));
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.fcr, 0x0000000F);
    teardown(&cpu);
}

TEST(exec_wur_fsr_rur_fsr) {
    xtensa_cpu_t cpu; setup(&cpu);
    ar_write(&cpu, 5, 0x00000078);

    put_insn3(&cpu, BASE, wur_insn(XT_UR_FSR, 5));
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.fsr, 0x00000078);

    cpu.pc = BASE;
    put_insn3(&cpu, BASE, rur_insn(XT_UR_FSR, 6));
    xtensa_step(&cpu);
    ASSERT_EQ(ar_read(&cpu, 6), 0x00000078);
    teardown(&cpu);
}

/* ESP-IDF's interrupt context save executes this exact instruction. The old
 * decoder treated t as the destination and silently zeroed a10, which can be
 * a live register in a suspended caller's overlapping physical window. */
TEST(exec_rur_f64r_lo_uses_r_as_destination) {
    xtensa_cpu_t cpu; setup(&cpu);
    cpu.f64r_lo = 0xD00DFEEDu;
    ar_write(&cpu, 10, 0xA10A10A1u);
    uint32_t insn = rur_insn(XT_UR_F64R_LO, 3);
    ASSERT_EQ(insn, 0x00E33EA0u); /* bytes A0 3E E3 */
    put_insn3(&cpu, BASE, insn);
    xtensa_step(&cpu);
    ASSERT_EQ(ar_read(&cpu, 3), 0xD00DFEEDu);
    ASSERT_EQ(ar_read(&cpu, 10), 0xA10A10A1u);
    teardown(&cpu);
}

TEST(exec_wur_rur_threadptr_roundtrip) {
    xtensa_cpu_t cpu; setup(&cpu);
    ar_write(&cpu, 5, 0x3FFB7A80u);
    put_insn3(&cpu, BASE, wur_insn(XT_UR_THREADPTR, 5));
    put_insn3(&cpu, BASE + 3, rur_insn(XT_UR_THREADPTR, 6));
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.threadptr, 0x3FFB7A80u);
    xtensa_step(&cpu);
    ASSERT_EQ(ar_read(&cpu, 6), 0x3FFB7A80u);
    teardown(&cpu);
}

TEST(exec_wur_rur_fp64_helper_state) {
    xtensa_cpu_t cpu; setup(&cpu);
    ar_write(&cpu, 7, 0x76543210u);
    put_insn3(&cpu, BASE, wur_insn(XT_UR_F64R_HI, 7));
    put_insn3(&cpu, BASE + 3, rur_insn(XT_UR_F64R_HI, 8));
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.f64r_hi, 0x76543210u);
    xtensa_step(&cpu);
    ASSERT_EQ(ar_read(&cpu, 8), 0x76543210u);
    teardown(&cpu);
}

void run_fp_ldst_tests(void) {
    TEST_SUITE("FP Load/Store & User Registers");
    RUN_TEST(exec_lsi_basic);
    RUN_TEST(exec_ssi_basic);
    RUN_TEST(exec_lsi_ssi_roundtrip);
    RUN_TEST(exec_lsip_post_increment);
    RUN_TEST(exec_ssip_post_increment);
    RUN_TEST(exec_rur_fcr);
    RUN_TEST(exec_wur_fcr);
    RUN_TEST(exec_wur_fsr_rur_fsr);
    RUN_TEST(exec_rur_f64r_lo_uses_r_as_destination);
    RUN_TEST(exec_wur_rur_threadptr_roundtrip);
    RUN_TEST(exec_wur_rur_fp64_helper_state);
}
