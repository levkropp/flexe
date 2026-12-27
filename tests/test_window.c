/*
 * Tests for windowed register instructions (M5).
 * CALL4/8/12, CALLX4/8/12, ENTRY, RETW, RETW.N,
 * MOVSP, L32E/S32E, RFWO/RFWU, plus integration tests.
 */
#include "test_helpers.h"
#include "target.h"
#include <string.h>

/* ===== Instruction builders ===== */

/* CALL4/8/12: op0=5, nn=1/2/3, offset18 */
static uint32_t calln_insn(int nn, int32_t offset) {
    uint32_t off18 = (uint32_t)offset & 0x3FFFF;
    return (off18 << 6) | ((nn & 3) << 4) | 5;
}

/* CALLX0/4/8/12: op0=0, op1=0, op2=0, r=0, m=3, nn=0/1/2/3, s=src_reg
 * Encoding: rrr(0, 0, 0, s, (m<<2|nn)) where m=3, so t = 0xC|nn */
static uint32_t callxn_insn(int nn, int s) {
    int t_field = (3 << 2) | (nn & 3); /* m=3, nn */
    return rrr(0, 0, 0, s, t_field);
}

/* ENTRY: op0=6, nn=3, m=0, s, imm12 (framesize = imm12 << 3)
 * BRI12 format: imm12 at bits 23:12, s at bits 11:8, m at bits 7:6, n at bits 5:4, op0 at 3:0 */
static uint32_t entry_insn(int s, uint32_t framesize) {
    uint32_t imm12 = (framesize >> 3) & 0xFFF;
    return (imm12 << 12) | (s << 8) | (0 << 6) | (3 << 4) | 6;
}

/* RETW: op0=0, op1=0, op2=0, r=0, m=2, nn=1 → t=(2<<2|1)=9, s=0 */
static uint32_t retw_insn(void) {
    return rrr(0, 0, 0, 0, (2 << 2) | 1);
}

/* RETW.N: op0=0xD, r=15, t=1, s=0 */
static uint16_t retw_n_insn(void) {
    return narrow(0xD, 15, 0, 1);
}

/* MOVSP: op0=0, op1=0, op2=0, r=1, s=src, t=dst */
static uint32_t movsp_insn(int dst, int src) {
    return rrr(0, 0, 1, src, dst);
}

/* L32E: op0=0, op1=9, op2=0, r=offset_idx, s=base, t=dst */
static uint32_t l32e_insn(int dst, int base, int r_off) {
    return rrr(0, 9, r_off, base, dst);
}

/* S32E: op0=0, op1=9, op2=4, r=offset_idx, s=base, t=src */
static uint32_t s32e_insn(int src, int base, int r_off) {
    return rrr(4, 9, r_off, base, src);
}

/* RFWO: op0=0, op1=0, op2=0, r=3, t=0, s=4 */
static uint32_t rfwo_insn(void) {
    return rrr(0, 0, 3, 4, 0);
}

/* RFWU: op0=0, op1=0, op2=0, r=3, t=0, s=5 */
static uint32_t rfwu_insn(void) {
    return rrr(0, 0, 3, 5, 0);
}

/* ROTW: op0=0, op1=0, op2=4 (ST1), r=8, s=0, t=imm4 */
static uint32_t rotw_insn(int imm4) {
    return rrr(4, 0, 8, 0, imm4 & 0xF);
}

/* NOP: for padding */
static uint32_t nop_insn(void) {
    return rrr(0, 0, 2, 0, 15);
}

/* Helper: set up cpu for windowed tests.
 * Unlike setup(), this enables WOE and sets windowstart=1. */
static void setup_windowed(xtensa_cpu_t *cpu) {
    setup(cpu);
    /* Most tests below exercise the legacy synthesized path deliberately;
     * architectural-vector cases opt in explicitly at their setup sites. */
    cpu->real_window_vectors = false;
    cpu->running = true;
    cpu->ps = (1 << 18) | (1 << 4); /* WOE=1, EXCM=1 */
    cpu->windowbase = 0;
    cpu->windowstart = 1; /* window 0 valid */
}

/* ===== CALL4 + ENTRY + RETW round trip ===== */

TEST(call4_entry_retw) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    uint32_t sp_val = BASE + 0x1000;

    /* Set up caller's a1 (SP) */
    ar_write(&cpu, 1, sp_val);

    /* At BASE: CALL4 to BASE+0x40
     * offset = target/4 - (pc/4 + 1) = (BASE+0x40)/4 - (BASE/4 + 1) = 0x10 - 1 = 0xF */
    put_insn3(&cpu, BASE, calln_insn(1, 0xF));

    /* At BASE+0x40: ENTRY a1, 32 */
    put_insn3(&cpu, BASE + 0x40, entry_insn(1, 32));

    /* At BASE+0x43: RETW */
    put_insn3(&cpu, BASE + 0x43, retw_insn());

    /* Step 1: CALL4 */
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.pc, BASE + 0x40);
    ASSERT_EQ(XT_PS_CALLINC(cpu.ps), 1);
    /* a4 should have return address: (1 << 30) | (BASE+3) */
    ASSERT_EQ(ar_read(&cpu, 4), (1u << 30) | ((BASE + 3) & 0x3FFFFFFF));

    /* Step 2: ENTRY a1, 32 — rotates window by 1 */
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.windowbase, 1);
    ASSERT_EQ(cpu.windowstart & (1u << 1), (1u << 1));
    ASSERT_EQ(XT_PS_OWB(cpu.ps), 0);
    /* ENTRY leaves PS.CALLINC alone -- only CALLn/CALLXn write it. This
     * assertion used to require 0, matching what the emulator did rather than
     * what the ISA says, and that difference is not academic:
     * xthal_window_spill is one `call12` followed by a run of bare ENTRYs,
     * each relying on CALLINC still holding 3 to rotate another three
     * windows. Clearing it collapsed the walk to its first rotation. */
    ASSERT_EQ(XT_PS_CALLINC(cpu.ps), 1);
    /* New a1 = old a1 - 32 = sp_val - 32 */
    ASSERT_EQ(ar_read(&cpu, 1), sp_val - 32);

    /* Step 3: RETW — rotate back */
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.windowbase, 0);
    /* PC restored from a0[29:0] with high bits from RETW's PC */
    ASSERT_EQ(cpu.pc, BASE + 3);

    teardown(&cpu);
}

/* ===== CALL8 round trip ===== */

TEST(call8_entry_retw) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    uint32_t sp_val = BASE + 0x1000;

    ar_write(&cpu, 1, sp_val);

    /* CALL8 to BASE+0x80: offset = (BASE+0x80)/4 - (BASE/4 + 1) = 0x20 - 1 = 0x1F */
    put_insn3(&cpu, BASE, calln_insn(2, 0x1F));
    put_insn3(&cpu, BASE + 0x80, entry_insn(1, 64));
    put_insn3(&cpu, BASE + 0x83, retw_insn());

    /* CALL8 */
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.pc, BASE + 0x80);
    ASSERT_EQ(XT_PS_CALLINC(cpu.ps), 2);
    /* a8 has return addr: (2 << 30) | (BASE+3) */
    ASSERT_EQ(ar_read(&cpu, 8), (2u << 30) | ((BASE + 3) & 0x3FFFFFFF));

    /* ENTRY — rotates by 2 */
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.windowbase, 2);
    ASSERT_EQ(ar_read(&cpu, 1), sp_val - 64);

    /* RETW — n=2 from a0[31:30] */
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.windowbase, 0);
    ASSERT_EQ(cpu.pc, BASE + 3);

    teardown(&cpu);
}

/* ===== CALL12 round trip ===== */

TEST(call12_entry_retw) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    uint32_t sp_val = BASE + 0x1000;

    ar_write(&cpu, 1, sp_val);

    /* CALL12 to BASE+0xC0: offset = (BASE+0xC0)/4 - (BASE/4 + 1) = 0x30 - 1 = 0x2F */
    put_insn3(&cpu, BASE, calln_insn(3, 0x2F));
    put_insn3(&cpu, BASE + 0xC0, entry_insn(1, 48));
    put_insn3(&cpu, BASE + 0xC3, retw_insn());

    xtensa_step(&cpu);
    ASSERT_EQ(cpu.pc, BASE + 0xC0);
    ASSERT_EQ(XT_PS_CALLINC(cpu.ps), 3);
    ASSERT_EQ(ar_read(&cpu, 12), (3u << 30) | ((BASE + 3) & 0x3FFFFFFF));

    xtensa_step(&cpu);
    ASSERT_EQ(cpu.windowbase, 3);
    ASSERT_EQ(ar_read(&cpu, 1), sp_val - 48);

    xtensa_step(&cpu);
    ASSERT_EQ(cpu.windowbase, 0);
    ASSERT_EQ(cpu.pc, BASE + 3);

    teardown(&cpu);
}

/* ===== CALLX4 round trip ===== */

TEST(callx4_round_trip) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    uint32_t sp_val = BASE + 0x1000;
    uint32_t target = BASE + 0x100;

    ar_write(&cpu, 1, sp_val);
    ar_write(&cpu, 2, target); /* target address in a2 */

    /* CALLX4 a2 */
    put_insn3(&cpu, BASE, callxn_insn(1, 2));
    put_insn3(&cpu, target, entry_insn(1, 32));
    put_insn3(&cpu, target + 3, retw_insn());

    xtensa_step(&cpu);
    ASSERT_EQ(cpu.pc, target);
    ASSERT_EQ(XT_PS_CALLINC(cpu.ps), 1);

    xtensa_step(&cpu);
    ASSERT_EQ(cpu.windowbase, 1);

    xtensa_step(&cpu);
    ASSERT_EQ(cpu.windowbase, 0);
    ASSERT_EQ(cpu.pc, BASE + 3);

    teardown(&cpu);
}

/* ===== ENTRY frame allocation ===== */

TEST(entry_frame_alloc) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    uint32_t sp_val = BASE + 0x2000;

    ar_write(&cpu, 1, sp_val);

    /* CALL4, then ENTRY with various frame sizes */
    put_insn3(&cpu, BASE, calln_insn(1, 0xF));
    put_insn3(&cpu, BASE + 0x40, entry_insn(1, 128));

    xtensa_step(&cpu); /* CALL4 */
    xtensa_step(&cpu); /* ENTRY */

    ASSERT_EQ(ar_read(&cpu, 1), sp_val - 128);

    teardown(&cpu);
}

/* A direct-to-application frontend jumps to a function which expects to have
 * been called by the bootloader. The first ENTRY therefore builds a synthetic
 * root link using the target's own SRAM map. In particular, S3 DRAM lives at
 * 0x3fc..., outside the classic-only range this path originally recognized. */
TEST(direct_entry_seeds_target_sram_root) {
    const flexe_target_id_t targets[] = {
        FLEXE_TARGET_ESP32,
        FLEXE_TARGET_ESP32S3,
    };

    for (unsigned i = 0; i < sizeof(targets) / sizeof(targets[0]); i++) {
        const flexe_target_desc_t *target = flexe_target_by_id(targets[i]);
        xtensa_cpu_t cpu;
        uint32_t pc = target->iram_start;
        uint32_t initial_sp = flexe_target_bootstrap_stack(target, 0);
        uint32_t frame_sp = initial_sp - 112u;

        xtensa_cpu_reset_for_target(&cpu, target);
        cpu.mem = mem_create_for_target(target);
        ASSERT_TRUE(cpu.mem != NULL);
        if (!cpu.mem) continue;
        cpu.pc = pc;
        cpu.real_window_vectors = false;
        XT_PS_SET_EXCM(cpu.ps, 0);
        ar_write(&cpu, 1, initial_sp);
        cpu.seed_entry_link = true;
        put_insn3(&cpu, pc, entry_insn(1, 112u));

        ASSERT_EQ(xtensa_step(&cpu), 0);
        ASSERT_EQ(ar_read(&cpu, 1), frame_sp);
        ASSERT_FALSE(cpu.seed_entry_link);
        ASSERT_EQ(mem_read32(cpu.mem, frame_sp - 16u), 0u);
        ASSERT_EQ(mem_read32(cpu.mem, frame_sp - 12u), initial_sp);
        ASSERT_EQ(mem_unmapped_count(cpu.mem), 0u);
        mem_destroy(cpu.mem);
    }
}

/* ===== RETW restores window ===== */

TEST(retw_restores_window) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    uint32_t sp_val = BASE + 0x1000;

    ar_write(&cpu, 1, sp_val);
    ar_write(&cpu, 3, 0xDEADBEEF); /* a value that should survive */

    put_insn3(&cpu, BASE, calln_insn(1, 0xF));
    put_insn3(&cpu, BASE + 0x40, entry_insn(1, 32));
    put_insn3(&cpu, BASE + 0x43, retw_insn());

    xtensa_step(&cpu); /* CALL4 */
    xtensa_step(&cpu); /* ENTRY */

    /* In callee window, write something */
    ar_write(&cpu, 2, 0x12345678);

    xtensa_step(&cpu); /* RETW */

    /* Back in caller — a3 should still be intact */
    ASSERT_EQ(cpu.windowbase, 0);
    ASSERT_EQ(ar_read(&cpu, 3), 0xDEADBEEF);

    teardown(&cpu);
}

/* A RETW that had to underflow-fill leaves the window it filled marked live,
 * exactly as the hardware round trip does: the underflow handler ends in RFWU,
 * and RFWU sets WindowStart for the window it just restored (see rfwu_basic)
 * before the RETW completes. synth_underflow_fill() already does this; there
 * was no test saying it must.
 *
 * Worth pinning because losing it is invisible until something returns into
 * the same window twice, and one real workload does that constantly:
 * Tasmota's Berry interpreter longjmps with `wsr.windowstart 1<<wb`, declaring
 * every other window spilled, so its landing frame always arrives through a
 * fill. If the bit were left clear that frame would keep running as if
 * spilled, and the next return out of it would underflow again against a save
 * area nothing had written. */
TEST(retw_underflow_marks_window_live) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    uint32_t sp_val = BASE + 0x1000;

    /* Stand in the callee (window 1) with the caller's window 0 spilled. */
    cpu.windowbase = 1;
    cpu.windowstart = (1u << 1);
    cpu.window_callsize[1] = 1;
    ar_write(&cpu, 1, sp_val - 32);                       /* callee SP */
    ar_write(&cpu, 0, (1u << 30) | ((BASE + 3) & 0x3FFFFFFFu));

    /* The caller's a0-a3, where the overflow vector would have put them. */
    mem_write32(cpu.mem, sp_val - 32 - 16, (1u << 30) | (BASE & 0x3FFFFFFFu));
    mem_write32(cpu.mem, sp_val - 32 - 12, sp_val);
    mem_write32(cpu.mem, sp_val - 32 - 8,  0xA5A5A5A5u);
    mem_write32(cpu.mem, sp_val - 32 - 4,  0x5A5A5A5Au);

    put_insn3(&cpu, BASE + 0x40, retw_insn());
    cpu.pc = BASE + 0x40;
    xtensa_step(&cpu);

    ASSERT_EQ(cpu.windowbase, 0);
    ASSERT_TRUE(cpu.windowstart & (1u << 0));   /* filled window is live */
    ASSERT_EQ(cpu.windowstart & (1u << 1), 0u); /* returning window is not */
    ASSERT_EQ(ar_read(&cpu, 1), sp_val);
    ASSERT_EQ(cpu.pc, BASE + 3);

    teardown(&cpu);
}

/* ===== Deep CALL4 chain — triggers overflow spill ===== */

TEST(deep_call4_chain) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);

    /* We'll chain 5 CALL4s. With 16 windows and CALL4 rotating by 1 each,
     * window indices 0..4 will be used. No overflow until we exceed 16,
     * but let's chain enough that overflow check logic is exercised.
     * With callinc=1 per call, after ENTRY: new_wb+1..new_wb+3 are checked.
     */

    /* Set up stacks for each level */
    uint32_t stack[6];
    for (int i = 0; i < 6; i++)
        stack[i] = BASE + 0x4000 + i * 0x200;

    /* Level 0: caller */
    ar_write(&cpu, 1, stack[0]);

    /* Layout:
     * BASE+0x000: CALL4 → BASE+0x100
     * BASE+0x100: ENTRY a1,32; CALL4 → BASE+0x200
     * BASE+0x200: ENTRY a1,32; CALL4 → BASE+0x300
     * BASE+0x300: ENTRY a1,32; CALL4 → BASE+0x400
     * BASE+0x400: ENTRY a1,32; CALL4 → BASE+0x500
     * BASE+0x500: ENTRY a1,32; NOP (stops here)
     */
    for (int i = 0; i < 6; i++) {
        uint32_t addr = BASE + i * 0x100;
        if (i == 0) {
            /* First call */
            int32_t off = (int32_t)((BASE + 0x100) / 4 - (BASE / 4 + 1));
            put_insn3(&cpu, addr, calln_insn(1, off));
        } else {
            /* ENTRY a1, 32 */
            put_insn3(&cpu, addr, entry_insn(1, 32));
            if (i < 5) {
                /* CALL4 to next level */
                uint32_t next = BASE + (i + 1) * 0x100;
                int32_t off = (int32_t)(next / 4 - ((addr + 3) / 4 + 1));
                put_insn3(&cpu, addr + 3, calln_insn(1, off));
            } else {
                /* Last level: just NOP */
                put_insn3(&cpu, addr + 3, nop_insn());
            }
        }
    }

    /* Execute: CALL4 */
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.pc, BASE + 0x100);

    /* Execute all ENTRY + CALL4 pairs */
    for (int i = 1; i < 6; i++) {
        xtensa_step(&cpu); /* ENTRY */
        ASSERT_EQ(cpu.windowbase, (uint32_t)i);
        ASSERT_EQ(cpu.windowstart & (1u << i), (1u << i));

        if (i < 5) {
            xtensa_step(&cpu); /* CALL4 */
        } else {
            xtensa_step(&cpu); /* NOP at last level */
        }
    }

    /* Verify all 6 windows are marked active */
    for (int i = 0; i <= 5; i++) {
        ASSERT_TRUE(cpu.windowstart & (1u << i));
    }

    teardown(&cpu);
}

/* ===== Deep CALL4 return — verify register restore ===== */

TEST(deep_call4_return) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);

    uint32_t sp_val = BASE + 0x4000;
    ar_write(&cpu, 1, sp_val);

    /* 3-deep call chain: CALL4 → ENTRY → CALL4 → ENTRY → CALL4 → ENTRY → RETW → RETW → RETW */
    /* BASE+0x000: CALL4 → BASE+0x100 */
    int32_t off1 = (int32_t)((BASE + 0x100) / 4 - (BASE / 4 + 1));
    put_insn3(&cpu, BASE, calln_insn(1, off1));

    /* BASE+0x100: ENTRY a1,32; CALL4 → BASE+0x200 */
    put_insn3(&cpu, BASE + 0x100, entry_insn(1, 32));
    int32_t off2 = (int32_t)((BASE + 0x200) / 4 - ((BASE + 0x103) / 4 + 1));
    put_insn3(&cpu, BASE + 0x103, calln_insn(1, off2));

    /* BASE+0x200: ENTRY a1,32; CALL4 → BASE+0x300 */
    put_insn3(&cpu, BASE + 0x200, entry_insn(1, 32));
    int32_t off3 = (int32_t)((BASE + 0x300) / 4 - ((BASE + 0x203) / 4 + 1));
    put_insn3(&cpu, BASE + 0x203, calln_insn(1, off3));

    /* BASE+0x300: ENTRY a1,32; RETW */
    put_insn3(&cpu, BASE + 0x300, entry_insn(1, 32));
    put_insn3(&cpu, BASE + 0x303, retw_insn());

    /* BASE+0x106: RETW (return from level 1) */
    put_insn3(&cpu, BASE + 0x106, retw_insn());

    /* BASE+0x206: RETW (return from level 2) */
    put_insn3(&cpu, BASE + 0x206, retw_insn());

    /* Execute forward: 3 CALL4 + 3 ENTRY */
    for (int i = 0; i < 3; i++) {
        xtensa_step(&cpu); /* CALL4 */
        xtensa_step(&cpu); /* ENTRY */
    }
    ASSERT_EQ(cpu.windowbase, 3);

    /* Now return through all levels */
    xtensa_step(&cpu); /* RETW from level 3 */
    ASSERT_EQ(cpu.windowbase, 2);

    xtensa_step(&cpu); /* RETW from level 2 */
    ASSERT_EQ(cpu.windowbase, 1);

    xtensa_step(&cpu); /* RETW from level 1 */
    ASSERT_EQ(cpu.windowbase, 0);

    /* Verify we're back at caller's next instruction */
    ASSERT_EQ(cpu.pc, BASE + 3);

    teardown(&cpu);
}

/* ===== CALL8 overflow ===== */

TEST(call8_overflow) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);

    /* CALL8 uses callinc=2. After 8 CALL8s we'd wrap 16 windows.
     * Let's do 4 CALL8s: WB goes 0→2→4→6→8. That's 5 windows active.
     * At WB=6, overflow check sees WB+2+1..+3 = 9,10,11 — all clear, no spill.
     * Let's just verify the chain works. */

    uint32_t sp_val = BASE + 0x8000;
    ar_write(&cpu, 1, sp_val);

    /* CALL8 to BASE+0x200 */
    int32_t off = (int32_t)((BASE + 0x200) / 4 - (BASE / 4 + 1));
    put_insn3(&cpu, BASE, calln_insn(2, off));
    put_insn3(&cpu, BASE + 0x200, entry_insn(1, 64));
    put_insn3(&cpu, BASE + 0x203, retw_insn());

    xtensa_step(&cpu); /* CALL8 */
    ASSERT_EQ(cpu.pc, BASE + 0x200);
    ASSERT_EQ(XT_PS_CALLINC(cpu.ps), 2);

    xtensa_step(&cpu); /* ENTRY */
    ASSERT_EQ(cpu.windowbase, 2);
    ASSERT_EQ(ar_read(&cpu, 1), sp_val - 64);

    xtensa_step(&cpu); /* RETW, n=2 */
    ASSERT_EQ(cpu.windowbase, 0);

    teardown(&cpu);
}

/* ===== Mixed CALL chain (CALL4 then CALL8) ===== */

TEST(mixed_call_chain) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    uint32_t sp_val = BASE + 0x4000;
    ar_write(&cpu, 1, sp_val);

    /* CALL4 → ENTRY → CALL8 → ENTRY → RETW → RETW */

    /* CALL4 to BASE+0x100 */
    int32_t off1 = (int32_t)((BASE + 0x100) / 4 - (BASE / 4 + 1));
    put_insn3(&cpu, BASE, calln_insn(1, off1));

    /* Level 1: ENTRY a1,32; CALL8 to BASE+0x300 */
    put_insn3(&cpu, BASE + 0x100, entry_insn(1, 32));
    int32_t off2 = (int32_t)((BASE + 0x300) / 4 - ((BASE + 0x103) / 4 + 1));
    put_insn3(&cpu, BASE + 0x103, calln_insn(2, off2));

    /* Level 2: ENTRY a1,64; RETW */
    put_insn3(&cpu, BASE + 0x300, entry_insn(1, 64));
    put_insn3(&cpu, BASE + 0x303, retw_insn());

    /* Level 1 return: RETW */
    put_insn3(&cpu, BASE + 0x106, retw_insn());

    xtensa_step(&cpu); /* CALL4 */
    xtensa_step(&cpu); /* ENTRY, WB=1 */
    ASSERT_EQ(cpu.windowbase, 1);

    xtensa_step(&cpu); /* CALL8 */
    xtensa_step(&cpu); /* ENTRY, WB=3 */
    ASSERT_EQ(cpu.windowbase, 3);

    xtensa_step(&cpu); /* RETW from level 2, n=2, WB=1 */
    ASSERT_EQ(cpu.windowbase, 1);

    xtensa_step(&cpu); /* RETW from level 1, n=1, WB=0 */
    ASSERT_EQ(cpu.windowbase, 0);
    ASSERT_EQ(cpu.pc, BASE + 3);

    teardown(&cpu);
}

/* ===== MOVSP triggers spill ===== */

/* Architectural MOVSP is a register move, not a stack-frame memcpy.  Marauder
 * restores its pre-alloca SP with MOVSP; copying the dynamic frame's 48-byte
 * save area over the restored one destroys [sp-12], which WindowUnderflow8
 * later follows to reload a4-a7. */
TEST(movsp_vectors_preserve_stack_memory) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    const uint32_t old_sp = BASE + 0x3800;
    const uint32_t new_sp = BASE + 0x3400;

    cpu.real_window_vectors = true;
    cpu.windowbase = 4;
    cpu.windowstart = (1u << 2) | (1u << 4); /* call8 caller is live */
    XT_PS_SET_EXCM(cpu.ps, 0);
    ar_write(&cpu, 1, old_sp);
    ar_write(&cpu, 2, new_sp);
    for (uint32_t off = 4; off <= 48; off += 4) {
        mem_write32(cpu.mem, old_sp - off, 0xA1000000u | off);
        mem_write32(cpu.mem, new_sp - off, 0xB2000000u | off);
    }

    put_insn3(&cpu, BASE, movsp_insn(1, 2));
    xtensa_step(&cpu);

    ASSERT_EQ(ar_read(&cpu, 1), new_sp);
    for (uint32_t off = 4; off <= 48; off += 4) {
        ASSERT_EQ(mem_read32(cpu.mem, old_sp - off), 0xA1000000u | off);
        ASSERT_EQ(mem_read32(cpu.mem, new_sp - off), 0xB2000000u | off);
    }

    teardown(&cpu);
}

/* If every possible caller window is spilled, MOVSP traps before changing SP.
 * The guest's Alloca handler fills one caller and returns through RFWU, after
 * which the retried MOVSP can safely change the stack pointer. */
TEST(movsp_vectors_raise_alloca) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    const uint32_t old_sp = BASE + 0x3800;
    const uint32_t new_sp = BASE + 0x3400;

    cpu.real_window_vectors = true;
    cpu.vecbase = BASE;
    cpu.windowbase = 4;
    cpu.windowstart = 1u << 4;
    XT_PS_SET_EXCM(cpu.ps, 0);
    cpu.ps |= 1u << 5; /* user mode selects UserExceptionVector */
    ar_write(&cpu, 1, old_sp);
    ar_write(&cpu, 2, new_sp);
    mem_write32(cpu.mem, old_sp - 12, 0xA5A5A5A5u);
    mem_write32(cpu.mem, new_sp - 12, 0x5A5A5A5Au);

    put_insn3(&cpu, BASE, movsp_insn(1, 2));
    xtensa_step(&cpu);

    ASSERT_EQ(cpu.pc, BASE + VECOFS_USER_EXC);
    ASSERT_EQ(cpu.epc[0], BASE);
    ASSERT_EQ(cpu.exccause, EXCCAUSE_ALLOCA);
    ASSERT_TRUE(XT_PS_EXCM(cpu.ps));
    ASSERT_EQ(ar_read(&cpu, 1), old_sp);
    ASSERT_EQ(mem_read32(cpu.mem, old_sp - 12), 0xA5A5A5A5u);
    ASSERT_EQ(mem_read32(cpu.mem, new_sp - 12), 0x5A5A5A5Au);

    teardown(&cpu);
}

TEST(movsp_triggers_spill) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);

    /* Set up: window 0 is current (WB=1), window 0 has windowstart set.
     * MOVSP should spill window 0 since it's below. */
    cpu.windowbase = 1;
    cpu.windowstart = (1u << 0) | (1u << 1); /* windows 0 and 1 active */

    /* Put some known values in window 0's physical regs */
    uint32_t sp0 = BASE + 0x2000;
    cpu.ar[0] = (1u << 30) | 0x1000; /* window 0's a0 (CALL4 ret addr) */
    cpu.ar[1] = sp0;                  /* window 0's a1 (SP) */
    cpu.ar[2] = 0xAAAA;
    cpu.ar[3] = 0xBBBB;

    /* Current window (WB=1): set a1 to some value, a2 to something */
    ar_write(&cpu, 1, BASE + 0x3000);
    ar_write(&cpu, 2, 0x42);

    /* MOVSP a3, a1 */
    put_insn3(&cpu, BASE, movsp_insn(3, 1));
    xtensa_step(&cpu);

    /* a3 should have a1's value */
    ASSERT_EQ(ar_read(&cpu, 3), BASE + 0x3000);

    /* Window 0 should have been spilled: its WS bit cleared */
    ASSERT_FALSE(cpu.windowstart & (1u << 0));

    /* Check spilled values in memory at callee's SP - 16 (hardware convention) */
    uint32_t callee_sp = BASE + 0x3000;
    ASSERT_EQ(mem_read32(cpu.mem, callee_sp - 16 + 0), (1u << 30) | 0x1000); /* a0 */
    ASSERT_EQ(mem_read32(cpu.mem, callee_sp - 16 + 4), sp0);                  /* a1 */
    ASSERT_EQ(mem_read32(cpu.mem, callee_sp - 16 + 8), 0xAAAA);               /* a2 */
    ASSERT_EQ(mem_read32(cpu.mem, callee_sp - 16 + 12), 0xBBBB);              /* a3 */

    teardown(&cpu);
}

/* ===== ROTW basic ===== */

TEST(rotw_basic) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    cpu.windowbase = 3;

    /* ROTW -2 (imm4 = -2 sign-extended = 0xE in 4 bits) */
    put_insn3(&cpu, BASE, rotw_insn(0xE)); /* 0xE = -2 in 4-bit signed */
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.windowbase, 1);

    /* ROTW +3 */
    put_insn3(&cpu, cpu.pc, rotw_insn(3));
    xtensa_step(&cpu);
    ASSERT_EQ(cpu.windowbase, 4);

    teardown(&cpu);
}

/* In architectural-vector mode ROTW only rotates WINDOWBASE.  The guest's
 * AllocaCause handler uses two ROTW -1 instructions while EXCM is set; running
 * the synthesized spill helper there clears the interrupted frame's live bit
 * and makes the retried MOVSP corrupt a later return. */
TEST(rotw_vectors_preserve_windowstart) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    cpu.real_window_vectors = true;
    cpu.windowbase = 6;
    cpu.windowstart = 1u << 7;
    XT_PS_SET_EXCM(cpu.ps, 1);

    put_insn3(&cpu, BASE, rotw_insn(0xF)); /* -1 */
    xtensa_step(&cpu);

    ASSERT_EQ(cpu.windowbase, 5);
    ASSERT_EQ(cpu.windowstart, 1u << 7);

    teardown(&cpu);
}

/* Overflow width comes from the next live WINDOWSTART bit, not Flexe's
 * synthesized callsize bookkeeping.  Here stale metadata says window 2 is the
 * callee of the colliding window 1, but the architectural state says the next
 * live frame is window 3: distance two, therefore WindowOverflow8. */
TEST(overflow_vector_uses_windowstart_distance) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    cpu.real_window_vectors = true;
    cpu.vecbase = BASE;
    cpu.windowbase = 0;
    cpu.windowstart = (1u << 0) | (1u << 1) | (1u << 3);
    cpu.window_callsize[2] = 1; /* stale synthesized metadata */
    XT_PS_SET_EXCM(cpu.ps, 0);

    put_insn3(&cpu, BASE, rrr(1, 0, 12, 12, 12)); /* and a12,a12,a12 */
    xtensa_step(&cpu);

    ASSERT_EQ(cpu.pc, BASE + VECOFS_WINDOW_OVERFLOW8);
    ASSERT_EQ(cpu.epc[0], BASE);
    ASSERT_EQ(cpu.windowbase, 1);
    ASSERT_EQ(XT_PS_OWB(cpu.ps), 0);
    ASSERT_TRUE(XT_PS_EXCM(cpu.ps));

    teardown(&cpu);
}

/* Every RRI8 instruction that touches a4 must fault while the window above is
 * live, instead of using the caller register that occupies it. */
TEST(rri8_high_register_raises_overflow) {
    static const uint8_t ops[] = {
        0x0, 0x1, 0x2, /* L8UI, L16UI, L32I */
        0x4, 0x5, 0x6, /* S8I, S16I, S32I */
        0x9, 0xA, 0xB, /* L16SI, MOVI, L32AI */
        0xC, 0xD, 0xE, 0xF, /* ADDI, ADDMI, S32C1I, S32RI */
    };
    for (unsigned i = 0; i < sizeof(ops); i++) {
        xtensa_cpu_t cpu; setup_windowed(&cpu);
        cpu.real_window_vectors = true;
        cpu.vecbase = BASE;
        cpu.windowbase = 0;
        cpu.windowstart = (1u << 0) | (1u << 1);
        XT_PS_SET_EXCM(cpu.ps, 0);
        ar_write(&cpu, 2, BASE + 0x1000);
        cpu.ar[4] = 0xCAFEF00Du; /* live caller's a0 */

        put_insn3(&cpu, BASE, /* op a4, a2, 0 */
                  ((uint32_t)ops[i] << 12) | (2u << 8) | (4u << 4) | 2u);
        xtensa_step(&cpu);

        ASSERT_EQ(cpu.epc[0], BASE);
        ASSERT_EQ(cpu.windowbase, 1);
        ASSERT_TRUE(XT_PS_EXCM(cpu.ps));
        ASSERT_EQ(cpu.ar[4], 0xCAFEF00Du);
        teardown(&cpu);
    }
}

/* An ENTRY whose destination window is live must fault before changing any
 * architectural register.  The destination of `entry a1, 32` after CALL8 is
 * physical window 2's a1 -- precisely the SP the Overflow8 vector needs in
 * order to save that live frame. */
TEST(entry_overflow_is_restartable) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    const uint32_t caller_sp = BASE + 0x5000;
    const uint32_t live_sp = BASE + 0x6400;

    cpu.real_window_vectors = true;
    cpu.vecbase = BASE;
    cpu.windowbase = 0;
    cpu.windowstart = (1u << 0) | (1u << 2) | (1u << 4);
    XT_PS_SET_CALLINC(cpu.ps, 2);
    XT_PS_SET_EXCM(cpu.ps, 0);
    ar_write(&cpu, 1, caller_sp);
    cpu.ar[2 * 4 + 1] = live_sp;

    put_insn3(&cpu, BASE, entry_insn(1, 32));
    xtensa_step(&cpu);

    ASSERT_EQ(cpu.pc, BASE + VECOFS_WINDOW_OVERFLOW8);
    ASSERT_EQ(cpu.epc[0], BASE);
    ASSERT_EQ(cpu.windowbase, 2);
    ASSERT_EQ(cpu.ar[2 * 4 + 1], live_sp);
    ASSERT_EQ(cpu.windowstart, (1u << 0) | (1u << 2) | (1u << 4));

    teardown(&cpu);
}

/* ===== L32E basic ===== */

TEST(l32e_basic) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    uint32_t base_addr = BASE + 0x1000;

    ar_write(&cpu, 2, base_addr);

    /* Store a value at base_addr - 64 + 0*4 = base_addr - 64 */
    mem_write32(cpu.mem, base_addr - 64, 0xCAFEBABE);

    /* L32E a3, a2, -64 (r=0) */
    put_insn3(&cpu, BASE, l32e_insn(3, 2, 0));
    xtensa_step(&cpu);

    ASSERT_EQ(ar_read(&cpu, 3), 0xCAFEBABE);

    teardown(&cpu);
}

/* ===== S32E basic ===== */

TEST(s32e_basic) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    uint32_t base_addr = BASE + 0x1000;

    ar_write(&cpu, 2, base_addr);
    ar_write(&cpu, 3, 0xDEADC0DE);

    /* S32E a3, a2, -60 (r=1 → offset = 1*4 - 64 = -60) */
    put_insn3(&cpu, BASE, s32e_insn(3, 2, 1));
    xtensa_step(&cpu);

    ASSERT_EQ(mem_read32(cpu.mem, base_addr - 60), 0xDEADC0DE);

    teardown(&cpu);
}

/* ===== L32E / S32E round trip ===== */

TEST(l32e_s32e_round_trip) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    uint32_t base_addr = BASE + 0x1000;

    ar_write(&cpu, 2, base_addr);
    ar_write(&cpu, 4, 0x12345678);

    /* S32E a4, a2, -56 (r=2 → 2*4-64=-56) */
    put_insn3(&cpu, BASE, s32e_insn(4, 2, 2));
    xtensa_step(&cpu);

    /* L32E a5, a2, -56 */
    put_insn3(&cpu, cpu.pc, l32e_insn(5, 2, 2));
    xtensa_step(&cpu);

    ASSERT_EQ(ar_read(&cpu, 5), 0x12345678);

    teardown(&cpu);
}

/* ===== RFWO basic ===== */

TEST(rfwo_basic) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);

    /* Set up state for RFWO:
     * WB=3, OWB=1 (stored in PS), EPC[1]=some address
     * RFWO: clear WS[WB], set WB=OWB, clear EXCM, jump to EPC[1] */
    cpu.windowbase = 3;
    cpu.windowstart = (1u << 3) | (1u << 1);
    XT_PS_SET_OWB(cpu.ps, 1);
    XT_PS_SET_EXCM(cpu.ps, 1);
    cpu.epc[0] = BASE + 0x500;

    put_insn3(&cpu, BASE, rfwo_insn());
    xtensa_step(&cpu);

    ASSERT_EQ(cpu.windowbase, 1);
    ASSERT_FALSE(cpu.windowstart & (1u << 3)); /* WS[3] cleared */
    ASSERT_TRUE(cpu.windowstart & (1u << 1));  /* WS[1] unchanged */
    ASSERT_EQ(XT_PS_EXCM(cpu.ps), 0);
    ASSERT_EQ(cpu.pc, BASE + 0x500);

    teardown(&cpu);
}

/* ===== RFWU basic ===== */

TEST(rfwu_basic) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);

    /* RFWU: set WS[WB], WB=OWB, clear EXCM, jump to EPC[1] */
    cpu.windowbase = 5;
    cpu.windowstart = (1u << 0); /* only window 0 */
    XT_PS_SET_OWB(cpu.ps, 2);
    XT_PS_SET_EXCM(cpu.ps, 1);
    cpu.epc[0] = BASE + 0x600;

    put_insn3(&cpu, BASE, rfwu_insn());
    xtensa_step(&cpu);

    ASSERT_EQ(cpu.windowbase, 2);
    ASSERT_TRUE(cpu.windowstart & (1u << 5));  /* WS[5] set */
    ASSERT_EQ(XT_PS_EXCM(cpu.ps), 0);
    ASSERT_EQ(cpu.pc, BASE + 0x600);

    teardown(&cpu);
}

/* Compare the native vector primitive against the exact six instruction
 * sequences used by the classic ESP32 vectors.  Wider vectors follow the
 * linked save-area pointer at [a1-12], so this also checks the temporary
 * a0/a7/a11 register behavior and both halves of call8/call12 frames. */
TEST(fast_window_vectors_match_guest_code) {
    static const uint8_t overflow4[] = {
        0x00, 0xC5, 0x49, 0x10, 0xD5, 0x49, 0x20, 0xE5, 0x49,
        0x30, 0xF5, 0x49, 0x00, 0x34, 0x00,
    };
    static const uint8_t underflow4[] = {
        0x00, 0xC5, 0x09, 0x10, 0xD5, 0x09, 0x20, 0xE5, 0x09,
        0x30, 0xF5, 0x09, 0x00, 0x35, 0x00,
    };
    static const uint8_t overflow8[] = {
        0x00, 0xC9, 0x49, 0x00, 0xD1, 0x09, 0x10, 0xD9, 0x49,
        0x20, 0xE9, 0x49, 0x30, 0xF9, 0x49, 0x40, 0x80, 0x49,
        0x50, 0x90, 0x49, 0x60, 0xA0, 0x49, 0x70, 0xB0, 0x49,
        0x00, 0x34, 0x00,
    };
    static const uint8_t underflow8[] = {
        0x00, 0xC9, 0x09, 0x10, 0xD9, 0x09, 0x20, 0xE9, 0x09,
        0x70, 0xD1, 0x09, 0x30, 0xF9, 0x09, 0x40, 0x87, 0x09,
        0x50, 0x97, 0x09, 0x60, 0xA7, 0x09, 0x70, 0xB7, 0x09,
        0x00, 0x35, 0x00,
    };
    static const uint8_t overflow12[] = {
        0x00, 0xCD, 0x49, 0x00, 0xD1, 0x09, 0x10, 0xDD, 0x49,
        0x20, 0xED, 0x49, 0x30, 0xFD, 0x49, 0x40, 0x40, 0x49,
        0x50, 0x50, 0x49, 0x60, 0x60, 0x49, 0x70, 0x70, 0x49,
        0x80, 0x80, 0x49, 0x90, 0x90, 0x49, 0xA0, 0xA0, 0x49,
        0xB0, 0xB0, 0x49, 0x00, 0x34, 0x00,
    };
    static const uint8_t underflow12[] = {
        0x00, 0xCD, 0x09, 0x10, 0xDD, 0x09, 0x20, 0xED, 0x09,
        0xB0, 0xD1, 0x09, 0x30, 0xFD, 0x09, 0x40, 0x4B, 0x09,
        0x50, 0x5B, 0x09, 0x60, 0x6B, 0x09, 0x70, 0x7B, 0x09,
        0x80, 0x8B, 0x09, 0x90, 0x9B, 0x09, 0xA0, 0xAB, 0x09,
        0xB0, 0xBB, 0x09, 0x00, 0x35, 0x00,
    };
    const struct {
        unsigned regs;
        bool underflow;
        const uint8_t *code;
        size_t code_size;
    } cases[] = {
        {4u, false, overflow4, sizeof(overflow4)},
        {4u, true, underflow4, sizeof(underflow4)},
        {8u, false, overflow8, sizeof(overflow8)},
        {8u, true, underflow8, sizeof(underflow8)},
        {12u, false, overflow12, sizeof(overflow12)},
        {12u, true, underflow12, sizeof(underflow12)},
    };

    for (unsigned c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
        xtensa_cpu_t reference, native;
        setup_windowed(&reference);
        setup_windowed(&native);
        reference.real_window_vectors = true;
        native.real_window_vectors = true;
        reference.windowbase = native.windowbase = 5u;
        reference.windowstart = native.windowstart =
            cases[c].underflow ? (1u << 2) : (1u << 2) | (1u << 5);
        reference.ps = native.ps = (1u << 18) | (1u << 4);
        XT_PS_SET_OWB(reference.ps, 2u);
        XT_PS_SET_OWB(native.ps, 2u);
        reference.epc[0] = native.epc[0] = BASE + 0x700u;
        reference.pc = native.pc = BASE;

        for (unsigned i = 0; i < 64u; i++)
            reference.ar[i] = native.ar[i] = 0xA5000000u + i * 0x101u;

        const uint32_t frame_top = 0x3FFB6000u;
        const uint32_t extra_top = 0x3FFB7000u;
        const uint32_t stack = 0x3FFB8000u;
        ar_write(&reference, (int)cases[c].regs + 1, frame_top);
        ar_write(&native, (int)cases[c].regs + 1, frame_top);
        if (cases[c].underflow) {
            for (unsigned i = 0; i < 4u; i++) {
                uint32_t value = i == 1u ? stack : 0xC0001000u + i;
                mem_write32(reference.mem, frame_top - 16u + i * 4u, value);
                mem_write32(native.mem, frame_top - 16u + i * 4u, value);
            }
        } else {
            ar_write(&reference, 1, stack);
            ar_write(&native, 1, stack);
        }
        mem_write32(reference.mem, stack - 12u, extra_top);
        mem_write32(native.mem, stack - 12u, extra_top);
        if (cases[c].regs > 4u) {
            uint32_t offset = cases[c].regs == 8u ? 32u : 48u;
            for (unsigned i = 0; i < cases[c].regs - 4u; i++) {
                uint32_t value = 0xD0002000u + i;
                mem_write32(reference.mem, extra_top - offset + i * 4u,
                            value);
                mem_write32(native.mem, extra_top - offset + i * 4u, value);
            }
        }

        put_test_bytes(&reference, BASE, cases[c].code, cases[c].code_size);
        for (unsigned i = 0; i < cases[c].code_size / 3u; i++)
            xtensa_step(&reference);
        ASSERT_TRUE(xtensa_fast_window_vector(
                &native, cases[c].regs, cases[c].underflow));
        /* xtensa_step() consumes irq_check after RFWO/RFWU when no interrupt
         * is pending; the native primitive returns at that same boundary. */
        native.irq_check = false;

        ASSERT_EQ(native.pc, reference.pc);
        ASSERT_EQ(native.ps, reference.ps);
        ASSERT_EQ(native.windowbase, reference.windowbase);
        ASSERT_EQ(native.windowstart, reference.windowstart);
        ASSERT_EQ(native.window_hazard, reference.window_hazard);
        for (unsigned i = 0; i < 64u; i++)
            ASSERT_EQ(native.ar[i], reference.ar[i]);
        for (unsigned i = 0; i < 4u; i++)
            ASSERT_EQ(mem_read32(native.mem, frame_top - 16u + i * 4u),
                      mem_read32(reference.mem,
                                 frame_top - 16u + i * 4u));
        if (cases[c].regs > 4u) {
            uint32_t offset = cases[c].regs == 8u ? 32u : 48u;
            for (unsigned i = 0; i < cases[c].regs - 4u; i++)
                ASSERT_EQ(mem_read32(native.mem,
                                     extra_top - offset + i * 4u),
                          mem_read32(reference.mem,
                                     extra_top - offset + i * 4u));
        }
        teardown(&reference);
        teardown(&native);
    }
}

/* ===== RETW.N ===== */

TEST(retw_n_basic) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    uint32_t sp_val = BASE + 0x1000;

    ar_write(&cpu, 1, sp_val);

    /* CALL4 → ENTRY → RETW.N */
    int32_t off = (int32_t)((BASE + 0x40) / 4 - (BASE / 4 + 1));
    put_insn3(&cpu, BASE, calln_insn(1, off));
    put_insn3(&cpu, BASE + 0x40, entry_insn(1, 32));
    put_insn2(&cpu, BASE + 0x43, retw_n_insn());

    xtensa_step(&cpu); /* CALL4 */
    xtensa_step(&cpu); /* ENTRY */
    ASSERT_EQ(cpu.windowbase, 1);

    xtensa_step(&cpu); /* RETW.N */
    ASSERT_EQ(cpu.windowbase, 0);
    ASSERT_EQ(cpu.pc, BASE + 3);

    teardown(&cpu);
}

/* ===== Factorial using windowed calls ===== */

TEST(factorial_windowed) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);

    /* Compute fact(5) = 120 using CALL4/ENTRY/RETW.
     *
     * Caller (at BASE):
     *   MOVI a2, 5         ; argument
     *   CALL4 fact          ; call fact(5)
     *   NOP                 ; result in a2 after return
     *
     * fact (at BASE+0x100):
     *   ENTRY a1, 32
     *   MOVI a3, 1
     *   BLT a2, a3, .done  ; if n < 1, return 1 (but we start at 5, will not hit initially)
     *   Actually let's use a simpler iterative approach in the callee:
     *   ENTRY a1, 32         ; a2 = n (argument from caller's a6 mapped to callee's a2)
     *
     * Hmm, windowed calling convention: CALL4 puts return in a4 of caller.
     * After ENTRY (callinc=1), callee's a0-a3 map to caller's a4-a7.
     * So caller puts the argument in a6 (= callee's a2).
     *
     * But for a recursive factorial, each level needs to:
     *   1. Check if n <= 1, return 1
     *   2. call fact(n-1)
     *   3. multiply n * result
     *
     * This is complex to encode by hand. Let's do iterative instead:
     *   caller sets a6 = 5 (callee sees as a2)
     *   callee: ENTRY a1,32; MOVI a3,1; loop: MULL a3,a3,a2; ADDI a2,a2,-1;
     *           BGEI a2,2,loop; MOV a2,a3; RETW
     *
     * Wait — caller puts arg in a(nn*4 + 2) where nn=1 for CALL4.
     * So caller puts arg in a6 (index 6), which after window rotation by 1
     * becomes callee's a2. Result should go in callee's a2 (= caller's a6).
     */

    uint32_t sp_val = BASE + 0x2000;
    ar_write(&cpu, 1, sp_val);

    /* Caller code at BASE */
    uint32_t pc = BASE;

    /* MOVI a6, 5 (in caller's window, a6 will become callee's a2) */
    /* MOVI: r=0xA, s=imm[11:8], t=dest, imm8=imm[7:0]
     * For imm=5: imm12 = 5, s = 0, imm8 = 5 */
    uint32_t movi_a6_5 = ((5 & 0xFF) << 16) | (0xA << 12) | (0 << 8) | (6 << 4) | 2;
    put_insn3(&cpu, pc, movi_a6_5); pc += 3;

    /* CALL4 to BASE+0x100 */
    int32_t off = (int32_t)((BASE + 0x100) / 4 - (pc / 4 + 1));
    put_insn3(&cpu, pc, calln_insn(1, off)); pc += 3;

    /* NOP at return point (BASE+6) */
    put_insn3(&cpu, pc, nop_insn());

    /* Callee at BASE+0x100 */
    pc = BASE + 0x100;

    /* ENTRY a1, 32 */
    put_insn3(&cpu, pc, entry_insn(1, 32)); pc += 3;

    /* MOVI a3, 1 */
    uint32_t movi_a3_1 = ((1 & 0xFF) << 16) | (0xA << 12) | (0 << 8) | (3 << 4) | 2;
    put_insn3(&cpu, pc, movi_a3_1); pc += 3;

    /* loop (at pc = BASE+0x106):
     * MULL a3, a3, a2    ; a3 = a3 * a2
     * ADDI a2, a2, -1    ; a2--
     * BGEI a2, 2, loop   ; if a2 >= 2, goto loop
     */
    uint32_t loop_addr = pc;

    /* MULL a3, a3, a2: op0=0, op1=2, op2=8, r=3, s=3, t=2 */
    put_insn3(&cpu, pc, rrr(8, 2, 3, 3, 2)); pc += 3;

    /* ADDI a2, a2, -1: op0=2, r=0xC, s=2, t=2, imm8=0xFF (-1) */
    uint32_t addi_a2 = (0xFF << 16) | (0xC << 12) | (2 << 8) | (2 << 4) | 2;
    put_insn3(&cpu, pc, addi_a2); pc += 3;

    /* BGEI a2, 2, loop: op0=6, n=2, m=3, s=2, r=2(b4const[2]=2), imm8=offset
     * offset = loop_addr - (pc+3) - 1... wait, target = pc_of_branch + offset + 4
     * Actually after fetch, cpu->pc = next_pc. In exec_si:
     *   target = cpu->pc + offset + 1 where cpu->pc = addr + 3
     * So target = (addr+3) + offset + 1 = addr + offset + 4
     * offset = loop_addr - (pc + 4)
     */
    int32_t boff = (int32_t)(loop_addr - (pc + 4));
    uint32_t bgei = (((uint32_t)boff & 0xFF) << 16) | (2 << 12) | (2 << 8) | (3 << 6) | (2 << 4) | 6;
    put_insn3(&cpu, pc, bgei); pc += 3;

    /* MOV a2, a3: MOV.N a2, a3 — narrow: op0=0xD, r=0, s=3, t=2 */
    /* Actually use full MOV: OR a2, a3, a3 → rrr(2, 0, 2, 3, 3) */
    put_insn3(&cpu, pc, rrr(2, 0, 2, 3, 3)); pc += 3;

    /* RETW */
    put_insn3(&cpu, pc, retw_insn()); pc += 3;

    /* Run the program */
    int cycles = xtensa_run(&cpu, 100);
    (void)cycles;

    /* After RETW, we're back in caller window. a6 should be fact(5) = 120 */
    /* Actually after RETW, the result is in caller's a6 (which was callee's a2).
     * Since windowbase is back to 0, ar_read(&cpu, 6) should give us the result. */

    /* But wait — the RETW puts us at the return address, which is BASE+6 (the NOP).
     * xtensa_run stops when cycles exhausted. Let's just check the register. */

    /* After run, WB should be 0 */
    ASSERT_EQ(cpu.windowbase, 0);
    /* The result was written to callee's a2, which is physical reg ((1*4)+2)&63 = 6,
     * which is caller's a6 */
    ASSERT_EQ(ar_read(&cpu, 6), 120);

    teardown(&cpu);
}

/* ===== Interrupt flush + deep handler wrap + fill round-trip ===== */

static void phys_wr(xtensa_cpu_t *cpu, int w, int r, uint32_t v) {
    cpu->ar[((w * 4) + r) & 63] = v;
}
static uint32_t phys_rd(xtensa_cpu_t *cpu, int w, int r) {
    return cpu->ar[((w * 4) + r) & 63];
}

/* ESP32's call8/call12 overflow vectors store a0-a3 below the callee SP,
 * then follow the caller's base-save-area link at [caller_sp-12] for the
 * remaining registers.  FreeRTOS yield frames occupy the tempting but wrong
 * [callee_sp-32/-48] locations, so using one flat area corrupts suspended
 * callers.  Exercise both the spill and the stack-only underflow fallback. */
static void linked_spill_round_trip(int callsize) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    const int callee = callsize;
    const uint32_t caller_sp = BASE + 0x7800;
    const uint32_t callee_sp = BASE + 0x7000;
    const uint32_t extra_top = BASE + 0x6400;
    const uint32_t sentinel = 0x5A5A0000u | (uint32_t)callsize;
    uint32_t expected[12];

    cpu.windowbase = (uint32_t)callee;
    cpu.windowstart = (1u << 0) | (1u << callee);
    cpu.window_callsize[callee] = (uint8_t)callsize;

    for (int i = 0; i < callsize * 4; i++) {
        expected[i] = 0xA5000000u | ((uint32_t)callsize << 16) | (uint32_t)i;
        phys_wr(&cpu, 0, i, expected[i]);
    }
    phys_wr(&cpu, 0, 1, caller_sp);
    expected[1] = caller_sp;
    phys_wr(&cpu, callee, 0,
            ((uint32_t)callsize << 30) | ((BASE + 3) & 0x3FFFFFFFu));
    phys_wr(&cpu, callee, 1, callee_sp);
    mem_write32(cpu.mem, caller_sp - 12, extra_top);

    /* Mark the flat callee-relative areas.  Correct call8/call12 spills must
     * leave them untouched; a0-a3 use the adjacent [callee_sp-16] area. */
    for (int off = 20; off <= callsize * 16; off += 4)
        mem_write32(cpu.mem, callee_sp - (uint32_t)off, sentinel);

    xtensa_flush_windows(&cpu);
    ASSERT_FALSE(cpu.windowstart & 1u);
    for (int i = 0; i < 4; i++)
        ASSERT_EQ(mem_read32(cpu.mem, callee_sp - 16 + (uint32_t)i * 4),
                  expected[i]);

    uint32_t a4_top = extra_top - (callsize == 3 ? 48u : 32u);
    for (int i = 0; i < 4; i++)
        ASSERT_EQ(mem_read32(cpu.mem, a4_top + (uint32_t)i * 4), expected[4 + i]);
    if (callsize == 3) {
        for (int i = 0; i < 4; i++)
            ASSERT_EQ(mem_read32(cpu.mem, extra_top - 32 + (uint32_t)i * 4),
                      expected[8 + i]);
    }
    for (int off = 20; off <= callsize * 16; off += 4)
        ASSERT_EQ(mem_read32(cpu.mem, callee_sp - (uint32_t)off), sentinel);

    /* Force the underflow path to use guest stack memory, then destroy the
     * physical caller registers so a successful return proves the ABI layout
     * itself is sufficient. */
    memset(cpu.spill_stack, 0, sizeof(cpu.spill_stack));
    for (int i = 0; i < callsize * 4; i++)
        phys_wr(&cpu, 0, i, 0xDEAD0000u | (uint32_t)i);
    put_insn3(&cpu, BASE, retw_insn());
    xtensa_step(&cpu);

    ASSERT_EQ(cpu.windowbase, 0);
    for (int i = 0; i < callsize * 4; i++)
        ASSERT_EQ(phys_rd(&cpu, 0, i), expected[i]);

    teardown(&cpu);
}

TEST(call8_linked_spill_area) {
    linked_spill_round_trip(2);
}

TEST(call12_linked_spill_area) {
    linked_spill_round_trip(3);
}

/* The IDF high-priority interrupt prologue executes SPILL_ALL_WINDOWS using
 * the architectural overflow vectors. Flexe must enter the interrupt with
 * the interrupted call chain intact; pre-flushing it in the host clears the
 * WINDOWSTART bits before guest code has a chance to save them. */
TEST(interrupt_vector_entry_preserves_live_windows) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    cpu.real_window_vectors = true;
    cpu.vecbase = BASE;
    cpu.pc = BASE + 0x1000u;
    cpu.ps = 1u << 18; /* WOE, INTLEVEL=0, EXCM=0 */
    cpu.windowbase = 6;
    cpu.windowstart = (1u << 0) | (1u << 2) | (1u << 4) | (1u << 6);
    cpu.int_level[1] = 2;
    cpu.interrupt = 1u << 1;
    cpu.intenable = 1u << 1;

    uint32_t live = cpu.windowstart;
    xtensa_check_interrupts(&cpu);

    ASSERT_EQ(cpu.pc, BASE + VECOFS_LEVEL2_INT);
    ASSERT_EQ(cpu.windowbase, 6);
    ASSERT_EQ(cpu.windowstart, live);
    ASSERT_EQ(cpu.epc[1], BASE + 0x1000u);
    ASSERT_EQ(XT_PS_INTLEVEL(cpu.ps), 2);

    teardown(&cpu);
}

/* Reproduces the context-switch register corruption scenario: a live call
 * chain (w0-w6) holds distinctive values in ancestor windows, an interrupt
 * flushes all non-current windows to the stack (SPILL_ALL_WINDOWS), the
 * handler runs 20 nested calls (wrapping the 16-window ring and reusing
 * slots), and after RFE the ancestor windows must underflow-fill their
 * original values back. The fill prefers the CPU-side spill record, which
 * is immune to the stack spill-area aliasing of 16-byte frames. */
TEST(interrupt_flush_round_trip) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    uint32_t sp = BASE + 0x8000;
    ar_write(&cpu, 1, sp);

    /* Chain of 3 nested call8+entry(32): w0 → w2 → w4 → w6 */
    int32_t off1 = (int32_t)((BASE + 0x100) / 4 - (BASE / 4 + 1));
    put_insn3(&cpu, BASE, calln_insn(2, off1));
    put_insn3(&cpu, BASE + 0x100, entry_insn(1, 32));
    int32_t off2 = (int32_t)((BASE + 0x200) / 4 - ((BASE + 0x103) / 4 + 1));
    put_insn3(&cpu, BASE + 0x103, calln_insn(2, off2));
    put_insn3(&cpu, BASE + 0x200, entry_insn(1, 32));
    int32_t off3 = (int32_t)((BASE + 0x300) / 4 - ((BASE + 0x203) / 4 + 1));
    put_insn3(&cpu, BASE + 0x203, calln_insn(2, off3));
    put_insn3(&cpu, BASE + 0x300, entry_insn(1, 32));

    /* w0's distinctive values (a2-a7: the window's own spill-covered regs) */
    phys_wr(&cpu, 0, 2, 0xA0000002); phys_wr(&cpu, 0, 3, 0xA0000003);
    phys_wr(&cpu, 0, 4, 0xA0000004); phys_wr(&cpu, 0, 5, 0xA0000005);
    phys_wr(&cpu, 0, 6, 0xA0000006); phys_wr(&cpu, 0, 7, 0xA0000007);

    xtensa_step(&cpu);          /* call8 → L1 (w2) */
    phys_wr(&cpu, 2, 2, 0xB0000002); phys_wr(&cpu, 2, 3, 0xB0000003);
    phys_wr(&cpu, 2, 4, 0xB0000004); phys_wr(&cpu, 2, 5, 0xB0000005);
    phys_wr(&cpu, 2, 6, 0xB0000006); phys_wr(&cpu, 2, 7, 0xB0000007);
    xtensa_step(&cpu);          /* entry */

    xtensa_step(&cpu);          /* call8 → L2 (w4) */
    phys_wr(&cpu, 4, 2, 0xC0000002); phys_wr(&cpu, 4, 3, 0xC0000003);
    phys_wr(&cpu, 4, 4, 0xC0000004); phys_wr(&cpu, 4, 5, 0xC0000005);
    phys_wr(&cpu, 4, 6, 0xC0000006); phys_wr(&cpu, 4, 7, 0xC0000007);
    xtensa_step(&cpu);          /* entry */

    xtensa_step(&cpu);          /* call8 → L3 (w6) */
    xtensa_step(&cpu);          /* entry */
    ASSERT_EQ(cpu.windowbase, 6);

    /* INTERRUPT: flush all non-current windows (SPILL_ALL_WINDOWS) */
    xtensa_flush_windows(&cpu);
    ASSERT_EQ(cpu.windowstart, (1u << 6));

    /* HANDLER: 20 nested levels from w6 (entry; call8 down; retw on the
     * way back), wrapping the 16-window ring. Deepest level: entry; nop. */
    /* At BASE+0x303 (w6's frame): call8 → handler level 1 (BASE+0x400). */
    {
        int32_t off = (int32_t)((BASE + 0x400) / 4 - ((BASE + 0x303) / 4 + 1));
        put_insn3(&cpu, BASE + 0x303, calln_insn(2, off));
        put_insn3(&cpu, BASE + 0x306, retw_insn());      /* w6 → w4 */
    }
    for (int i = 1; i <= 19; i++) {
        uint32_t addr = BASE + 0x400 + (i - 1) * 0x40;
        uint32_t next = BASE + 0x400 + i * 0x40;
        int32_t off = (int32_t)(next / 4 - ((addr + 3) / 4 + 1));
        put_insn3(&cpu, addr, entry_insn(1, 32));
        put_insn3(&cpu, addr + 3, calln_insn(2, off));
        put_insn3(&cpu, addr + 6, retw_insn());
    }
    put_insn3(&cpu, BASE + 0x400 + 19 * 0x40, entry_insn(1, 32));
    put_insn3(&cpu, BASE + 0x400 + 19 * 0x40 + 3, nop_insn());
    put_insn3(&cpu, BASE + 0x400 + 19 * 0x40 + 6, retw_insn());

    /* Original chain continuation (return addresses after the handler). */
    put_insn3(&cpu, BASE + 0x206, retw_insn());      /* w4 → w2 */
    put_insn3(&cpu, BASE + 0x106, retw_insn());      /* w2 → w0 */

    /* Descend: call8(w6→L1), then entry+call8 per level, entry, nop */
    for (int i = 0; i < 41; i++)
        xtensa_step(&cpu);
    ASSERT_EQ(cpu.windowbase, (6 + 2 * 20) & 0xF);

    /* Unwind: 20 handler retws → back to BASE+0x306 */
    for (int i = 0; i < 20; i++)
        xtensa_step(&cpu);
    ASSERT_EQ(cpu.windowbase, 6);
    ASSERT_EQ(cpu.pc, BASE + 0x306);

    /* After the handler unwound, we're back at w6. Now unwind the original
     * chain w6 → w4 → w2 → w0 and verify every ancestor's registers. */
    xtensa_step(&cpu);          /* retw w6 → w4 */
    ASSERT_EQ(cpu.windowbase, 4);
    ASSERT_EQ(phys_rd(&cpu, 4, 2), 0xC0000002);
    ASSERT_EQ(phys_rd(&cpu, 4, 3), 0xC0000003);
    ASSERT_EQ(phys_rd(&cpu, 4, 4), 0xC0000004);
    ASSERT_EQ(phys_rd(&cpu, 4, 5), 0xC0000005);
    ASSERT_EQ(phys_rd(&cpu, 4, 6), 0xC0000006);
    ASSERT_EQ(phys_rd(&cpu, 4, 7), 0xC0000007);

    xtensa_step(&cpu);          /* retw w4 → w2 */
    ASSERT_EQ(cpu.windowbase, 2);
    ASSERT_EQ(phys_rd(&cpu, 2, 2), 0xB0000002);
    ASSERT_EQ(phys_rd(&cpu, 2, 3), 0xB0000003);
    ASSERT_EQ(phys_rd(&cpu, 2, 4), 0xB0000004);
    ASSERT_EQ(phys_rd(&cpu, 2, 5), 0xB0000005);
    ASSERT_EQ(phys_rd(&cpu, 2, 6), 0xB0000006);
    ASSERT_EQ(phys_rd(&cpu, 2, 7), 0xB0000007);

    xtensa_step(&cpu);          /* retw w2 → w0 */
    ASSERT_EQ(cpu.windowbase, 0);
    ASSERT_EQ(phys_rd(&cpu, 0, 2), 0xA0000002);
    ASSERT_EQ(phys_rd(&cpu, 0, 3), 0xA0000003);
    ASSERT_EQ(phys_rd(&cpu, 0, 4), 0xA0000004);
    ASSERT_EQ(phys_rd(&cpu, 0, 5), 0xA0000005);
    ASSERT_EQ(phys_rd(&cpu, 0, 6), 0xA0000006);
    ASSERT_EQ(phys_rd(&cpu, 0, 7), 0xA0000007);

    teardown(&cpu);
}

/* ===== Fill width must come from a0, not stale per-slot callsize ===== */

/* Reproduces the exact SMP corruption seen in firmware: after the flush
 * spills the chain, a foreign context (other task / interrupt handler)
 * reuses the physical register ring AND overwrites the per-slot
 * window_callsize records with its own call4 values. On unwind, the
 * underflow fills must derive their width from the returning window's a0
 * (call8 here) — not from the stale per-slot records — or the ancestors'
 * a4-a7 never get restored and come back as garbage. The register data
 * itself comes from the CPU-side spill record, immune to the register-ring
 * clobbering. */
TEST(interrupt_flush_stale_callsize) {
    xtensa_cpu_t cpu; setup_windowed(&cpu);
    uint32_t sp = BASE + 0x8000;
    ar_write(&cpu, 1, sp);

    /* Chain of 3 nested call8+entry(32): w0 → w2 → w4 → w6 */
    int32_t off1 = (int32_t)((BASE + 0x100) / 4 - (BASE / 4 + 1));
    put_insn3(&cpu, BASE, calln_insn(2, off1));
    put_insn3(&cpu, BASE + 0x100, entry_insn(1, 32));
    int32_t off2 = (int32_t)((BASE + 0x200) / 4 - ((BASE + 0x103) / 4 + 1));
    put_insn3(&cpu, BASE + 0x103, calln_insn(2, off2));
    put_insn3(&cpu, BASE + 0x200, entry_insn(1, 32));
    int32_t off3 = (int32_t)((BASE + 0x300) / 4 - ((BASE + 0x203) / 4 + 1));
    put_insn3(&cpu, BASE + 0x203, calln_insn(2, off3));
    put_insn3(&cpu, BASE + 0x300, entry_insn(1, 32));

    phys_wr(&cpu, 0, 2, 0xA0000002); phys_wr(&cpu, 0, 3, 0xA0000003);
    phys_wr(&cpu, 0, 4, 0xA0000004); phys_wr(&cpu, 0, 5, 0xA0000005);
    phys_wr(&cpu, 0, 6, 0xA0000006); phys_wr(&cpu, 0, 7, 0xA0000007);

    xtensa_step(&cpu);          /* call8 → L1 (w2) */
    phys_wr(&cpu, 2, 2, 0xB0000002); phys_wr(&cpu, 2, 3, 0xB0000003);
    phys_wr(&cpu, 2, 4, 0xB0000004); phys_wr(&cpu, 2, 5, 0xB0000005);
    phys_wr(&cpu, 2, 6, 0xB0000006); phys_wr(&cpu, 2, 7, 0xB0000007);
    xtensa_step(&cpu);          /* entry */

    xtensa_step(&cpu);          /* call8 → L2 (w4) */
    phys_wr(&cpu, 4, 2, 0xC0000002); phys_wr(&cpu, 4, 3, 0xC0000003);
    phys_wr(&cpu, 4, 4, 0xC0000004); phys_wr(&cpu, 4, 5, 0xC0000005);
    phys_wr(&cpu, 4, 6, 0xC0000006); phys_wr(&cpu, 4, 7, 0xC0000007);
    xtensa_step(&cpu);          /* entry */

    xtensa_step(&cpu);          /* call8 → L3 (w6) */
    xtensa_step(&cpu);          /* entry */
    ASSERT_EQ(cpu.windowbase, 6);

    /* INTERRUPT: flush all non-current windows (SPILL_ALL_WINDOWS) */
    xtensa_flush_windows(&cpu);
    ASSERT_EQ(cpu.windowstart, (1u << 6));

    /* FOREIGN CONTEXT: reuses the whole physical ring except the current
     * window (its registers become garbage), and its own call4 entries
     * leave stale window_callsize records behind on every slot. */
    for (int w = 0; w < 16; w++) {
        cpu.window_callsize[w] = 1;   /* stale "call4" records */
        if (w == 6) continue;         /* current window survives */
        for (int r = 0; r < 4; r++)
            phys_wr(&cpu, w, r, 0xDEAD0000 | ((uint32_t)w << 4) | (uint32_t)r);
    }

    /* Unwind the original chain w6 → w4 → w2 → w0 and verify every
     * ancestor's a2-a7 (a4-a7 live in slots the foreign context clobbered,
     * so only a correct call8-width fill can bring them back). PC is at
     * BASE+0x303 (the instruction after w6's entry). */
    put_insn3(&cpu, BASE + 0x303, retw_insn());      /* w6 → w4 */
    put_insn3(&cpu, BASE + 0x206, retw_insn());      /* w4 → w2 */
    put_insn3(&cpu, BASE + 0x106, retw_insn());      /* w2 → w0 */

    xtensa_step(&cpu);          /* retw w6 → w4 */
    ASSERT_EQ(cpu.windowbase, 4);
    ASSERT_EQ(phys_rd(&cpu, 4, 2), 0xC0000002);
    ASSERT_EQ(phys_rd(&cpu, 4, 3), 0xC0000003);
    ASSERT_EQ(phys_rd(&cpu, 4, 4), 0xC0000004);
    ASSERT_EQ(phys_rd(&cpu, 4, 5), 0xC0000005);
    ASSERT_EQ(phys_rd(&cpu, 4, 6), 0xC0000006);
    ASSERT_EQ(phys_rd(&cpu, 4, 7), 0xC0000007);

    xtensa_step(&cpu);          /* retw w4 → w2 */
    ASSERT_EQ(cpu.windowbase, 2);
    ASSERT_EQ(phys_rd(&cpu, 2, 2), 0xB0000002);
    ASSERT_EQ(phys_rd(&cpu, 2, 3), 0xB0000003);
    ASSERT_EQ(phys_rd(&cpu, 2, 4), 0xB0000004);
    ASSERT_EQ(phys_rd(&cpu, 2, 5), 0xB0000005);
    ASSERT_EQ(phys_rd(&cpu, 2, 6), 0xB0000006);
    ASSERT_EQ(phys_rd(&cpu, 2, 7), 0xB0000007);

    xtensa_step(&cpu);          /* retw w2 → w0 */
    ASSERT_EQ(cpu.windowbase, 0);
    ASSERT_EQ(phys_rd(&cpu, 0, 2), 0xA0000002);
    ASSERT_EQ(phys_rd(&cpu, 0, 3), 0xA0000003);
    ASSERT_EQ(phys_rd(&cpu, 0, 4), 0xA0000004);
    ASSERT_EQ(phys_rd(&cpu, 0, 5), 0xA0000005);
    ASSERT_EQ(phys_rd(&cpu, 0, 6), 0xA0000006);
    ASSERT_EQ(phys_rd(&cpu, 0, 7), 0xA0000007);

    teardown(&cpu);
}

void run_window_tests(void) {
    TEST_SUITE("Window Registers (M5)");
    RUN_TEST(call4_entry_retw);
    RUN_TEST(call8_entry_retw);
    RUN_TEST(call12_entry_retw);
    RUN_TEST(callx4_round_trip);
    RUN_TEST(entry_frame_alloc);
    RUN_TEST(direct_entry_seeds_target_sram_root);
    RUN_TEST(retw_restores_window);
    RUN_TEST(deep_call4_chain);
    RUN_TEST(deep_call4_return);
    RUN_TEST(call8_overflow);
    RUN_TEST(mixed_call_chain);
    RUN_TEST(movsp_vectors_preserve_stack_memory);
    RUN_TEST(movsp_vectors_raise_alloca);
    RUN_TEST(movsp_triggers_spill);
    RUN_TEST(rotw_basic);
    RUN_TEST(rotw_vectors_preserve_windowstart);
    RUN_TEST(overflow_vector_uses_windowstart_distance);
    RUN_TEST(rri8_high_register_raises_overflow);
    RUN_TEST(entry_overflow_is_restartable);
    RUN_TEST(l32e_basic);
    RUN_TEST(s32e_basic);
    RUN_TEST(l32e_s32e_round_trip);
    RUN_TEST(rfwo_basic);
    RUN_TEST(rfwu_basic);
    RUN_TEST(fast_window_vectors_match_guest_code);
    RUN_TEST(retw_underflow_marks_window_live);
    RUN_TEST(retw_n_basic);
    RUN_TEST(factorial_windowed);
    RUN_TEST(call8_linked_spill_area);
    RUN_TEST(call12_linked_spill_area);
    RUN_TEST(interrupt_vector_entry_preserves_live_windows);
    RUN_TEST(interrupt_flush_round_trip);
    RUN_TEST(interrupt_flush_stale_callsize);
}
