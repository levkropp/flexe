#ifndef XTENSA_H
#define XTENSA_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "target_types.h"

/* Forward declarations */
typedef struct xtensa_mem xtensa_mem_t;
typedef struct xtensa_cpu xtensa_cpu_t;

/* Enable per-instruction PC/core publication for opt-in peripheral audits.
 * This is deliberately disabled in normal runs to avoid a hot-path store. */
void xtensa_enable_diagnostic_pc(void);

/* Classic ESP32 instruction-space geometry. The external cache has three
 * instruction buses after internal IRAM: IRAM0, IRAM1, and IROM0. */
#define ESP32_INSN_ADDR_LOW          0x40000000u
#define ESP32_FIRMWARE_INSN_ADDR_LOW 0x40070000u
#define ESP32_IRAM_INSN_ADDR_HIGH    0x400C0000u
#define ESP32_FLASH_INSN_ADDR_LOW    0x400D0000u
#define ESP32_FLASH_INSN_ADDR_HIGH   0x40400000u
#define ESP32_INSN_ADDR_HIGH         0x40C00000u

/* Structurally discovered ESP-IDF cross-core flash wait loops. Keep the set
 * bounded: matching is on the rare taken BEQZ path, and every entry must
 * first pass the complete canonical instruction signature. */
#define XTENSA_POLL_SPIN_MAX         8u

/* Called when guest-visible instruction bytes change (flash-MMU remap,
 * self-programming flash, etc.). Execution engines can discard translated
 * code while the interpreter invalidates its predecode entries. */
typedef void (*xtensa_code_invalidate_fn)(void *ctx, uint32_t addr, size_t len);

/* PC hook: return zero to execute normally, or the number of guest
 * instructions handled. Ordinary ROM stubs return 1; accelerated blocks may
 * return more so the batch runner can account without rereading CCOUNT. */
typedef int (*xtensa_pc_hook_fn)(xtensa_cpu_t *cpu, uint32_t pc, void *ctx);

/* Optional exact membership query for a PC hook. The dispatch bitmap is a
 * deliberately lossy fast filter: addresses share a bit every 2 MiB and
 * adjacent unaligned Xtensa PCs can share a word. Translation engines must
 * not mistake those false positives for real hook boundaries. */
typedef bool (*xtensa_pc_hook_contains_fn)(uint32_t pc, void *ctx);

/* Pre-decoded instruction table: entire firmware decoded at load time.
 * Direct-indexed by (pc - PREDECODE_BASE), no tags, no cache misses.
 * Each 32-bit entry holds the raw instruction, length and dispatch metadata.
 * 0 = invalid/not-decoded (unmapped memory).
 *
 * PREDECODE_END controls the flash size coverage. Benchmark with:
 *   -DPREDECODE_FLASH_MB=4  (default, covers 4MB flash = 20MB table)
 *   -DPREDECODE_FLASH_MB=2  (2MB flash = 12MB table)
 *   -DPREDECODE_FLASH_MB=8  (8MB flash = 36MB table)
 *   -DPREDECODE_FLASH_MB=16 (16MB flash = 68MB table)
 *   -DPREDECODE_FLASH_MB=0  (disabled — no predecode table)
 */
#define PREDECODE_BASE  0x40000000u

#ifndef PREDECODE_FLASH_MB
#define PREDECODE_FLASH_MB 4
#endif

#if PREDECODE_FLASH_MB > 0
/* PREDECODE_END = flash_base + flash_MB * 1048576 */
#define PREDECODE_END   (0x400D0000u + (PREDECODE_FLASH_MB * 0x100000u))
#define PREDECODE_SIZE  (PREDECODE_END - PREDECODE_BASE)
#else
#define PREDECODE_END   PREDECODE_BASE
#define PREDECODE_SIZE  0u
#endif

/* Packed: raw instruction in 0..23, wide flag in 24, highest operand
 * window in 25..26, and interpreter class in 27..31. Class zero is a raw
 * entry constructed by callers; its operands are decoded at execution. */
#define PREDECODE_PACK(insn, ilen) ((insn) | ((uint32_t)((ilen) == 3) << 24))
#define PREDECODE_INSN(packed)     ((packed) & 0x00FFFFFFu)
#define PREDECODE_ILEN(packed)     (2u + (((packed) >> 24) & 1u))
#define PREDECODE_WINDOW_TAG      (31u << 27)
#define PREDECODE_WINDOW_NEED(packed) (((packed) >> 25) & 3u)
#define PREDECODE_CLASS(packed)   ((packed) >> 27)

/*
 * Special Register Numbers (for RSR/WSR/XSR)
 */
#define XT_SR_LBEG          0
#define XT_SR_LEND          1
#define XT_SR_LCOUNT        2
#define XT_SR_SAR           3
#define XT_SR_BR            4
#define XT_SR_LITBASE       5
#define XT_SR_SCOMPARE1     12
#define XT_SR_ACCLO         16
#define XT_SR_ACCHI         17
#define XT_SR_MR0           32
#define XT_SR_MR1           33
#define XT_SR_MR2           34
#define XT_SR_MR3           35
#define XT_SR_WINDOWBASE    72
#define XT_SR_WINDOWSTART   73
#define XT_SR_PTEVADDR      83
#define XT_SR_RASID         90
#define XT_SR_ITLBCFG       91
#define XT_SR_DTLBCFG       92
#define XT_SR_IBREAKENABLE  96
#define XT_SR_MEMCTL        97
#define XT_SR_ATOMCTL       99
#define XT_SR_DDR           104
#define XT_SR_IBREAKA0      128
#define XT_SR_IBREAKA1      129
#define XT_SR_DBREAKA0      144
#define XT_SR_DBREAKA1      145
#define XT_SR_DBREAKC0      160
#define XT_SR_DBREAKC1      161
#define XT_SR_CONFIGID0     176
#define XT_SR_EPC1          177
#define XT_SR_EPC2          178
#define XT_SR_EPC3          179
#define XT_SR_EPC4          180
#define XT_SR_EPC5          181
#define XT_SR_EPC6          182
#define XT_SR_EPC7          183
#define XT_SR_DEPC          192
#define XT_SR_EPS2          194
#define XT_SR_EPS3          195
#define XT_SR_EPS4          196
#define XT_SR_EPS5          197
#define XT_SR_EPS6          198
#define XT_SR_EPS7          199
#define XT_SR_CONFIGID1     208
#define XT_SR_EXCSAVE1      209
#define XT_SR_EXCSAVE2      210
#define XT_SR_EXCSAVE3      211
#define XT_SR_EXCSAVE4      212
#define XT_SR_EXCSAVE5      213
#define XT_SR_EXCSAVE6      214
#define XT_SR_EXCSAVE7      215
#define XT_SR_CPENABLE      224
#define XT_SR_INTSET        226
#define XT_SR_INTCLEAR      227
#define XT_SR_INTENABLE     228
#define XT_SR_PS            230
#define XT_SR_VECBASE       231
#define XT_SR_EXCCAUSE      232
#define XT_SR_DEBUGCAUSE    233
#define XT_SR_CCOUNT        234
#define XT_SR_PRID          235
#define XT_SR_ICOUNT        236
#define XT_SR_ICOUNTLEVEL   237
#define XT_SR_EXCVADDR      238
#define XT_SR_CCOMPARE0     240
#define XT_SR_CCOMPARE1     241
#define XT_SR_CCOMPARE2     242
#define XT_SR_MISC0         244
#define XT_SR_MISC1         245
#define XT_SR_MISC2         246
#define XT_SR_MISC3         247

/* ESP32 user-register numbers used by the thread-pointer, FPU, and the
 * non-coprocessor FP64 helper state. RUR and WUR encode these differently
 * from special-register RSR/WSR instructions. */
#define XT_UR_EXPSTATE      230
#define XT_UR_THREADPTR     231
#define XT_UR_FCR           232
#define XT_UR_FSR           233
#define XT_UR_F64R_LO       234
#define XT_UR_F64R_HI       235
#define XT_UR_F64S          236

/*
 * Stop reason — why did execution end?
 */
typedef enum {
    STOP_RUNNING,           /* Still running (not stopped) */
    STOP_MAX_CYCLES,        /* Hit cycle limit */
    STOP_BREAKPOINT,        /* Hit a breakpoint address */
    STOP_DEBUG_BREAK,       /* Guest BREAK/BREAK.N instruction */
    STOP_HALT,              /* WAITI instruction, no wake */
    STOP_EXCEPTION_LOOP,    /* Same exception repeated at same PC */
    STOP_SOFTWARE_RESET,    /* software_reset ROM stub called */
    STOP_CPU_STOPPED,       /* cpu->running == false (other cause) */
} stop_reason_t;

/*
 * EXCCAUSE constants
 */
#define EXCCAUSE_ILLEGAL            0
#define EXCCAUSE_SYSCALL            1
#define EXCCAUSE_IFETCH_ERROR       2
#define EXCCAUSE_LOAD_STORE_ERROR   3
#define EXCCAUSE_LEVEL1_INT         4
#define EXCCAUSE_ALLOCA             5
#define EXCCAUSE_DIVIDE_BY_ZERO     6
#define EXCCAUSE_PRIVILEGED         8
#define EXCCAUSE_LOAD_STORE_ALIGN   9
#define EXCCAUSE_COPROCESSOR0_DISABLED 32 /* 33.. for coprocessors 1.. */

/* Coprocessor numbers in CPENABLE. */
#define XT_CP_FPU                   0
#define XT_CP_PIE                   3

/* DEBUGCAUSE bits implemented by BREAK and BREAK.N on LX6 and LX7. */
#define XT_DEBUGCAUSE_BREAK         (1u << 3)
#define XT_DEBUGCAUSE_BREAKN        (1u << 4)

/*
 * ESP32 vector offsets from VECBASE
 */
#define VECOFS_WINDOW_OVERFLOW4     0x000
#define VECOFS_WINDOW_UNDERFLOW4    0x040
#define VECOFS_WINDOW_OVERFLOW8     0x080
#define VECOFS_WINDOW_UNDERFLOW8    0x0C0
#define VECOFS_WINDOW_OVERFLOW12    0x100
#define VECOFS_WINDOW_UNDERFLOW12   0x140
#define VECOFS_LEVEL2_INT           0x180
#define VECOFS_LEVEL3_INT           0x1C0
#define VECOFS_LEVEL4_INT           0x200
#define VECOFS_LEVEL5_INT           0x240
#define VECOFS_DEBUG_EXC            0x280
#define VECOFS_NMI                  0x2C0
#define VECOFS_KERNEL_EXC           0x300
#define VECOFS_USER_EXC             0x340
#define VECOFS_DOUBLE_EXC           0x3C0

/*
 * Instruction field extraction macros (24-bit, little-endian)
 */
#define XT_OP0(i)       ((i) & 0xF)
#define XT_T(i)         (((i) >> 4) & 0xF)
#define XT_S(i)         (((i) >> 8) & 0xF)
#define XT_R(i)         (((i) >> 12) & 0xF)
#define XT_OP1(i)       (((i) >> 16) & 0xF)
#define XT_OP2(i)       (((i) >> 20) & 0xF)
#define XT_IMM8(i)      (((i) >> 16) & 0xFF)
#define XT_IMM12(i)     (((i) >> 12) & 0xFFF)
#define XT_IMM16(i)     (((i) >> 8) & 0xFFFF)
#define XT_SR_NUM(i)    (((i) >> 8) & 0xFF)  /* sr = s || r for RSR/WSR */

/* RST0/SYNC encodes the operation in T and reserves S as zero. Keep this
 * shared between the interpreter, disassembler, and translation gate so a
 * reserved encoding cannot silently become a different instruction. */
static inline bool xtensa_sync_encoding_valid(uint32_t insn) {
    if (XT_S(insn) != 0u) return false;
    switch (XT_T(insn)) {
    case 0:  /* ISYNC */
    case 1:  /* RSYNC */
    case 2:  /* ESYNC */
    case 3:  /* DSYNC */
    case 8:  /* EXCW */
    case 12: /* MEMW */
    case 13: /* EXTW */
    case 15: /* NOP */
        return true;
    default:
        return false;
    }
}

/* MAC16 (op0 = 4). op2 selects the operand sources and the parallel load:
 *   0/1 DD with LDINC/LDDEC   2 DD   3 AD
 *   4/5 DA with LDINC/LDDEC   6 DA   7 AA   8/9 LDINC/LDDEC alone
 * op1[3:2] selects UMUL (AA only), MUL, MULA (the only form with a parallel
 * load) or MULS. Unused r/s/t bits are zero; on the ESP32-S3, nonzero ones
 * belong to its EE.* vector instructions. */
static inline bool xtensa_mac16_encoding_valid(uint32_t insn) {
    unsigned op = XT_OP1(insn) >> 2;
    unsigned r = XT_R(insn), s = XT_S(insn), t = XT_T(insn);
    switch (XT_OP2(insn)) {
    case 0: case 1: return op == 2 && !(r & 8u) && !(t & ~4u);
    case 2: return op != 0 && !(r & ~4u) && s == 0 && !(t & ~4u);
    case 3: return op != 0 && r == 0 && !(t & ~4u);
    case 4: case 5: return op == 2 && !(r & 8u);
    case 6: return op != 0 && !(r & ~4u) && s == 0;
    case 7: return r == 0;
    case 8: case 9: return XT_OP1(insn) == 0 && !(r & ~3u) && t == 0;
    default: return false;
    }
}

/* CALL format fields */
#define XT_N(i)         (((i) >> 4) & 0x3)
#define XT_OFFSET18(i)  (((i) >> 6) & 0x3FFFF)

/* BRI8 format */
#define XT_M(i)         (((i) >> 6) & 0x3)

/* 16-bit narrow instruction fields */
#define XT_OP0_N(i)     ((i) & 0xF)
#define XT_T_N(i)       (((i) >> 4) & 0xF)
#define XT_S_N(i)       (((i) >> 8) & 0xF)
#define XT_R_N(i)       (((i) >> 12) & 0xF)

/*
 * PS register field accessors
 */
#define XT_PS_INTLEVEL(ps)  ((ps) & 0xF)
#define XT_PS_EXCM(ps)      (((ps) >> 4) & 1)
#define XT_PS_UM(ps)        (((ps) >> 5) & 1)
#define XT_PS_RING(ps)      (((ps) >> 6) & 3)
#define XT_PS_OWB(ps)       (((ps) >> 8) & 0xF)
#define XT_PS_CALLINC(ps)   (((ps) >> 16) & 3)
#define XT_PS_WOE(ps)       (((ps) >> 18) & 1)

/* ESP32 XCHAL_EXCM_LEVEL: exception mode masks interrupt levels 1-3. */
#define XTENSA_EXCM_LEVEL 3

#define XT_PS_SET_CALLINC(ps, v) ((ps) = ((ps) & ~(3u << 16)) | (((v) & 3u) << 16))
#define XT_PS_SET_OWB(ps, v)     ((ps) = ((ps) & ~(0xFu << 8)) | (((v) & 0xFu) << 8))
#define XT_PS_SET_EXCM(ps, v)    ((ps) = ((ps) & ~(1u << 4)) | (((v) & 1u) << 4))
#define XT_PS_SET_INTLEVEL(ps, v) ((ps) = ((ps) & ~0xFu) | ((v) & 0xFu))
#define XT_PS_SET_UM(ps, v)       ((ps) = ((ps) & ~(1u << 5)) | (((v) & 1u) << 5))

/* ESP32-S3 vector state (see pie.h). */
typedef union {
    uint8_t  u8[16];
    int8_t   s8[16];
    uint16_t u16[8];
    int16_t  s16[8];
    uint32_t u32[4];
    int32_t  s32[4];
    uint64_t u64[2];
} xtensa_q_t;

typedef struct {
    xtensa_q_t q[8];
    xtensa_q_t ua_state;
    uint8_t    qacc[40];        /* QACC_L in bytes 0-19, QACC_H in 20-39 */
    uint64_t   accx;            /* 40 bits */
    uint8_t    sar_byte;        /* 4 bits */
    uint8_t    fft_bit_width;   /* 4 bits */
    uint8_t    gpio_out;        /* CPU GPIO port output */
} xtensa_pie_state_t;

/*
 * CPU State
 */
struct xtensa_cpu {
    /* ================================================================
     * HOT SECTION — fields accessed every instruction.
     * Packed into first cache lines to minimize L1 misses.
     * DO NOT add cold fields here without benchmarking.
     * ================================================================ */

    /* General-purpose registers: 64 physical, 16 visible via window */
    uint32_t ar[64];                    /* offset 0, 256 bytes, CL 0-3 */

    /* --- CL 4: decode/execute critical path --- */
    uint32_t pc;                        /* Program counter */
    uint32_t ccount;                    /* SR 234: Cycle counter */
    uint32_t next_timer_event;          /* Nearest ccompare value */
    uint32_t windowbase;                /* SR 72: Window base (0-15) */
    uint32_t ps;                        /* SR 230: Processor State */
    uint32_t sar;                       /* SR 3:  Shift Amount Register (6-bit) */
    uint32_t lbeg;                      /* SR 0:  Loop begin address */
    uint32_t lend;                      /* SR 1:  Loop end address */
    uint32_t lcount;                    /* SR 2:  Loop count */
    uint32_t intenable;                 /* SR 228: Interrupt enable mask */
    uint32_t interrupt;                 /* SR 226: Interrupt pending bits */
    uint32_t br;                        /* SR 4: 16 boolean bits, b0-b15 */
    bool     running;
    bool     halted;                    /* WAITI halt state */
    bool     exception;                 /* Exception pending flag */
    bool     debug_break;               /* BREAK/BREAK.N debugger stop */
    /* Set when an instruction modifies PC. 32-bit, not bool: the JIT stores
     * it with a 32-bit immediate store, which at a bool offset would also
     * overwrite the neighbouring irq_check and silently drop a pending
     * interrupt check on every block exit. */
    uint32_t _pc_written;
    /* Set after an interpreted instruction changes accelerator context while
     * falling through (currently ENTRY and an entered LOOP). The next
     * instruction is a private accelerator dispatch boundary, not a guest
     * control-flow edge: jit_pc_hook may enter a compatible block, but must
     * not forward the boundary to firmware/ROM observers. Consumed by
     * xtensa_step_impl(). */
    uint32_t jit_fallthrough_dispatch;
    /* Set by a JIT block whose scan was truncated at LEND, to tell its
     * fall-through exit (a genuine loop back-edge) from a side exit that
     * merely branches to LEND. Consumed and cleared by jit_pc_hook(). */
    uint32_t jit_loop_exit;
    /* Non-zero while guest_call8() is running guest code on a fabricated
     * register file (windowbase 0, its own stack, PS.INTLEVEL 15). The
     * FreeRTOS scheduler must not save that frame into a real task's TCB
     * or switch away from the in-flight call. */
    uint32_t in_guest_call;
    bool     irq_check;                 /* Set when interrupt/intenable changes */
    /* Transient scheduler hint. ESP-IDF spinlocks busy-wait with S32C1I; in
     * Flexe's deterministic dual-core scheduler the lock holder cannot run
     * until the current core returns its timeslice. A failed CAS which sees
     * the other ESP32 core as owner sets this flag so the runner hands over
     * early. It is deliberately not architectural or serialized. */
    bool     core_handoff;
    /* Optional verified polling loop. A taken BEQZ back-edge to this PC can
     * batch complete iterations until the next scheduler/timer boundary:
     * nothing inside the deterministic timeslice can change its DRAM flag. */
    uint32_t poll_spin_pc[XTENSA_POLL_SPIN_MAX];
    uint8_t  poll_spin_count;
    uint8_t  poll_spin_insns;
    /* Set by the session before the first instruction; consumed by the first
     * ENTRY. The windowed ABI wants a caller's stack pointer at [sp-12] of
     * every frame, and hardware's bootloader leaves one because it *calls*
     * the app entry. Flexe jumps straight there, so the first frame's slot
     * is zero and WindowOverflow8/12 on it reads a4-a7 from 0xFFFFFFE0. The
     * address depends on the frame size the guest picks, so it can only be
     * written once that ENTRY has run. */
    bool     seed_entry_link;
    /* Cached WINDOWSTART bits for WB+1..WB+3. Window state changes only at
     * comparatively rare control/privileged boundaries, so the interpreter
     * need not rotate the architectural bitmap before every instruction. */
    uint8_t  window_hazard;
    int      breakpoint_count;

    /* --- CL 5-6: pointers, cycle count, window --- */
    /* Elapsed simulated cycles. This is *time*, not work: it also advances
     * while the core is halted in WAITI and across the scheduler's
     * fast-forwards, because peripherals, timers and task wakeups are all
     * scheduled against it. Every -c budget and every harness cycle limit is
     * expressed in these units. */
    uint64_t cycle_count;
    /* Guest instructions this core actually retired. Kept separately because
     * cycle_count cannot answer the question: it advances while the core is
     * halted, and flexe_session_post_batch() publishes the *maximum* of the
     * two cores' values so both share one timeline. Throughput has to be
     * measured in these units -- crediting idle time as work would let a
     * firmware that mostly sleeps report a MIPS figure it never achieved.
     * Updated once per xtensa_run() batch, so the per-instruction path is
     * untouched. */
    uint64_t insn_count;
    xtensa_mem_t *mem;                  /* Memory subsystem */
    xtensa_pc_hook_fn pc_hook;          /* PC hook (for ROM stubs etc.) */
    void             *pc_hook_ctx;
    const uint64_t   *pc_hook_bitmap;   /* Fast-path bitmap: skip hook if bit not set */
    uint32_t         *predecode;        /* Pre-decoded instruction table (heap, 20MB) */
    /* AOT static-recompiled function table.
     * `aot` is opaque to xtensa.c; xtensa_step_impl just calls
     * `aot_lookup_fn(aot, pc)` which returns a function pointer or NULL.
     * Hits run native C; misses fall through to the interpreter. */
    void             *aot;
    void           *(*aot_lookup_fn)(void *aot, uint32_t pc);
    const uint64_t   *aot_bitmap;       /* Fast-path: skip aot_lookup if bit not set */
    uint32_t windowstart;               /* SR 73: Bitmask of valid windows */

    /* ================================================================
     * WARM SECTION — accessed on branches, exceptions, some instructions
     * ================================================================ */

    /* Exception state */
    uint32_t vecbase;           /* SR 231: Exception vector base */
    uint32_t exccause;          /* SR 232: Exception cause */
    uint32_t excvaddr;          /* SR 238: Exception virtual address */
    uint32_t epc[7];            /* SR 177-183: Exception PCs (levels 1-7) */
    uint32_t eps[7];            /* SR 194-200: Exception PS (levels 2-7, index 0 unused) */
    uint32_t excsave[7];        /* SR 209-215: Exception save regs */
    uint32_t depc;              /* SR 192: Double exception PC */

    /* Timers */
    uint32_t ccompare[3];       /* SR 240-242: Cycle compare */

    /* Misc special registers */
    uint32_t scompare1;         /* SR 12: Compare value for S32C1I */
    uint32_t misc[4];           /* SR 244-247: Misc scratch registers */
    uint32_t litbase;           /* SR 5:  Literal base (Extended L32R) */
    uint32_t atomctl;           /* SR 99: Atomic operation control */
    uint32_t memctl;            /* SR 97: Memory control */
    uint32_t icount;            /* SR 236: Instruction count */
    uint32_t icountlevel;       /* SR 237: Icount exception level */
    uint32_t debugcause;        /* SR 233: Debug exception cause */
    uint32_t ibreakenable;      /* SR 96: Instruction breakpoint enable */
    uint32_t ibreaka[2];        /* SR 128-129: Instruction breakpoints */
    uint32_t dbreaka[2];        /* SR 144-145: Data breakpoints */
    uint32_t dbreakc[2];        /* SR 160-161: Data breakpoint control */
    uint32_t configid0;         /* SR 176: Processor config ID 0 */
    uint32_t configid1;         /* SR 208: Processor config ID 1 */
    uint32_t prid;              /* SR 235: Processor ID */
    int      core_id;           /* Core ID (0=PRO_CPU, 1=APP_CPU) */
    uint32_t cpenable;          /* SR 224: Coprocessor enable */

    /* MAC16 Option state */
    uint32_t acclo;             /* SR 16: Accumulator low */
    uint32_t acchi;             /* SR 17: Accumulator high (8-bit) */
    uint32_t mr[4];             /* SR 32-35: MAC16 data registers */

    /* Floating-point coprocessor */
    uint32_t expstate;          /* UR 230: exception state (if configured) */
    uint32_t threadptr;         /* UR 231: thread-local storage base */
    uint32_t fcr;               /* Floating-point control */
    uint32_t fsr;               /* Floating-point status */
    uint32_t f64r_lo;           /* UR 234: FP64 helper result low */
    uint32_t f64r_hi;           /* UR 235: FP64 helper result high */
    uint32_t f64s;              /* UR 236: FP64 helper state */
    float    fr[16];            /* Floating-point registers */

    /* Execution control */
    bool     window_trace;      /* Emit window spill/fill/ENTRY/RETW trace to stderr */
    bool     window_trace_active; /* Set by main loop to gate window trace */
    /* Raise WindowOverflow/WindowUnderflow into the guest's own vectors
     * instead of synthesizing the spill and fill in C. Enabled by default;
     * FLEXE_WINDOW_VECTORS=0 selects the legacy fallback. */
    bool     real_window_vectors;
    bool     spill_verify;      /* Enable spill/fill verification */
    bool     accelerated_blocks; /* PC hook/AOT may execute >1 guest insn */
    uint64_t virtual_time_us;   /* Guest time skipped without executing (us) */

    /* Interrupt configuration */
    uint8_t  int_level[32];     /* Interrupt level per line (default: 1) */

    /* Breakpoints */
#define MAX_BREAKPOINTS 16
    uint32_t breakpoints[MAX_BREAKPOINTS];
    bool     breakpoint_hit;
    uint32_t breakpoint_hit_addr;

    /* Debug: PC history ring buffer */
#define PC_HISTORY_SIZE 32
#define XT_BR_RING_SIZE 8
    uint32_t pc_history[PC_HISTORY_SIZE];
    int      pc_history_idx;

    /* Ring of recent control-transfer targets, for JIT block discovery.
     * The JIT used to sample one PC per execution batch -- one candidate per
     * ten thousand instructions, at whatever arbitrary point the batch ended
     * -- so a hot loop header almost never reached the compile threshold and
     * production firmware ran essentially interpreted. Branch targets are
     * where blocks should start anyway, so recording them costs one store per
     * taken transfer and gives the JIT real candidates. */
    uint32_t br_ring[XT_BR_RING_SIZE];
    uint8_t  br_ring_idx;
    /* jit_run() samples this ring to discover profitable block entries.
     * Interpreter-only sessions have no consumer and leave recording off. */
    bool     record_branch_targets;

    /* ================================================================
     * COLD SECTION — large arrays, rarely accessed per-instruction.
     * Kept at end so they don't pollute cache lines of hot fields.
     * ================================================================ */

    /* Window spill base stack: each window slot can be spilled multiple times
     * (when the window ring wraps around). We track all spill locations so
     * underflow fill uses the correct base for each nesting level.
     * Extra registers (a4-a7 for CALL8, a4-a11 for CALL12) are stored in
     * CPU-side buffers rather than on the stack, to avoid corruption when
     * deeper calls overwrite the stack memory. */
#define SPILL_STACK_DEPTH 32
    struct {
        uint32_t base[SPILL_STACK_DEPTH];        /* stack of spill bases */
        uint32_t core[SPILL_STACK_DEPTH][4];     /* core[depth][0..3] = a0-a3 values */
        uint32_t extra[SPILL_STACK_DEPTH][8];    /* extra[depth][0..7] = a4-a11 values */
        int depth;               /* current stack depth */
    } spill_stack[16];
    uint32_t spill_base[16]; /* legacy: most recent base per window (for -W trace) */

    /* Spill verification: shadow copies to detect stack corruption */
    struct {
        uint32_t regs[12];   /* saved register values (a0-a11 max) */
        uint32_t base;       /* base address used during spill */
        int count;           /* number of regs saved (4, 8, or 12) */
    } spill_shadow[16];

    /* Per-slot callsize of the window currently occupying it (1=call4,
     * 2=call8, 3=call12), recorded at ENTRY. A window's callsize is a
     * property of its creation call, not of its a0 (tail-called frames can
     * have a0=0), so it must be tracked here for correct spill/fill gating. */
    uint8_t window_callsize[16];
    uint32_t dbg_prev_pc;   /* previous step PC, for trap diagnosis */

    /* Guest-instruction accumulator for a single chained JIT run.  ARM64
     * keeps this in a callee-saved register (X27); x86-64 has no free
     * register (R8-R13 are guest a1-a6, R14/R15 are mem/cpu, and the rest
     * are body scratch), so it accumulates here and the epilogue loads the
     * total into EAX.  Transient: written only between a block prologue and
     * its epilogue, so it is deliberately not serialized in savestates. */
    uint32_t jit_acc;

    /* A native chain normally charges CCOUNT/cycle_count when it returns.
     * MMIO callbacks need the exact guest time at the instruction that
     * reached them, so a slow memory path publishes the already-retired
     * prefix first. `jit_time_prefix` is generated code's requested absolute
     * prefix and `jit_time_accounted` is the portion already charged. Both
     * are transient and deliberately omitted from savestates. */
    uint32_t jit_time_prefix;
    uint32_t jit_time_accounted;

    /* Maximum accumulated guest instructions the current native JIT chain
     * may execute before returning to the dispatcher. The JIT derives it
     * from its ordinary chain cap, the nearest timer, and the remaining
     * scheduler span. A newly deliverable interrupt or timer-schedule change
     * clears it so the next compiled-block boundary becomes a safepoint.
     * Transient: like jit_acc, it is never serialized. */
    uint32_t jit_chain_limit;

    /* Remaining guest-instruction room in the current interpreter batch.
     * Conditional native spans use it to decline rather than cross the
     * scheduler boundary. Zero means execution is not inside xtensa_run().
     * Transient: it is neither architectural nor serialized. */
    uint32_t native_span_room;

    /* Peripheral timer-event hooks (TIMG LACT): fold peripheral alarms into
     * the next_timer_event mechanism so alarm interrupts fire on time and
     * can wake the core from WAITI. */
    void *periph_event_ctx;
    uint32_t (*periph_next_event)(xtensa_cpu_t *cpu);
    void (*periph_event)(xtensa_cpu_t *cpu);

    /* Optional execution-engine code-cache invalidation hook. */
    xtensa_code_invalidate_fn code_invalidate;
    void *code_invalidate_ctx;

    /* Cold companion to pc_hook_bitmap. Kept at the end so adding an exact
     * translation-time query does not disturb the interpreter's hot layout.
     * It has its own context because pc_hook/pc_hook_ctx may be wrapped by a
     * JIT, tracer, or debugger while this still describes the underlying
     * address hooks. NULL means the bitmap is the best information available. */
    xtensa_pc_hook_contains_fn pc_hook_contains;
    void *pc_hook_contains_ctx;

    /* Immutable core/SoC geometry. Kept cold so the classic predecode fast
     * path does not pay for target generality on every instruction. */
    const flexe_target_desc_t *target;

    /* Raise CoprocessorNDisabled for coprocessors that CPENABLE turns off.
     * An RTOS switches their registers lazily on that exception, so this is
     * set whenever the guest runs its own scheduler. The host-side FreeRTOS
     * stubs have no such handler and leave every coprocessor usable. */
    bool coprocessor_faults;

    /* ESP32-S3 vector unit, and the CPU GPIO port its instructions access
     * (see cpu_gpio.h). `changed` holds the output bits that toggled. */
    bool has_pie;
    xtensa_pie_state_t pie;
    void (*cpu_gpio_out)(void *ctx, uint32_t levels, uint32_t changed);
    uint32_t (*cpu_gpio_in)(void *ctx);
    void *cpu_gpio_ctx;
};

/* Native execution caches its event horizon for the duration of a short JIT
 * chain. Any change which can make an interrupt observable must invalidate
 * that horizon; interpreted execution simply pays this cold extra store. */
static inline void xtensa_native_chain_barrier(xtensa_cpu_t *cpu) {
    cpu->jit_chain_limit = 0u;
}

static inline bool xtensa_irq_is_deliverable(const xtensa_cpu_t *cpu) {
    uint32_t pending = cpu->interrupt & cpu->intenable;
    if (!pending)
        return false;

    int effective_level = XT_PS_INTLEVEL(cpu->ps);
    if (XT_PS_EXCM(cpu->ps) && XTENSA_EXCM_LEVEL > effective_level)
        effective_level = XTENSA_EXCM_LEVEL;

    while (pending) {
        int source = __builtin_ctz(pending);
        if (cpu->int_level[source] > effective_level)
            return true;
        pending &= pending - 1u;
    }
    return false;
}

static inline void xtensa_request_irq_check(xtensa_cpu_t *cpu) {
    cpu->irq_check = true;
    if (xtensa_irq_is_deliverable(cpu))
        xtensa_native_chain_barrier(cpu);
}

/* ESP-IDF's Xtensa spinlock owner words are the raw PRID values. Restrict
 * cooperative handoff to its exact "free -> this core" CAS shape: arbitrary
 * failed atomics must retain normal instruction-stream semantics. */
#define XTENSA_SPINLOCK_FREE        0xB33FFFFFu
#define XTENSA_SPINLOCK_OWNER_CORE0 0x0000CDCDu
#define XTENSA_SPINLOCK_OWNER_CORE1 0x0000ABABu

static inline bool xtensa_s32c1i_needs_handoff(const xtensa_cpu_t *cpu,
                                                uint32_t observed) {
    uint32_t other = cpu->core_id == 0 ? XTENSA_SPINLOCK_OWNER_CORE1
                                       : XTENSA_SPINLOCK_OWNER_CORE0;
    return cpu->scompare1 == XTENSA_SPINLOCK_FREE && observed == other;
}

/* Interpreter sampling profiler; see src/profile.c. The report is a no-op
 * unless built with -DFLEXE_PROFILE=ON. */
void xtensa_profile_report(void);
#if FLEXE_PROFILE_BUILD
void xtensa_profile_init(void);
void xtensa_profile_tick(uint32_t pc);
void xtensa_profile_tick_sp(uint32_t pc, uint32_t sp);
#endif

/*
 * Guest-visible elapsed time, in microseconds.
 *
 * Two counters make up the guest's clock and they measure disjoint things:
 * `cycle_count` counts cycles the emulator actually executed, and
 * `virtual_time_us` counts time it skipped past without executing any (a
 * delay with nothing else runnable, a stub that models a wait rather than
 * performing one). Elapsed time is therefore the *sum*.
 *
 * Taking the larger of the two instead -- which millis(), micros(),
 * esp_timer_get_time() and xTaskGetTickCount() all used to do -- stalls the
 * guest clock after any fast-forward, for however long it takes executed
 * cycles to catch up with the skipped total. Firmware sees time stand still
 * and esp_timer alarms armed during the stall come due late or never.
 *
 * Every site that skips time must credit exactly one of the two counters.
 */
static inline uint64_t xtensa_guest_time_us(const xtensa_cpu_t *cpu,
                                            uint32_t freq_mhz) {
    if (freq_mhz == 0) freq_mhz = 160;
    return cpu->cycle_count / freq_mhz + cpu->virtual_time_us;
}

/*
 * Inline register access helpers
 * Maps architectural register an to physical register via window
 */
static inline uint32_t ar_read(const xtensa_cpu_t *cpu, int n) {
    return cpu->ar[((cpu->windowbase * 4) + n) & 63];
}

static inline void ar_write(xtensa_cpu_t *cpu, int n, uint32_t val) {
    cpu->ar[((cpu->windowbase * 4) + n) & 63] = val;
}

/*
 * Sign extension helper
 */
static inline int32_t sign_extend(uint32_t val, int bits) {
    uint32_t sign_bit = 1u << (bits - 1);
    val &= (sign_bit << 1) - 1;  /* mask to 'bits' width */
    return (int32_t)((val ^ sign_bit) - sign_bit);
}

/* Highest adjacent physical register window (0..3) touched by an
 * instruction's architectural AR operands. The interpreter uses this to
 * raise precise window-overflow exceptions; translation engines use the same
 * decoder to decide which live-window collisions require fallback. */
unsigned xtensa_window_operand_need(const xtensa_cpu_t *cpu,
                                    uint32_t insn, int ilen);

/*
 * Instruction fetch: read 2 to 4 bytes from memory, return instruction word and length.
 * Returns instruction length (4 only on cores with the ESP32-S3 vector unit),
 * or 0 on error.
 */
int xtensa_fetch(const xtensa_cpu_t *cpu, uint32_t addr, uint32_t *insn_out);

/*
 * Special register access helpers for RSR/WSR/XSR
 */
uint32_t sr_read(const xtensa_cpu_t *cpu, int sr);
void     sr_write(xtensa_cpu_t *cpu, int sr, uint32_t val);

/*
 * Public API
 */
void xtensa_cpu_init(xtensa_cpu_t *cpu);
void xtensa_cpu_init_for_target(xtensa_cpu_t *cpu,
                                const flexe_target_desc_t *target);

/* Guest instructions this core retired. See cycle_count / insn_count. */
static inline uint64_t xtensa_retired_insns(const xtensa_cpu_t *cpu) {
    return cpu->insn_count;
}
void xtensa_cpu_reset(xtensa_cpu_t *cpu);
void xtensa_cpu_reset_for_target(xtensa_cpu_t *cpu,
                                 const flexe_target_desc_t *target);
void xtensa_predecode_build(xtensa_cpu_t *cpu);  /* Pre-decode instruction memory */
void xtensa_invalidate_code(xtensa_cpu_t *cpu, uint32_t addr, size_t len);
/* Have guest stores that change this CPU's translated code invalidate it
 * (predecode entries, and translations through cpu->code_invalidate). The
 * predecode build and jit_install_hook attach automatically; detach before
 * a CPU that shares memory goes away. */
void xtensa_code_watch_attach(xtensa_cpu_t *cpu);
void xtensa_code_watch_detach(xtensa_cpu_t *cpu);
int  xtensa_step(xtensa_cpu_t *cpu);
int  xtensa_run(xtensa_cpu_t *cpu, int max_cycles);
int  xtensa_disasm(const xtensa_cpu_t *cpu, uint32_t addr, char *buf, int bufsize);

/*
 * Exception/Interrupt support
 */
void xtensa_raise_exception(xtensa_cpu_t *cpu, int cause, uint32_t fault_pc, uint32_t vaddr);

/* Raise CoprocessorNDisabled for the lowest coprocessor in the mask `needed`
 * that CPENABLE turns off. Returns false when the instruction may proceed. */
bool xtensa_coprocessor_fault(xtensa_cpu_t *cpu, uint32_t needed,
                              uint32_t fault_pc);
void xtensa_check_interrupts(xtensa_cpu_t *cpu);
void xtensa_flush_windows(xtensa_cpu_t *cpu);

/* Perform the architectural exception transition for a high-register access
 * that reaches a live aliased window, or for ENTRY crossing a live window.
 * The access form is expressed as the highest adjacent logical window touched
 * (a4-a7 => 1, a8-a11 => 2, a12-a15 => 3). Both return false without changing
 * state when no exception applies or guest vectors are unavailable. */
bool xtensa_try_window_overflow_exception(xtensa_cpu_t *cpu,
                                          uint32_t fault_pc,
                                          unsigned window_need);
bool xtensa_try_entry_overflow_exception(xtensa_cpu_t *cpu,
                                         uint32_t fault_pc);

/* Perform the architectural exception transition for a RETW whose caller
 * window is not resident. Returns false without changing state when the guest
 * vectors are unavailable or the legacy shadow-fill path is authoritative. */
bool xtensa_try_retw_underflow_exception(xtensa_cpu_t *cpu,
                                         uint32_t fault_pc);

/* True when `base` contains all six canonical classic-ESP32 window vectors.
 * This is an ABI property, not a firmware-version fingerprint. */
bool xtensa_window_vectors_are_canonical(xtensa_mem_t *mem, uint32_t base);

/* Execute one canonical ESP32 register-window spill/fill vector as a single
 * host operation. The caller remains responsible for instruction/time
 * accounting and must first validate the vector table above. */
bool xtensa_fast_window_vector(xtensa_cpu_t *cpu, unsigned register_count,
                               bool underflow);

void xtensa_recompute_next_timer(xtensa_cpu_t *cpu);

/* Raise any ccompare/peripheral timer interrupts whose ccount has arrived and
 * recompute next_timer_event.  Callers that move ccount forward themselves
 * (the FreeRTOS idle fast-forward) must invoke this at each event boundary,
 * or every interrupt scheduled inside the skipped window is silently lost. */
void xtensa_fire_due_timers(xtensa_cpu_t *cpu);

/* Monotonic count of vectored interrupts; see xtensa_check_interrupts(). */
extern uint64_t g_xtensa_irq_dispatched;

/* Current CPU clock in MHz, from the ticks-per-microsecond word the ROM keeps.
 * Falls back to 160 when the guest has not written it yet. */
uint32_t xtensa_cpu_freq_mhz(const xtensa_cpu_t *cpu);

/* Advance CCOUNT across `cycles` of simulated time the core did not execute,
 * firing the timers inside the interval as it goes. Every site that moves a
 * core's clock forward without running it must use this rather than writing
 * cpu->ccount, or the guest's own FreeRTOS tick is skipped for the interval. */
void xtensa_advance_idle_cycles(xtensa_cpu_t *cpu, uint64_t cycles);

/*
 * Breakpoint support
 */
int  xtensa_set_breakpoint(xtensa_cpu_t *cpu, uint32_t addr);
int  xtensa_clear_breakpoint(xtensa_cpu_t *cpu, uint32_t addr);
void xtensa_clear_all_breakpoints(xtensa_cpu_t *cpu);

/*
 * JIT execution loop (defined in jit.c, used by main.c with -J flag).
 * Runs hot blocks as compiled native code, falling back to interpreter
 * for cold code and complex instructions.
 */
struct jit_state;
int xtensa_run_jit(struct jit_state *jit, xtensa_cpu_t *cpu, int max_cycles);

#endif /* XTENSA_H */
