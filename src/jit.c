#ifdef _MSC_VER
/* JIT is x86-64/ARM64 only, disable on MSVC for now */
#else

#include "jit.h"
#include "pie.h"
#include "target.h"
#if defined(__aarch64__)
#  include "jit_emit_arm64.h"
#  define JIT_ARCH_ARM64 1
#else
#  include "jit_emit_x64.h"
#  define JIT_ARCH_X64 1
#endif
#include "memory.h"
#include "rom_stubs.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <sys/mman.h>
#if defined(__APPLE__) && defined(__aarch64__)
#  include <pthread.h>
#  include <libkern/OSCacheControl.h>
#  define JIT_NEEDS_WX 1
#endif

/* ===== W^X + icache management =====
 * ARM64 instruction caches are not coherent with data writes, so the icache
 * must be invalidated after any code mutation (block emission, chain
 * patching) on every ARM64 OS. macOS also enforces W^X on JIT pages: write
 * mode and execute mode are toggled per-thread via
 * pthread_jit_write_protect_np(). On x86 these are no-ops. */
static inline void jit_icache_invalidate(void *start, size_t len) {
#if defined(JIT_NEEDS_WX)
    sys_icache_invalidate(start, len);
#elif defined(JIT_ARCH_ARM64)
    __builtin___clear_cache((char *)start, (char *)start + len);
#else
    (void)start; (void)len;
#endif
}
static inline void jit_wx_write_begin(void) {
#if defined(JIT_NEEDS_WX)
    pthread_jit_write_protect_np(0);
#endif
}
static inline void jit_wx_write_end(void *start, size_t len) {
#if defined(JIT_NEEDS_WX)
    pthread_jit_write_protect_np(1);
#endif
    jit_icache_invalidate(start, len);
}

/* ===== CPU struct field offsets (computed from xtensa_cpu_t layout) ===== */
/* These must match the struct in xtensa.h exactly */
#define CPU_OFF_AR          offsetof(xtensa_cpu_t, ar)
#define CPU_OFF_PC          offsetof(xtensa_cpu_t, pc)
#define CPU_OFF_CCOUNT      offsetof(xtensa_cpu_t, ccount)
#define CPU_OFF_NEXT_TIMER  offsetof(xtensa_cpu_t, next_timer_event)
#define CPU_OFF_WINDOWBASE  offsetof(xtensa_cpu_t, windowbase)
#define CPU_OFF_PS          offsetof(xtensa_cpu_t, ps)
#define CPU_OFF_SAR         offsetof(xtensa_cpu_t, sar)
#define CPU_OFF_LBEG        offsetof(xtensa_cpu_t, lbeg)
#define CPU_OFF_LEND        offsetof(xtensa_cpu_t, lend)
#define CPU_OFF_LCOUNT      offsetof(xtensa_cpu_t, lcount)
#define CPU_OFF_INTENABLE   offsetof(xtensa_cpu_t, intenable)
#define CPU_OFF_INTERRUPT   offsetof(xtensa_cpu_t, interrupt)
#define CPU_OFF_BR          offsetof(xtensa_cpu_t, br)
#define CPU_OFF_RUNNING     offsetof(xtensa_cpu_t, running)
#define CPU_OFF_HALTED      offsetof(xtensa_cpu_t, halted)
#define CPU_OFF_EXCEPTION   offsetof(xtensa_cpu_t, exception)
#define CPU_OFF_PC_WRITTEN  offsetof(xtensa_cpu_t, _pc_written)
#define CPU_OFF_JIT_FALLTHROUGH offsetof(xtensa_cpu_t, jit_fallthrough_dispatch)
#define CPU_OFF_LOOP_EXIT   offsetof(xtensa_cpu_t, jit_loop_exit)
#define CPU_OFF_IRQ_CHECK   offsetof(xtensa_cpu_t, irq_check)
#define CPU_OFF_JIT_CHAIN_LIMIT offsetof(xtensa_cpu_t, jit_chain_limit)
#define CPU_OFF_JIT_TIME_PREFIX offsetof(xtensa_cpu_t, jit_time_prefix)
#define CPU_OFF_JIT_TIME_ACCOUNTED offsetof(xtensa_cpu_t, jit_time_accounted)
#define CPU_OFF_CYCLE_COUNT offsetof(xtensa_cpu_t, cycle_count)
#define CPU_OFF_MEM         offsetof(xtensa_cpu_t, mem)
#define CPU_OFF_PC_HOOK     offsetof(xtensa_cpu_t, pc_hook)
#define CPU_OFF_PC_HOOK_CTX offsetof(xtensa_cpu_t, pc_hook_ctx)
#define CPU_OFF_HOOK_BITMAP offsetof(xtensa_cpu_t, pc_hook_bitmap)
#define CPU_OFF_PREDECODE   offsetof(xtensa_cpu_t, predecode)
#define CPU_OFF_WINDOWSTART offsetof(xtensa_cpu_t, windowstart)
#define CPU_OFF_REAL_WINDOW_VECTORS offsetof(xtensa_cpu_t, real_window_vectors)
#define CPU_OFF_WINDOW_CALLSIZE offsetof(xtensa_cpu_t, window_callsize)
#define CPU_OFF_MISC        offsetof(xtensa_cpu_t, misc)
#define CPU_OFF_EPC         offsetof(xtensa_cpu_t, epc)
#define CPU_OFF_EXCSAVE     offsetof(xtensa_cpu_t, excsave)
#define CPU_OFF_SCOMPARE1   offsetof(xtensa_cpu_t, scompare1)
#define CPU_OFF_LITBASE     offsetof(xtensa_cpu_t, litbase)
#define CPU_OFF_ACCLO       offsetof(xtensa_cpu_t, acclo)
#define CPU_OFF_ACCHI       offsetof(xtensa_cpu_t, acchi)
#define CPU_OFF_MR          offsetof(xtensa_cpu_t, mr)
#define CPU_OFF_CCOMPARE    offsetof(xtensa_cpu_t, ccompare)
#define CPU_OFF_VECBASE     offsetof(xtensa_cpu_t, vecbase)
#define CPU_OFF_EXCCAUSE    offsetof(xtensa_cpu_t, exccause)
#define CPU_OFF_EXCVADDR    offsetof(xtensa_cpu_t, excvaddr)
#define CPU_OFF_CPENABLE    offsetof(xtensa_cpu_t, cpenable)

/* Special registers whose interpreter semantics are a masked write to a CPU
 * field with no additional side effect. Keep this description shared by the
 * scanner and both the read/write emitters: maintaining three independent
 * switch lists previously made RSR ACCLO/ACCHI/M0..M3 compilable while the
 * corresponding WSR forms were silently left in the interpreter. */
typedef struct {
    int32_t offset;
    uint32_t write_mask;
} jit_plain_sr_t;

static bool jit_plain_sr(int sr, jit_plain_sr_t *out) {
    int32_t offset;
    uint32_t write_mask = UINT32_MAX;

    switch (sr) {
    case XT_SR_LBEG:      offset = CPU_OFF_LBEG; break;
    case XT_SR_LEND:      offset = CPU_OFF_LEND; break;
    case XT_SR_LCOUNT:    offset = CPU_OFF_LCOUNT; break;
    case XT_SR_SAR:       offset = CPU_OFF_SAR; write_mask = 0x3Fu; break;
    case XT_SR_BR:        offset = CPU_OFF_BR; write_mask = 0xFFFFu; break;
    case XT_SR_LITBASE:   offset = CPU_OFF_LITBASE; break;
    case XT_SR_SCOMPARE1: offset = CPU_OFF_SCOMPARE1; break;
    case XT_SR_ACCLO:     offset = CPU_OFF_ACCLO; break;
    case XT_SR_ACCHI:     offset = CPU_OFF_ACCHI; write_mask = 0xFFu; break;
    case XT_SR_MR0: case XT_SR_MR1: case XT_SR_MR2: case XT_SR_MR3:
        offset = (int32_t)(CPU_OFF_MR + (sr - XT_SR_MR0) * 4); break;
    case XT_SR_MISC0: case XT_SR_MISC1: case XT_SR_MISC2: case XT_SR_MISC3:
        offset = (int32_t)(CPU_OFF_MISC + (sr - XT_SR_MISC0) * 4); break;
    case XT_SR_EPC1: case XT_SR_EPC2: case XT_SR_EPC3:
    case XT_SR_EPC4: case XT_SR_EPC5: case XT_SR_EPC6: case XT_SR_EPC7:
        offset = (int32_t)(CPU_OFF_EPC + (sr - XT_SR_EPC1) * 4); break;
    case XT_SR_EPS2: case XT_SR_EPS3: case XT_SR_EPS4:
    case XT_SR_EPS5: case XT_SR_EPS6: case XT_SR_EPS7:
        offset = (int32_t)(offsetof(xtensa_cpu_t, eps) +
                           (sr - XT_SR_EPS2 + 1) * 4); break;
    case XT_SR_EXCSAVE1: case XT_SR_EXCSAVE2: case XT_SR_EXCSAVE3:
    case XT_SR_EXCSAVE4: case XT_SR_EXCSAVE5: case XT_SR_EXCSAVE6:
    case XT_SR_EXCSAVE7:
        offset = (int32_t)(CPU_OFF_EXCSAVE +
                           (sr - XT_SR_EXCSAVE1) * 4); break;
    case XT_SR_DEPC:      offset = (int32_t)offsetof(xtensa_cpu_t, depc); break;
    case XT_SR_CPENABLE:  offset = CPU_OFF_CPENABLE; break;
    case XT_SR_VECBASE:   offset = CPU_OFF_VECBASE; break;
    case XT_SR_EXCCAUSE:  offset = CPU_OFF_EXCCAUSE; break;
    case XT_SR_EXCVADDR:  offset = CPU_OFF_EXCVADDR; break;
    default:
        return false;
    }

    if (out) {
        out->offset = offset;
        out->write_mask = write_mask;
    }
    return true;
}

/* Memory struct offsets */
#define MEM_OFF_PAGE_TABLE  offsetof(xtensa_mem_t, page_table)
#define MEM_OFF_WRITE_PAGE_TABLE offsetof(xtensa_mem_t, write_page_table)

/* JIT state */
struct jit_state {
    /* Code cache */
    uint8_t    *code_cache;      /* mmap'd executable region */
    size_t      code_size;       /* Current usage */
    size_t      code_capacity;   /* Total capacity */

    /* Block hash table */
    jit_block_t hash[JIT_HASH_SIZE];

    /* Statistics */
    jit_stats_t stats;

    /* Differential verification mode: every native block is re-run through
     * the interpreter and the two results compared. verify_active guards
     * against the re-run dispatching back into the JIT. */
    bool verify;
    bool verify_active;
    uint64_t verify_blocks;
    uint64_t verify_mismatches;
    uint64_t verify_skipped;
    uint64_t verify_stub_hits;
    /* Why blocks were skipped. A summary that only reports a total cannot
     * distinguish "verified almost everything" from "skipped almost
     * everything", and both look like success. */
    uint64_t verify_skip_mmio;
    uint64_t verify_skip_stub;
    uint64_t verify_skip_irq;
    uint64_t verify_skip_exc;

    /* Hook chaining: JIT installs itself as a pc_hook, forwarding
     * non-JIT addresses to the original (ROM stubs) hook. */
    xtensa_pc_hook_fn original_hook;
    void             *original_hook_ctx;

    /* JIT-specific hook bitmap: set bits for compiled block PCs.
     * Merged with the ROM stub bitmap for the interpreter's fast path. */
    uint64_t jit_bitmap[HOOK_BITMAP_WORDS];

    /* Block chaining: pending jmp sites keyed by target (pc, wb) in a hash
     * table — O(1) record and O(1) resolve, replacing the old linear scan
     * of a 131K-entry slot array that made compilation quadratic. */
    uint8_t      *epilogue_stub;       /* shared pop/ret stub in code cache */
    uint8_t      *last_chain_entry;    /* chain entry of last compiled block */
    chain_pending_t pend[JIT_HASH_SIZE];

    /* Static branch targets recorded during the current compile (for the
     * descent loop in jit_compile_now). Reset per compile; single-threaded. */
    uint32_t      (*dt)[2];
    int            dt_count;
    /* Loop variant of the block currently being compiled, for the same
     * reason and with the same lifetime. */
    uint32_t       cur_lv;

    /* Hook bitmap management: at install we swap cpu->pc_hook_bitmap for a
     * JIT-owned merged copy (ROM stub bits | JIT block bits). orig_bitmap
     * keeps the pristine ROM-only bitmap so jit_scan_block can stop at real
     * stub hooks without being confused by JIT bits of already-compiled PCs. */
    const uint64_t *orig_bitmap;
    uint64_t       *merged_bitmap;

    /* Set when the code cache fills: no new blocks are compiled, but all
     * previously compiled blocks and chains keep executing. */
    bool          compile_disabled;

    /* Flash-MMU writes can occur inside a native block's memory helper. Do
     * not overwrite the code cache until that block has returned to C. */
    unsigned      execution_depth;
    bool          invalidate_pending;
    xtensa_mem_t *mem;           /* memory whose stores invalidate blocks */

    /* FLEXE_JIT_NOCHAIN debug: skip chain recording (all exits via epilogue) */
    int           no_chain;
};

/* ===== Hash table operations ===== */

/* Hash key combines PC and windowbase so each (pc, wb) pair gets its own slot.
 * This eliminates the runtime windowbase guard — blocks are compiled for a
 * specific windowbase and only found when that windowbase is active. */
/* A third key component: whether a zero-overhead loop was live, with its LEND
 * ahead of this PC, when the block was scanned. jit_scan_block() bounds a
 * block at LEND only in that case, so the same PC needs two compilations --
 * one that stops at LEND and one that does not -- and picking the wrong one
 * runs a loop body straight out of its loop. Giving each variant its own slot
 * is what makes that safe without recompiling on every alternation, which is
 * how an earlier attempt at this (keying on the LEND value itself) starved
 * guest_call8's step budget badly enough to break the stock-ROM BLE path. */
/* Both bounds matter. Compilation is driven from PCs the CPU is not sitting
 * at -- descent into branch targets, the branch-target ring, LBEG sampling --
 * and for those the live loop registers describe whatever loop the CPU is in,
 * not the candidate's. Testing only LEND classifies a PC that sits *before*
 * LBEG as in-loop, filing an unbounded block in the in-loop slot. The runtime
 * bound check then declines that block on every iteration, and since a
 * decline follows a hash hit, jit_get_block never runs and the correctly
 * bounded block never compiles -- the loop body interprets forever. */
static inline uint32_t jit_loop_variant(const xtensa_cpu_t *cpu, uint32_t pc) {
    return (cpu->lcount != 0u && pc >= cpu->lbeg && cpu->lend > pc) ? 1u : 0u;
}

#define JIT_LOOP_VARIANT_SALT 0x5F1D3B7u

/* Index mix. Every PC bit has to reach the index: Xtensa has 16-bit
 * instructions, so block heads land on 2-byte boundaries, and the old
 * `pc >> 2` folded every pair of heads inside one aligned word onto the same
 * slot. On Marauder that put 0x4011E548 and 0x4011E54B — three bytes apart —
 * in permanent conflict, recompiling each other 5,487 times. */
static inline uint32_t jit_mix(uint32_t pc, uint32_t wb, uint32_t lv) {
    uint32_t h = pc ^ (wb * 0x9E3779B9u) ^ (lv ? JIT_LOOP_VARIANT_SALT : 0u);
    h *= 0x85EBCA6Bu;
    h ^= h >> 13;
    return h;
}

static inline uint32_t jit_hash_key(uint32_t pc, uint32_t wb, uint32_t lv) {
    return jit_mix(pc, wb, lv) & JIT_SET_MASK;
}

/* The pending-chain table stays direct-mapped at full width — a lost entry
 * there costs an epilogue round-trip, never correctness — but it takes the
 * same mixed hash rather than the truncating one. */
static inline uint32_t jit_pend_key(uint32_t pc, uint32_t wb) {
    return jit_mix(pc, wb, 0u) & JIT_HASH_MASK;
}

static inline bool jit_target_supported(const flexe_target_desc_t *target) {
    return target &&
           target->translation_profile ==
               FLEXE_XTENSA_TRANSLATE_WINDOWED_COMMON;
}

/* Translate every target-described executable range. Exact ROM/service hooks
 * remain dispatch boundaries because jit_scan_block() consults the target's
 * authoritative hook query before decoding each instruction; ordinary mask-
 * ROM code does not need to pay the interpreter cost merely because other ROM
 * addresses are virtualized. A mapped-page miss is still rejected by the
 * scanner, so a broad MMU aperture in the descriptor is safe here. */
static inline bool jit_pc_is_candidate(const xtensa_cpu_t *cpu, uint32_t pc) {
    const flexe_target_desc_t *target = cpu ? cpu->target : NULL;
    return jit_target_supported(target) &&
           flexe_target_pc_is_executable(target, pc);
}

/* Preserve the complete cache key. The old representation XORed WINDOWBASE
 * into the high PC nibble, which assumed every translated PC lived in the
 * classic ESP32 0x40...... aperture. ESP32-S3 flash executes at 0x42......;
 * more importantly, that packing was not one-to-one for arbitrary executable
 * ranges. Seven otherwise-unused flag bits hold WB and the loop variant while
 * the PC remains exact, keeping jit_block_t at 32 bytes. */
#define JIT_BLK_KEY_WB_SHIFT 2u
#define JIT_BLK_KEY_WB_MASK  (0xFu << JIT_BLK_KEY_WB_SHIFT)
#define JIT_BLK_KEY_LV       (1u << 6)
#define JIT_BLK_KEY_MASK     (JIT_BLK_KEY_WB_MASK | JIT_BLK_KEY_LV)

static inline uint16_t jit_block_key(uint32_t wb, uint32_t lv) {
    return (uint16_t)(((wb & 0xFu) << JIT_BLK_KEY_WB_SHIFT) |
                      (lv ? JIT_BLK_KEY_LV : 0u));
}

static inline bool jit_block_matches(const jit_block_t *block, uint32_t pc,
                                     uint32_t wb, uint32_t lv) {
    return (block->flags & JIT_BLK_VALID) != 0u && block->pc == pc &&
           (block->flags & JIT_BLK_KEY_MASK) == jit_block_key(wb, lv);
}

static inline jit_block_t *jit_set_of(jit_state_t *jit, uint32_t pc,
                                      uint32_t wb, uint32_t lv) {
    return &jit->hash[jit_hash_key(pc, wb, lv) * JIT_WAYS];
}

static jit_block_t *jit_lookup(jit_state_t *jit, uint32_t pc, uint32_t wb,
                               uint32_t lv) {
    jit_block_t *set = jit_set_of(jit, pc, wb, lv);
    for (unsigned w = 0; w < JIT_WAYS; w++)
        if (set[w].code && jit_block_matches(&set[w], pc, wb, lv))
            return &set[w];
    return NULL;
}

/* Resolve a runtime control-flow target to the guarded entry of an already
 * compiled block. Static exits are patched directly, but RETW computes both
 * its PC and windowbase from architectural state and therefore needs this
 * exact lookup at runtime. Generated RETW code passes the values it already
 * computed instead of storing and immediately reloading them here. A miss
 * simply returns through the normal C dispatcher, which hot-counts and
 * compiles the target as before. */
static void *jit_dynamic_chain_lookup(jit_state_t *jit, xtensa_cpu_t *cpu,
                                      uint32_t windowbase, uint32_t pc) {
    if (jit->no_chain || jit->invalidate_pending)
        return NULL;

    if (!jit_pc_is_candidate(cpu, pc))
        return NULL;

    uint32_t lv = jit_loop_variant(cpu, pc);
    if (lv != 0u)
        return NULL;

    jit_block_t *block = jit_lookup(jit, pc, windowbase, 0u);
    if (!block || !block->chain_entry)
        return NULL;

    /* Variant zero also covers a target before the live loop's LBEG. Do the
     * same rare cross-boundary rejection as jit_pc_hook before entering a
     * block that would otherwise run across LEND. */
    if (cpu->lcount != 0u && cpu->lend > pc && cpu->lend <= block->end_pc)
        return NULL;
    return block->chain_entry;
}

static jit_block_t *jit_get_or_create(jit_state_t *jit, uint32_t pc,
                                      uint32_t wb, uint32_t lv) {
    jit_block_t *set = jit_set_of(jit, pc, wb, lv);
    jit_block_t *victim = NULL;

    for (unsigned w = 0; w < JIT_WAYS; w++) {
        jit_block_t *b = &set[w];
        if (jit_block_matches(b, pc, wb, lv))
            return b;
        if (!(b->flags & JIT_BLK_VALID)) {
            /* A free way always wins. This must replace an earlier occupied
             * candidate, not merely a NULL victim: keeping way 0 after seeing
             * an empty way collapsed the table back to direct-mapped and made
             * WLED recompile 93.6% of its emitted blocks. */
            victim = b;
            break;
        }
        if (victim && !(victim->flags & JIT_BLK_VALID)) continue;
        /* Compiled code outranks anything not yet compiled, whatever its
         * counter says: hot-counting traffic must not be able to throw away
         * work already done. Among equals, the coldest goes. */
        if (!victim ||
            (!b->code && victim->code) ||
            (!b->code == !victim->code && b->exec_count < victim->exec_count))
            victim = b;
    }

    victim->pc = pc;
    victim->code = NULL;
    victim->chain_entry = NULL;
    victim->end_pc = 0;
    victim->exec_count = 0;
    victim->guest_insns = 0;
    victim->flags = (uint16_t)(JIT_BLK_VALID | jit_block_key(wb, lv));
    return victim;
}

/* ===== Instruction fetch for block scanning ===== */

static int jit_fetch(xtensa_cpu_t *cpu, uint32_t addr, uint32_t *insn_out) {
    /* Use predecode table if available */
#if PREDECODE_SIZE > 0
    if (cpu->predecode) {
        uint32_t off = addr - PREDECODE_BASE;
        if (off < PREDECODE_SIZE) {
            uint32_t packed = cpu->predecode[off];
            if (packed) {
                *insn_out = PREDECODE_INSN(packed);
                return (int)PREDECODE_ILEN(packed);
            }
        }
    }
#endif
    /* Block compilation is cold relative to execution; use the canonical
     * fetch so page-boundary and unmapped-page behavior cannot diverge. */
    return xtensa_fetch(cpu, addr, insn_out);
}

/* ===== Block scanning: determine block boundaries ===== */

typedef struct {
    uint32_t insns[JIT_MAX_BLOCK_INSNS];
    uint32_t pcs[JIT_MAX_BLOCK_INSNS];
    int      ilens[JIT_MAX_BLOCK_INSNS];
    int      count;
    uint32_t end_pc;   /* PC after last instruction */
    bool     ends_at_lend; /* Truncated at LEND: fall-through is a loop back-edge */
} jit_scan_t;

/* Check if a PC is an underlying address-hook boundary (NOT a JIT block).
 * The optional exact query is authoritative. A hook bitmap is only a fast
 * "maybe": its modulo index aliases every 2 MiB (and PCs in the same aligned
 * word), so treating a set bit as exact can make unrelated guest functions
 * permanently untranslatable. Keep the bitmap fallback for embedders whose
 * custom hooks do not provide the richer contract. */
static int is_hook_addr(jit_state_t *jit, xtensa_cpu_t *cpu, uint32_t pc) {
    if (cpu->pc_hook_contains)
        return cpu->pc_hook_contains(pc, cpu->pc_hook_contains_ctx);
    const uint64_t *bm = jit->orig_bitmap;
    if (!bm) return 0;
    uint32_t idx = (pc >> 2) & (HOOK_BITMAP_BITS - 1);
    return (bm[idx / 64] >> (idx & 63)) & 1;
}

/* Classify instruction: can it be JIT-compiled?
 * Returns: 0 = compilable, 1 = block terminator (branch), 2 = fallback (end block) */
static int classify_for_jit(uint32_t insn, int ilen) {
    if (ilen == 4) return 2; /* ESP32-S3 vector instructions */
    if (ilen == 2) {
        int op0 = insn & 0xF;
        switch (op0) {
        case 0x8:  /* L32I.N */
        case 0x9:  /* S32I.N */
        case 0xA:  /* ADD.N */
        case 0xB:  /* ADDI.N */
            return 0;
        case 0xC: {
            int t_hi = ((insn >> 4) & 0xF) >> 2;
            if (t_hi < 2) return 0;  /* MOVI.N */
            return 3;  /* BEQZ.N / BNEZ.N — conditional, side-exit */
        }
        case 0xD: {
            int r = (insn >> 12) & 0xF;
            if (r == 0) return 0;  /* MOV.N */
            if (r == 15) {
                int t = (insn >> 4) & 0xF;
                if (t == 0) return 1;  /* RET.N — terminator */
                if (t == 1) return 1;  /* RETW.N — block terminator */
                if (t == 3) return 0;  /* NOP.N */
                return 2;  /* BREAK.N, ILL.N — fallback */
            }
            return 2;  /* unknown narrow */
        }
        default: return 2;
        }
    }

    /* 24-bit instruction */
    int op0 = insn & 0xF;
    switch (op0) {
    case 0: { /* QRST */
        int op1 = (insn >> 16) & 0xF;
        int op2 = (insn >> 20) & 0xF;
        int r = (insn >> 12) & 0xF;
        switch (op1) {
        case 0: /* RST0 */
            switch (op2) {
            case 0: { /* ST0 specials */
                int m = (insn >> 6) & 3;
                int nn = (insn >> 4) & 3;
                if (r == 0) {
                    if (m == 2 && nn == 0) return 1;  /* RET */
                    if (m == 2 && nn == 1) return 1;  /* RETW — block terminator */
                    if (m == 2 && nn == 2) return 1;  /* JX — terminator */
                    /* CALLX is a block terminator like JX, not something to
                     * give up on. Treating it as a fallback truncated the
                     * block *before* it, and firmware calls through function
                     * pointers constantly -- every Arduino and IDF driver
                     * table. */
                    if (m == 3) return 1;
                    return 2;
                }
                if (r == 1) return 0;  /* MOVSP — guarded architectural move */
                if (r == 2)
                    return xtensa_sync_encoding_valid(insn) ? 0 : 2;
                if (r == 3) {
                    /* The architectural window spill/fill vectors end in
                     * RFWO/RFWU. They are self-contained block terminators;
                     * the other exception-return forms remain interpreted. */
                    int rt = (insn >> 4) & 0xF;
                    int rs = (insn >> 8) & 0xF;
                    if (rt == 0 && (rs == 4 || rs == 5)) return 1;
                    return 2;
                }
                if (r == 4) return 2;  /* BREAK */
                if (r == 5) return 2;  /* SYSCALL */
                if (r == 6) return 0;  /* RSIL */
                if (r == 7) return 2;  /* WAITI */
                return 0; /* ANY4/ALL4/ANY8/ALL8 */
            }
            case 1: return 0;  /* AND */
            case 2: return 0;  /* OR */
            case 3: return 0;  /* XOR */
            case 4: { /* ST1: shift-amount setup */
                if (r <= 4 || r == 14 || r == 15) return 0; /* SSR/SSL/SSA8L/SSA8B/SSAI/NSA/NSAU */
                if (r == 8) return 1; /* ROTW — guarded window-context terminator */
                return 2;
            }
            case 5: return 2;  /* TLB */
            case 6: return 0;  /* RT0: NEG, ABS */
            case 8:  return 0;  /* ADD */
            case 9:  return 0;  /* ADDX2 */
            case 10: return 0;  /* ADDX4 */
            case 11: return 0;  /* ADDX8 */
            case 12: return 0;  /* SUB */
            case 13: return 0;  /* SUBX2 */
            case 14: return 0;  /* SUBX4 */
            case 15: return 0;  /* SUBX8 */
            default: return 2;
            }
        case 1: /* RST1 */
            switch (op2) {
            case 0: case 1: return 0;  /* SLLI */
            case 2: case 3: return 0;  /* SRAI */
            case 4: return 0;  /* SRLI */
            case 6: return 2;  /* XSR — may have side effects */
            case 8: return 0;  /* SRC */
            case 9: return 0;  /* SRL */
            case 10: return 0; /* SLL */
            case 11: return 0; /* SRA */
            case 12: return 0; /* MUL16U */
            case 13: return 0; /* MUL16S */
            default: return 2;
            }
        case 2: /* RST2 */
            switch (op2) {
            case 8: return 0;  /* MULL */
            case 6: return 0;  /* SALTU */
            case 7: return 0;  /* SALT */
            case 10: return 0; /* MULUH */
            case 11: return 0; /* MULSH */
            case 13: case 14: case 15:
                return 0;      /* QUOS / REMU / REMS */
            /* QUOU: compilable, but it was held for two weeks and the
             * reason is worth keeping, because it was never this emitter.
             *
             * It is the most common of the four -- 1,042 of the 1,639
             * instructions the scanner could not compile on a Marauder run.
             * Enabling it used to make the v1.15.1 stock-ROM scenario hang,
             * and the cause was a *timing* perturbation, not a miscompile:
             * the scenario injects a BLE advertisement through guest_call8(),
             * which hijacks a core, and if that lands on a task midway
             * through a FreeRTOS list update the injected handler walks an
             * inconsistent list forever. Compiling one more opcode moved the
             * injection onto such a moment.
             *
             * What actually fixed it was unrelated to both: idle stopped
             * being simulated one cycle per dispatch (see xtensa_run), which
             * shifted the injection off the bad moment. The harness also
             * waits for both cores to be halted in WAITI now, which is a
             * sounder precondition than the PS.INTLEVEL test it replaced --
             * vTaskSuspendAll does not raise INTLEVEL -- but QUOU passes
             * with or without it, so do not credit the guard for this.
             *
             * Established, so none of it needs redoing: QUOS/REMU/REMS share
             * the identical guard, helper and register plumbing; the
             * divide-by-zero fault path is never taken (instrumented, zero
             * hits); --verify reports zero mismatches with chaining live; and
             * advancing the peer core during a synthetic call changes nothing,
             * because the conflict is with the interrupted task on the *same*
             * core. The underlying fragility is still there: every
             * host-initiated event -- WiFi, BLE, esp_timer -- goes through
             * guest_call8, and a big enough timing change can resurrect it. */
            case 12: return 0; /* QUOU */
            default: return 2;
            }
        case 3: /* RST3 */
            switch (op2) {
            case 0: return 0;  /* RSR */
            case 1: { /* WSR — some have side effects */
                int sr = ((insn >> 8) & 0xFF);
                if (jit_plain_sr(sr, NULL))
                    return 0;
                switch (sr) {
                case XT_SR_PS:
                    return 0;  /* Side effects emitted below. */
                case XT_SR_WINDOWBASE: case XT_SR_WINDOWSTART:
                    /* Changing the register-window context invalidates the
                     * block's compile-time mapping or entry guard. Compile
                     * the write, then dispatch in the new context. */
                    return 1;
                default:
                    return 2;  /* CCOUNT, CCOMPARE, INTENABLE, etc — side effects */
                }
            }
            case 2: return 0;  /* SEXT */
            case 3: return 0;  /* CLAMPS */
            case 4: case 5: case 6: case 7: return 0;  /* MIN/MAX/MINU/MAXU */
            case 8: case 9: case 10: case 11: return 0;  /* MOVEQZ/MOVNEZ/MOVLTZ/MOVGEZ */
            case 12: case 13: return 0;  /* MOVF/MOVT */
            case 14: case 15: return 0;  /* RUR/WUR */
            default: return 2;
            }
        case 4: case 5: return 0;  /* EXTUI */
        case 9: /* LSC4: architectural register-window spill/fill transfers */
            return (op2 == 0 || op2 == 4) ? 0 : 2;  /* L32E / S32E */
        default: return 2;  /* FP, MAC16, LSCX, etc */
        }
    }
    case 1: return 0;  /* L32R */
    case 2: { /* LSAI */
        int r = (insn >> 12) & 0xF;
        switch (r) {
        case 0: case 1: case 2: return 0;  /* L8UI, L16UI, L32I */
        case 4: case 5: case 6: return 0;  /* S8I, S16I, S32I */
        case 7: return 0;  /* CACHE ops (no-op) */
        case 9: return 0;  /* L16SI */
        case 0xA: return 0;  /* MOVI */
        case 0xB: return 0;  /* L32AI */
        case 0xC: return 0;  /* ADDI */
        case 0xD: return 0;  /* ADDMI */
        case 0xE: return 0;  /* S32C1I — compiled via a helper call */
        case 0xF: return 0;  /* S32RI */
        default: return 2;
        }
    }
    case 5: return 1;  /* CALLN — block terminator (compiled) */
    case 6: { /* SI: J, BZ, BI0, BI1 */
        int nn = (insn >> 4) & 3;
        if (nn == 0) return 1;  /* J — terminator */
        if (nn == 1) return 3;  /* BZ (BEQZ/BNEZ/BLTZ/BGEZ) — conditional */
        if (nn == 2) return 3;  /* BI0 (BEQI/BNEI/BLTI/BGEI) — conditional */
        /* nn == 3: BI1 */
        int m = (insn >> 6) & 3;
        if (m == 0) return 1;  /* ENTRY — block terminator (compiled) */
        if (m == 1) {
            int r = (insn >> 12) & 0xF;
            if (r == 0 || r == 1) return 3;  /* BF/BT — conditional */
            if (r >= 8 && r <= 10) return 1; /* LOOP family — context terminator */
            return 2;
        }
        return 3;  /* BLTUI/BGEUI — conditional */
    }
    case 7: return 3;  /* B — conditional branches get side-exits */
    default: return 2;  /* FP loads, MAC16, etc */
    }
}

/* Scan a basic block starting at pc */
static void jit_scan_block(jit_state_t *jit, xtensa_cpu_t *cpu, uint32_t pc,
                           jit_scan_t *scan) {
    scan->count = 0;
    scan->ends_at_lend = false;
    uint32_t cur_pc = pc;
    uint32_t page_end = (pc & ~0xFFFu) + 0x1000;

    /* If a zero-overhead loop is active *and this block is inside it*, stop
     * at lend so the loop-back check in jit_run fires between blocks. The
     * LBEG half of the test matters because compilation is driven from PCs
     * the CPU is not at; see jit_loop_variant(). */
    uint32_t lend = (cpu->lcount != 0u && pc >= cpu->lbeg && pc < cpu->lend)
                  ? cpu->lend : 0;

    for (int i = 0; i < JIT_MAX_BLOCK_INSNS; i++) {
        /* Stop at page boundary */
        if (cur_pc >= page_end) break;

        /* Stop at hook addresses (stubs) */
        if (is_hook_addr(jit, cpu, cur_pc)) break;

        uint32_t insn;
        int ilen = jit_fetch(cpu, cur_pc, &insn);
        if (ilen == 0) break;

        int cls = classify_for_jit(insn, ilen);

        scan->insns[i] = insn;
        scan->pcs[i] = cur_pc;
        scan->ilens[i] = ilen;
        scan->count = i + 1;
        cur_pc += (uint32_t)ilen;

        /* Stop at loop end boundary: the instruction AT lend is the last
         * one before the loop-back fires, so include it then stop. */
        if (lend && cur_pc >= lend) { scan->ends_at_lend = true; break; }

        if (cls == 1) {
            /* Block terminator (call/ret/jmp) — include it, then stop */
            break;
        }
        if (cls == 2) {
            /* Fallback instruction — don't include it, back up */
            scan->count = i;
            cur_pc -= (uint32_t)ilen;
            break;
        }
        /* cls 0 (straight-line) and cls 3 (conditional branch with
         * side-exit) both continue the trace. */
    }
    scan->end_pc = cur_pc;
}

/* ===== Code generation ===== */

/* CPU register R15, MEM pointer R14 */
#define REG_CPU  R15
#define REG_MEM  R14

/* Guest-insn accumulator. Every block exit ADDS its count into the
 * accumulator; the epilogue returns the total to jit_pc_hook. It must
 * survive the whole block body (all instruction emitters clobber RAX..RDI
 * plus the guest-mapped R8..R13).
 *
 * ARM64: X27 — callee-saved, outside the RAX..R15 compat enum, saved in
 *        the block prologue/epilogue. Body code never touches it.
 * x86:   no free register exists (R8-R13 hold guest registers via RA_HOST,
 *        R14/R15 hold mem/cpu, and RAX..RDI plus RBP are body scratch), so
 *        the total lives in cpu->jit_acc. x86 adds to and compares against
 *        memory directly, so a block exit still costs one instruction, as
 *        in the ARM64 register form; the epilogue loads it into EAX. */
#ifdef JIT_ARCH_ARM64
#define REG_ACC  27  /* X27 */
#define REG_CHAIN_LIMIT 28  /* X28, live across the complete native chain */
static inline void emit_acc_zero(emit_t *e) { emit_mov_reg_imm32(e, REG_ACC, 0); }
static inline void emit_acc_add(emit_t *e, int n) {
    if (n) emit_add_reg32_imm32(e, REG_ACC, n);
}
/* Limit check: continue only if this complete block fits before the
 * dispatcher-computed timer/scheduler horizon. Testing the accumulator alone
 * let a 64-instruction block cross a timer deadline by 63 instructions. */
static inline int emit_acc_cap_jcc(emit_t *e, unsigned block_insns) {
    emit_mov_reg32_reg32(e, RAX, REG_ACC);
    emit_add_reg32_imm32(e, RAX, (int32_t)block_insns);
    emit_cmp_reg32(e, RAX, REG_CHAIN_LIMIT);
    return emit_jcc_rel32(e, CC_BE);
}
#else
#define CPU_OFF_JIT_ACC  offsetof(xtensa_cpu_t, jit_acc)
static inline void emit_acc_zero(emit_t *e) {
    emit_store32_disp_imm(e, REG_CPU, (int32_t)CPU_OFF_JIT_ACC, 0);
}
static inline void emit_acc_add(emit_t *e, int n) {
    if (n) emit_add32_disp_imm(e, REG_CPU, (int32_t)CPU_OFF_JIT_ACC, (uint32_t)n);
}
static inline int emit_acc_cap_jcc(emit_t *e, unsigned block_insns) {
    emit_load32_disp(e, RAX, REG_CPU, (int32_t)CPU_OFF_JIT_ACC);
    emit_add_reg32_imm32(e, RAX, (int32_t)block_insns);
    emit_cmp32_mem(e, RAX, REG_CPU, (int32_t)CPU_OFF_JIT_CHAIN_LIMIT);
    return emit_jcc_rel32(e, CC_BE);
}
#endif

/* Bit-test branch conditions. x86 BT sets CF=bit, so "bit clear" branches
 * use CC_AE (CF=0) and "bit set" uses CC_B. The ARM64 lowering uses TST,
 * which sets Z=1 when the masked bit is clear. */
#ifdef JIT_ARCH_ARM64
#define JIT_CC_BIT_CLEAR  CC_E
#define JIT_CC_BIT_SET    CC_NE
#else
#define JIT_CC_BIT_CLEAR  CC_AE
#define JIT_CC_BIT_SET    CC_B
#endif

/* Compute the offset into cpu->ar[] for guest register n,
 * given windowbase*4 is a compile-time constant per block.
 * Returns byte offset from cpu base. */
static inline int32_t ar_offset(int wb4, int n) {
    return (int32_t)(CPU_OFF_AR + ((uint32_t)(wb4 + n) & 63) * 4);
}

/* ===== Register Allocation ===== */

/* Host registers that may hold guest registers.
 * R12-R13 are callee-saved, so they survive the memory slow path's C calls
 * untouched; R8-R11 are caller-saved and are pushed and popped around it. */
#define RA_COUNT 6

static const int8_t RA_HOST[RA_COUNT] = { R12, R13, R8, R9, R10, R11 };

typedef struct {
    uint8_t dirty;          /* bit i set = slot i was written */
    uint8_t loaded;         /* bit i set = slot i is live in its host reg */
    /* Set for a block that keeps its registers resident across a native loop
     * back-edge. Such a block's exits cannot flush the dirty set as it stands
     * where the exit is *written*, because on the second and later iterations
     * registers written further down the body are already dirty from the
     * previous pass and live only in host registers. Their write-back has to
     * be deferred to a stub emitted after the body, where the dirty set is
     * complete. Safe only because such a block preloads every mapped
     * register, so a host register named by the full set always holds a
     * valid value even on a path that never wrote it. */
    uint8_t defer_flush;
    int8_t  slot[16];       /* guest ar index -> slot, or -1 for spilled */
    int8_t  greg[RA_COUNT]; /* slot -> guest ar index, or -1 for unused */
} regalloc_t;

/* Which guest registers get host registers for this block.
 *
 * The map used to be fixed at a1-a6, which suits the windowed ABI's argument
 * registers but not the code a compiler emits inside a function, where the
 * hot values sit wherever the register allocator put them -- frequently
 * a8-a15. Every reference to one of those was a load or a store, and in a
 * loop body that is per iteration. Counting references over the block and
 * keeping the busiest costs one pass over instructions that are already
 * decoded, and pays for itself the first time a loop keeps its accumulator
 * above a7.
 *
 * Any choice is correct: a guest register that is not in the map is simply
 * accessed in memory. So the operand extraction only has to be a good guess.
 * It reads the r/s/t nibbles at bits 15:12, 11:8 and 7:4, skipping the fields
 * the common formats use as immediates -- a stray vote only wastes a slot.
 *
 * a0 is never allocated. CALLn writes the return address straight into ar[]
 * and RETW reads it back the same way, neither through the allocator. Every
 * other direct ar[] access is either window-relative past a15 (CALLn's
 * rotated slots, at n = 16, 32 or 48) or happens after a flush that ends the
 * block (ENTRY), so a0 is the whole of the exclusion. */
static void ra_init(regalloc_t *ra, const jit_scan_t *scan) {
    memset(ra, 0, sizeof *ra);
    for (int n = 0; n < 16; n++) ra->slot[n] = -1;
    for (int i = 0; i < RA_COUNT; i++) ra->greg[i] = -1;

    uint16_t votes[16];
    memset(votes, 0, sizeof votes);

    for (int i = 0; i < scan->count; i++) {
        uint32_t insn = scan->insns[i];
        int t = (int)((insn >> 4) & 0xF);
        int sreg = (int)((insn >> 8) & 0xF);
        int r = (int)((insn >> 12) & 0xF);
        int op0 = (int)(insn & 0xF);
        int vt = 1, vs = 1, vr = 1;
        if (scan->ilens[i] == 2) {
            switch (op0) {
            case 0x8: case 0x9: vr = 0; break;          /* L32I.N/S32I.N: r is the offset */
            case 0xB: vt = 0; break;                    /* ADDI.N: t is the immediate */
            case 0xC: vt = 0; vr = 0; break;            /* MOVI.N / BEQZ.N: s only */
            default: break;
            }
        } else {
            switch (op0) {
            case 0:
                /* L32E/S32E encode their negative stack displacement in r,
                 * not a third architectural register. */
                if (((insn >> 16) & 0xF) == 9) vr = 0;
                /* ROTW's t nibble is a signed immediate; it has no AR
                 * operands and should not displace a useful allocation. */
                if (((insn >> 16) & 0xF) == 0 &&
                    ((insn >> 20) & 0xF) == 4 && r == 8)
                    vt = vs = vr = 0;
                break;
            case 1: vs = 0; vr = 0; break;              /* L32R: t and a literal */
            case 2: vr = 0; break;                      /* LSAI: r is the sub-opcode */
            case 5: vt = 0; vs = 0; vr = 0; break;      /* CALLn: no register fields */
            case 6: vt = 0; vr = 0; break;              /* BRI/LOOP: s and a literal */
            default: break;                             /* QRST etc: r, s and t */
            }
        }
        if (vt) votes[t]++;
        if (vs) votes[sreg]++;
        if (vr) votes[r]++;
    }
    votes[0] = 0;   /* a0 is never a candidate */

    for (int i = 0; i < RA_COUNT; i++) {
        int best = -1;
        for (int n = 1; n < 16; n++)
            if (votes[n] > 0 && (best < 0 || votes[n] > votes[best])) best = n;
        if (best < 0) break;
        ra->slot[best] = (int8_t)i;
        ra->greg[i] = (int8_t)best;
        votes[best] = 0;
    }
}

/* Load guest ar[n] into dst_x86. Uses host reg if allocated. */
static void ra_load_ar(emit_t *e, regalloc_t *ra, int dst_x86, int wb4, int n) {
    int bit = (n >= 0 && n < 16) ? ra->slot[n] : -1;
    if (bit >= 0) {
        int host = RA_HOST[bit];
        if (!(ra->loaded & (1u << bit))) {
            /* Load from memory into host reg */
            emit_load32_disp(e, host, REG_CPU, ar_offset(wb4, n));
            ra->loaded |= (uint8_t)(1u << bit);
        }
        if (dst_x86 != host) {
            emit_mov_reg32_reg32(e, dst_x86, host);
        }
    } else {
        /* Spilled — direct memory load */
        emit_load32_disp(e, dst_x86, REG_CPU, ar_offset(wb4, n));
    }
}

/* Most ALU instructions a compiler emits write back to a register they also
 * read -- `ar = as OP x` with r == s -- because that is what an induction
 * variable or an accumulator looks like. Compiling those through the generic
 * load-into-RAX / operate / store-back template costs two register moves that
 * do nothing: when the guest register is allocated, the operation can be done
 * on its host register directly.
 *
 * Returns the host register to operate on in place, or -1 to use the template.
 * Marks the register loaded and dirty, exactly as ra_load_ar + ra_store_ar
 * would have. */
static int ra_inplace(emit_t *e, regalloc_t *ra, int wb4, int r, int s) {
    if (r != s || r < 1 || r > 15) return -1;
    int bit = ra->slot[r];
    if (bit < 0) return -1;
    int host = RA_HOST[bit];
    if (!(ra->loaded & (1u << bit))) {
        emit_load32_disp(e, host, REG_CPU, ar_offset(wb4, r));
        ra->loaded |= (uint8_t)(1u << bit);
    }
    ra->dirty |= (uint8_t)(1u << bit);
    return host;
}


/* Address register for a base+offset guest memory access.
 *
 * The memory emitters take any register that is not one of their RAX/RCX/RDX
 * scratch, so when the offset is zero and the base is allocated there is
 * nothing to compute: hand back the base's own host register. Otherwise
 * materialise the address in RSI as before. A zero offset is the common case
 * for L32I.N/S32I.N, and the copy this removes sat in the middle of every
 * such access. */
static int ra_addr_reg(emit_t *e, regalloc_t *ra, int wb4, int s, int32_t off) {
    int bit = (off == 0 && s >= 1 && s <= 15) ? ra->slot[s] : -1;
    if (bit >= 0) {
        int host = RA_HOST[bit];
        if (!(ra->loaded & (1u << bit))) {
            emit_load32_disp(e, host, REG_CPU, ar_offset(wb4, s));
            ra->loaded |= (uint8_t)(1u << bit);
        }
        return host;
    }
    ra_load_ar(e, ra, RSI, wb4, s);
    emit_add_reg32_imm32(e, RSI, off);
    return RSI;
}

/* Store x86 reg into guest ar[n]. Defers write if allocated. */
static void ra_store_ar(emit_t *e, regalloc_t *ra, int src_x86, int wb4, int n) {
    int bit = (n >= 0 && n < 16) ? ra->slot[n] : -1;
    if (bit >= 0) {
        int host = RA_HOST[bit];
        if (src_x86 != host) {
            emit_mov_reg32_reg32(e, host, src_x86);
        }
        ra->dirty |= (uint8_t)(1u << bit);
        ra->loaded |= (uint8_t)(1u << bit);
    } else {
        /* Spilled — write-through immediately */
        emit_store32_disp(e, src_x86, REG_CPU, ar_offset(wb4, n));
    }
}

/* Drop whatever the allocator holds for guest ar[n], without writing it back.
 * For use where an instruction writes ar[n] in memory itself: the old value is
 * dead, and leaving the dirty bit set would let a later flush put it back over
 * what was just written. */
static void ra_invalidate(regalloc_t *ra, int n) {
    if (n < 0 || n > 15) return;
    int bit = ra->slot[n];
    if (bit < 0) return;
    ra->dirty  &= (uint8_t)~(1u << bit);
    ra->loaded &= (uint8_t)~(1u << bit);
}

/* Flush all dirty allocated regs to memory. Called at block exits.
 * Dirty bits persist for the full block compilation (reset via regalloc_t ra = {0,0}
 * at each new block). Both branch exits emit the same stores — the second is
 * redundant but correct. Cost: ≤2 extra mov instructions at one exit per block. */
static void ra_flush_mask(emit_t *e, const regalloc_t *ra, int wb4,
                          uint8_t dirty) {
    for (int i = 0; i < RA_COUNT; i++) {
        if (ra->greg[i] >= 0 && (dirty & (1u << i))) {
            emit_store32_disp(e, RA_HOST[i], REG_CPU,
                              ar_offset(wb4, ra->greg[i]));
        }
    }
}

static void ra_flush(emit_t *e, regalloc_t *ra, int wb4) {
    ra_flush_mask(e, ra, wb4, ra->dirty);
    /* NOTE: do NOT clear ra->dirty here. Multiple block exits (both sides of a
     * branch) need to emit stores independently. Dirty bits reset at block start. */
}

/* (ra_preload removed — regs are loaded lazily on first use) */

/* Emit: load a CPU field (32-bit) into x86 reg */
static void emit_load_cpu32(emit_t *e, int dst, int32_t offset) {
    emit_load32_disp(e, dst, REG_CPU, offset);
}

/* Emit: store x86 reg (32-bit) into a CPU field */
static void emit_store_cpu32(emit_t *e, int src, int32_t offset) {
    emit_store32_disp(e, src, REG_CPU, offset);
}

/* Emit: store immediate (32-bit) into a CPU field */
static void emit_store_cpu32_imm(emit_t *e, int32_t offset, uint32_t imm) {
    emit_store32_disp_imm(e, REG_CPU, offset, imm);
}

/* Invalidate the cached native-chain horizon. ARM64 carries the hot copy in
 * X28, while C event producers update the shared CPU field. */
static void emit_native_chain_barrier(emit_t *e) {
    emit_store_cpu32_imm(e, (int32_t)CPU_OFF_JIT_CHAIN_LIMIT, 0u);
#ifdef JIT_ARCH_ARM64
    emit_mov_reg_imm32(e, REG_CHAIN_LIMIT, 0u);
#endif
}

/* A PS write only needs interrupt polling when an enabled source is
 * pending. With none, the interpreter consumes the hint as a no-op at this
 * instruction; do the same without leaving the native chain. When there is
 * one, the per-instruction checkpoint exits before any following guest work,
 * even if PS still masks it. */
static void emit_ps_irq_check(emit_t *e) {
    emit_load_cpu32(e, RAX, (int32_t)CPU_OFF_INTERRUPT);
    emit_load_cpu32(e, RBX, (int32_t)CPU_OFF_INTENABLE);
    emit_test_reg32(e, RAX, RBX);
    int no_pending_irq = emit_jcc_rel32(e, CC_E);
    emit_mov_reg_imm32(e, RAX, 1);
    emit_store8_disp(e, RAX, REG_CPU, (int32_t)CPU_OFF_IRQ_CHECK);
    emit_native_chain_barrier(e);
    emit_patch_rel32(e, no_pending_irq);
}

/* Emit memory read32 inlined fast path:
 * page = mem->page_table[(addr >> 12)]
 * if (page) result = *(uint32_t*)(page + (addr & 0xFFF))
 * else call mem_read32_slow
 *
 * addr_reg: register containing guest address (preserved)
 * dst_reg: register to receive loaded value
 * Uses RAX, RCX, RDX as scratch
 */
/* Shared per-arch fragments for the mem fast paths:
 *  - emit_pt_load:       dst64 = mem->page_table[idx32]  (idx32 preserved)
 *  - emit_pt_null_jz:    branch-to-slow-path site if dst64 == NULL
 *  - emit_guest_ld/st:   access [page_ptr(RAX) + offset(RDX)] at guest width
 *  - emit_call_slow_*:   call the C slow-path helper with ABI-correct args
 * On ARM64 the allocated guest regs live in callee-saved X19-X24, so no
 * register saving is needed around the C call (SP stays 16-aligned). */
#ifdef JIT_ARCH_ARM64
static void emit_pt_load(emit_t *e, int idx32) {
    emit_load64_index(e, RAX, REG_MEM, idx32, MEM_OFF_PAGE_TABLE);
}
/* Stores use the store table: NULL on pages holding translated code. */
static void emit_pt_load_store(emit_t *e, int idx32) {
    emit_load64_index(e, RAX, REG_MEM, idx32,
                      (int32_t)MEM_OFF_WRITE_PAGE_TABLE);
}
static int emit_pt_null_jz(emit_t *e) {
    emit_test_reg64(e, RAX, RAX);
    return emit_jcc_rel32(e, CC_E);
}
/* Same shape, but arg0 is the CPU rather than the memory: helpers that need
 * other architectural state (S32C1I wants SCOMPARE1) take it from there
 * instead of being handed a fourth argument, which would need a second
 * staging scratch on this side. */
static void emit_call_cpu3(emit_t *e, void *fn, int addr_reg, int val_reg) {
    emit_mov_reg32_reg32(e, ARM64_SCRATCH, val_reg);            /* W9 = val  */
    if (addr_reg != RCX) emit_mov_reg32_reg32(e, RCX, addr_reg); /* W1 = addr */
    emit_mov_reg32_reg32(e, RDX, ARM64_SCRATCH);                /* W2 = val  */
    emit_mov_reg_reg(e, RAX, REG_CPU);                          /* X0 = cpu  */
    emit_mov_reg_imm64(e, ARM64_SCRATCH, (uint64_t)(uintptr_t)fn);
    emit_call_reg(e, ARM64_SCRATCH);
    emit_load32_disp(e, REG_CHAIN_LIMIT, REG_CPU,
                     (int32_t)CPU_OFF_JIT_CHAIN_LIMIT);
}
#else
static void emit_pt_load(emit_t *e, int idx32) {
    /* rax = [r14 + idx*8 + MEM_OFF_PAGE_TABLE] */
    emit8(e, rex(1, 0, 0, (R14 >> 3) & 1));  /* REX.W + B for r14 */
    emit8(e, 0x8B);  /* MOV r64, [...]  */
    emit8(e, modrm(2, RAX, 4));  /* mod=10, reg=rax, rm=SIB */
    emit8(e, sib(3, idx32, R14 & 7));  /* scale=8, index=idx, base=r14 */
    emit32(e, (uint32_t)MEM_OFF_PAGE_TABLE);
}
/* Stores use the store table: NULL on pages holding translated code. */
static void emit_pt_load_store(emit_t *e, int idx32) {
    emit8(e, rex(1, 0, 0, (R14 >> 3) & 1));
    emit8(e, 0x8B);
    emit8(e, modrm(2, RAX, 4));
    emit8(e, sib(3, idx32, R14 & 7));
    emit32(e, (uint32_t)MEM_OFF_WRITE_PAGE_TABLE);
}
static int emit_pt_null_jz(emit_t *e) {
    /* test rax, rax */
    emit8(e, rex(1, 0, 0, 0));
    emit8(e, 0x85);
    emit8(e, modrm(3, RAX, RAX));
    return emit_jcc_rel32(e, CC_E);
}
/* Same shape, but arg0 is the CPU rather than the memory: helpers that need
 * other architectural state (S32C1I wants SCOMPARE1) take it from there
 * instead of being handed a fourth argument. */
static void emit_call_cpu3(emit_t *e, void *fn, int addr_reg, int val_reg) {
    emit_push(e, R8); emit_push(e, R9); emit_push(e, R10); emit_push(e, R11);
    emit_mov_reg_reg(e, RDI, REG_CPU);
    emit_mov_reg32_reg32(e, RSI, addr_reg);
    emit_mov_reg32_reg32(e, RDX, val_reg);
    emit_mov_reg_imm64(e, RAX, (uint64_t)(uintptr_t)fn);
    emit_call_reg(e, RAX);
    emit_pop(e, R11); emit_pop(e, R10); emit_pop(e, R9); emit_pop(e, R8);
}
#endif

/* S32C1I, the Xtensa compare-and-swap. Every FreeRTOS critical section and
 * every spinlock is built on it, and the scanner used to classify it as
 * uncompilable -- which truncated the block at the CAS and left the hottest
 * code in production firmware permanently interpreted (18.9% of Marauder's
 * instructions sat in one five-instruction spin loop).
 *
 * Kept as a C call rather than inlined: it is a load, a compare and a
 * conditional store, and going through mem_write32() also keeps the verifier's
 * write journal able to see the store, which the inline page-table path
 * cannot. */
typedef struct {
    uint64_t old;
    uint64_t handoff;
} jit_s32c1i_result_t;

/* A two-word integer aggregate is returned in X0/X1 by AAPCS64 and in
 * RAX/RDX by the SysV x86-64 ABI. Keep the handoff result out of the CPU
 * object's hot state-to-branch dependency without making either emitter
 * understand a C structure layout. */
#ifdef JIT_ARCH_ARM64
#define JIT_HELPER_RESULT1 RCX
#else
#define JIT_HELPER_RESULT1 RDX
#endif

static void jit_publish_guest_time(xtensa_cpu_t *cpu);

static jit_s32c1i_result_t jit_s32c1i_helper(xtensa_cpu_t *cpu,
                                              uint32_t addr,
                                              uint32_t val) {
    jit_publish_guest_time(cpu);
    uint32_t old = mem_read32(cpu->mem, addr);
    bool handoff = false;
    if (old == cpu->scompare1)
        mem_write32(cpu->mem, addr, val);
    else if (__builtin_expect(xtensa_s32c1i_needs_handoff(cpu, old), 0)) {
        cpu->core_handoff = true;
        handoff = true;
    }
    return (jit_s32c1i_result_t){ old, handoff };
}

/* RETW underflow is an architectural control-flow transition, not an
 * untranslatable instruction. Let the CPU model decide whether this state
 * vectors through the guest's handler; legacy synthetic fills remain an
 * exact interpreter fallback. */
static uint32_t jit_retw_underflow_helper(xtensa_cpu_t *cpu,
                                          uint32_t fault_pc,
                                          uint32_t unused) {
    (void)unused;
    return xtensa_try_retw_underflow_exception(cpu, fault_pc) ? 1u : 0u;
}

static uint32_t jit_entry_overflow_helper(xtensa_cpu_t *cpu,
                                          uint32_t fault_pc,
                                          uint32_t unused) {
    (void)unused;
    return xtensa_try_entry_overflow_exception(cpu, fault_pc) ? 1u : 0u;
}

/* Integer divide. QUOU alone accounts for 1,042 of the 1,639 instructions the
 * scanner could not compile on a Marauder run -- the single largest reason
 * blocks get truncated after the LOOP family.
 *
 * Through a C helper rather than an inline `div`: x86 divide is hard-wired to
 * EDX:EAX, which collides with the scratch set the surrounding emitter uses,
 * and it *faults* on the two cases Xtensa defines (divide by zero, and
 * INT_MIN / -1). The call costs perhaps twenty cycles against a divide's
 * twenty-odd; truncating the block costs the rest of the block. The zero
 * divisor never reaches here -- the emitter guards it and side-exits so the
 * interpreter re-executes the instruction and raises the exception. */
static uint32_t jit_quou_helper(xtensa_cpu_t *cpu, uint32_t n, uint32_t d) {
    (void)cpu; return n / d;
}
static uint32_t jit_remu_helper(xtensa_cpu_t *cpu, uint32_t n, uint32_t d) {
    (void)cpu; return n % d;
}
static uint32_t jit_quos_helper(xtensa_cpu_t *cpu, uint32_t n, uint32_t d) {
    (void)cpu;
    int32_t sn = (int32_t)n, sd = (int32_t)d;
    if (sn == (int32_t)0x80000000 && sd == -1) return 0x80000000u;
    return (uint32_t)(sn / sd);
}
static uint32_t jit_rems_helper(xtensa_cpu_t *cpu, uint32_t n, uint32_t d) {
    (void)cpu;
    int32_t sn = (int32_t)n, sd = (int32_t)d;
    if (sn == (int32_t)0x80000000 && sd == -1) return 0;
    return (uint32_t)(sn % sd);
}

/* Normalized shift amounts. These instructions are uncommon as individual
 * operations but compiler-built allocators use them to classify size bins;
 * refusing one truncates the much larger surrounding block. Keep the exact
 * Xtensa zero cases separate: NSAU(0) is 32, while NSA(0) and NSA(-1) are 31. */
static uint32_t jit_nsa_helper(xtensa_cpu_t *cpu, uint32_t value,
                               uint32_t unused) {
    (void)cpu;
    (void)unused;
    if ((int32_t)value < 0) value = ~value;
    return value ? (uint32_t)__builtin_clz(value) - 1u : 31u;
}

static uint32_t jit_nsau_helper(xtensa_cpu_t *cpu, uint32_t value,
                                uint32_t unused) {
    (void)cpu;
    (void)unused;
    return value ? (uint32_t)__builtin_clz(value) : 32u;
}

/* Publish the portion of a native chain which precedes a slow memory access.
 * RAM hits stay entirely native, but an MMIO callback can observe the shared
 * guest clock and schedule device work from it.  Leaving cycle_count at the
 * chain-entry value made the same device access occur hundreds of guest
 * instructions early whenever blocks were linked together. */
static void jit_publish_guest_time(xtensa_cpu_t *cpu) {
    uint32_t prefix = cpu->jit_time_prefix;
    uint32_t accounted = cpu->jit_time_accounted;
    if (prefix <= accounted) return;
    uint32_t delta = prefix - accounted;
    cpu->ccount += delta;
    cpu->cycle_count += delta;
    cpu->jit_time_accounted = prefix;
}

static uint32_t jit_mem_read32_slow(xtensa_cpu_t *cpu, uint32_t addr,
                                    uint32_t unused) {
    (void)unused;
    jit_publish_guest_time(cpu);
    return mem_read32_slow(cpu->mem, addr);
}

static uint32_t jit_mem_read16_slow(xtensa_cpu_t *cpu, uint32_t addr,
                                    uint32_t unused) {
    (void)unused;
    jit_publish_guest_time(cpu);
    return mem_read16_slow(cpu->mem, addr);
}

static uint32_t jit_mem_read8_slow(xtensa_cpu_t *cpu, uint32_t addr,
                                   uint32_t unused) {
    (void)unused;
    jit_publish_guest_time(cpu);
    return mem_read8_slow(cpu->mem, addr);
}

#define JIT_WRITE_WRAPPER(name, target)                                      \
    static uint32_t name(xtensa_cpu_t *cpu, uint32_t addr, uint32_t value) { \
        jit_publish_guest_time(cpu);                                         \
        target(cpu->mem, addr, value);                                       \
        return 0u;                                                           \
    }

JIT_WRITE_WRAPPER(jit_mem_write32_slow, mem_write32_slow)
JIT_WRITE_WRAPPER(jit_mem_write16_slow, mem_write16_slow)
JIT_WRITE_WRAPPER(jit_mem_write8_slow, mem_write8_slow)
JIT_WRITE_WRAPPER(jit_mem_write32_journaled, mem_write32_journaled)
JIT_WRITE_WRAPPER(jit_mem_write16_journaled, mem_write16_journaled)
JIT_WRITE_WRAPPER(jit_mem_write8_journaled, mem_write8_journaled)

#undef JIT_WRITE_WRAPPER

/* Store the absolute number of guest instructions preceding the current
 * instruction.  REG_ACC spans chained blocks and native loop iterations;
 * insn_idx covers the prefix inside this block. */
static void emit_jit_time_prefix(emit_t *e, int insn_idx) {
#ifdef JIT_ARCH_ARM64
    emit_mov_reg32_reg32(e, RAX, REG_ACC);
#else
    emit_load_cpu32(e, RAX, (int32_t)CPU_OFF_JIT_ACC);
#endif
    emit_add_reg32_imm32(e, RAX, insn_idx);
    emit_store_cpu32(e, RAX, (int32_t)CPU_OFF_JIT_TIME_PREFIX);
}

static void emit_mem_read32(emit_t *e, int addr_reg, int dst_reg,
                            int insn_idx) {
    /* ecx = addr >> 12 */
    emit_mov_reg32_reg32(e, RCX, addr_reg);
    emit_shr_reg32_imm(e, RCX, 12);

    /* rax = mem->page_table[ecx] */
    emit_pt_load(e, RCX);

    int slow_patch = emit_pt_null_jz(e);

    /* Fast path: edx = addr & 0xFFF */
    emit_mov_reg32_reg32(e, RDX, addr_reg);
    emit_and_reg32_imm32(e, RDX, 0xFFF);

    /* dst = [rax + rdx] (32-bit load) */
#ifdef JIT_ARCH_ARM64
    emit_load32_rof(e, dst_reg, RAX, RDX);
#else
    emit_rex(e, 0, dst_reg, RAX);
    emit8(e, 0x8B);
    emit8(e, modrm(0, dst_reg, 4));  /* SIB follows */
    emit8(e, sib(0, RDX, RAX));      /* scale=1, index=rdx, base=rax */
#endif

    int done_patch = emit_jmp_rel32(e);

    /* Slow path: call mem_read32_slow(mem, addr) */
    emit_patch_rel32(e, slow_patch);
    emit_jit_time_prefix(e, insn_idx);
    emit_call_cpu3(e, (void *)(uintptr_t)jit_mem_read32_slow,
                   addr_reg, RBX);
    /* Result is in W0/eax, move to dst if needed */
    if (dst_reg != RAX) {
        emit_mov_reg32_reg32(e, dst_reg, RAX);
    }

    emit_patch_rel32(e, done_patch);
}

/* Emit memory write32 inlined fast path.
 * addr_reg: register containing guest address
 * val_reg: register containing value to store
 * Uses RAX, RCX, RDX as scratch. addr_reg and val_reg must not be RAX/RCX/RDX.
 */
static void emit_mem_write32(emit_t *e, int addr_reg, int val_reg,
                             jit_state_t *jit, int insn_idx) {
    /* Verification needs the journal to see this store, and the inline
     * page-table path bypasses it. Give up the fast path for the
     * duration -- a verification run has already given up speed. */
    if (jit && jit->verify) {
        emit_jit_time_prefix(e, insn_idx);
        emit_call_cpu3(e, (void *)(uintptr_t)jit_mem_write32_journaled,
                       addr_reg, val_reg);
        return;
    }
    /* ecx = addr >> 12 */
    emit_mov_reg32_reg32(e, RCX, addr_reg);
    emit_shr_reg32_imm(e, RCX, 12);

    /* rax = mem->write_page_table[ecx] */
    emit_pt_load_store(e, RCX);

    int slow_patch = emit_pt_null_jz(e);

    /* Fast path: edx = addr & 0xFFF */
    emit_mov_reg32_reg32(e, RDX, addr_reg);
    emit_and_reg32_imm32(e, RDX, 0xFFF);

    /* [rax + rdx] = val_reg (32-bit store) */
#ifdef JIT_ARCH_ARM64
    emit_store32_rof(e, val_reg, RAX, RDX);
#else
    emit_rex(e, 0, val_reg, RAX);
    emit8(e, 0x89);
    emit8(e, modrm(0, val_reg, 4));
    emit8(e, sib(0, RDX, RAX));
#endif

    int done_patch = emit_jmp_rel32(e);

    /* Slow path: call mem_write32_slow(mem, addr, val) */
    emit_patch_rel32(e, slow_patch);
    emit_jit_time_prefix(e, insn_idx);
    emit_call_cpu3(e, (void *)(uintptr_t)jit_mem_write32_slow,
                   addr_reg, val_reg);

    emit_patch_rel32(e, done_patch);
}

/* Emit memory read8u inlined fast path */
static void emit_mem_read8u(emit_t *e, int addr_reg, int dst_reg,
                            int insn_idx) {
    emit_mov_reg32_reg32(e, RCX, addr_reg);
    emit_shr_reg32_imm(e, RCX, 12);
    emit_pt_load(e, RCX);
    int slow_patch = emit_pt_null_jz(e);
    emit_mov_reg32_reg32(e, RDX, addr_reg);
    emit_and_reg32_imm32(e, RDX, 0xFFF);
    /* movzx dst32, byte [rax + rdx] */
#ifdef JIT_ARCH_ARM64
    emit_load8u_rof(e, dst_reg, RAX, RDX);
#else
    emit_rex(e, 0, dst_reg, RAX);
    emit8(e, 0x0F); emit8(e, 0xB6);
    emit8(e, modrm(0, dst_reg, 4));
    emit8(e, sib(0, RDX, RAX));
#endif
    int done_patch = emit_jmp_rel32(e);
    emit_patch_rel32(e, slow_patch);
    emit_jit_time_prefix(e, insn_idx);
    emit_call_cpu3(e, (void *)(uintptr_t)jit_mem_read8_slow,
                   addr_reg, RBX);
    if (dst_reg != RAX) emit_mov_reg32_reg32(e, dst_reg, RAX);
    emit_patch_rel32(e, done_patch);
}

/* Emit memory read16u inlined fast path */
static void emit_mem_read16u(emit_t *e, int addr_reg, int dst_reg,
                             int insn_idx) {
    emit_mov_reg32_reg32(e, RCX, addr_reg);
    emit_shr_reg32_imm(e, RCX, 12);
    emit_pt_load(e, RCX);
    int slow_patch = emit_pt_null_jz(e);
    emit_mov_reg32_reg32(e, RDX, addr_reg);
    emit_and_reg32_imm32(e, RDX, 0xFFF);
    /* movzx dst32, word [rax + rdx] */
#ifdef JIT_ARCH_ARM64
    emit_load16u_rof(e, dst_reg, RAX, RDX);
#else
    emit_rex(e, 0, dst_reg, RAX);
    emit8(e, 0x0F); emit8(e, 0xB7);
    emit8(e, modrm(0, dst_reg, 4));
    emit8(e, sib(0, RDX, RAX));
#endif
    int done_patch = emit_jmp_rel32(e);
    emit_patch_rel32(e, slow_patch);
    emit_jit_time_prefix(e, insn_idx);
    emit_call_cpu3(e, (void *)(uintptr_t)jit_mem_read16_slow,
                   addr_reg, RBX);
    if (dst_reg != RAX) emit_mov_reg32_reg32(e, dst_reg, RAX);
    emit_patch_rel32(e, done_patch);
}

/* Emit memory read16s (signed) */
static void emit_mem_read16s(emit_t *e, int addr_reg, int dst_reg,
                             int insn_idx) {
    emit_mov_reg32_reg32(e, RCX, addr_reg);
    emit_shr_reg32_imm(e, RCX, 12);
    emit_pt_load(e, RCX);
    int slow_patch = emit_pt_null_jz(e);
    emit_mov_reg32_reg32(e, RDX, addr_reg);
    emit_and_reg32_imm32(e, RDX, 0xFFF);
    /* movsx dst32, word [rax + rdx] */
#ifdef JIT_ARCH_ARM64
    emit_load16s_rof(e, dst_reg, RAX, RDX);
#else
    emit_rex(e, 0, dst_reg, RAX);
    emit8(e, 0x0F); emit8(e, 0xBF);
    emit8(e, modrm(0, dst_reg, 4));
    emit8(e, sib(0, RDX, RAX));
#endif
    int done_patch = emit_jmp_rel32(e);
    emit_patch_rel32(e, slow_patch);
    emit_jit_time_prefix(e, insn_idx);
    emit_call_cpu3(e, (void *)(uintptr_t)jit_mem_read16_slow,
                   addr_reg, RBX);
    /* Sign extend from 16 bits */
    emit_movsx_reg32_reg16(e, dst_reg != RAX ? dst_reg : RAX, RAX);
    emit_patch_rel32(e, done_patch);
}

/* Emit memory write8 */
static void emit_mem_write8(emit_t *e, int addr_reg, int val_reg,
                            jit_state_t *jit, int insn_idx) {
    /* Verification needs the journal to see this store, and the inline
     * page-table path bypasses it. Give up the fast path for the
     * duration -- a verification run has already given up speed. */
    if (jit && jit->verify) {
        emit_jit_time_prefix(e, insn_idx);
        emit_call_cpu3(e, (void *)(uintptr_t)jit_mem_write8_journaled,
                       addr_reg, val_reg);
        return;
    }
    emit_mov_reg32_reg32(e, RCX, addr_reg);
    emit_shr_reg32_imm(e, RCX, 12);
    emit_pt_load_store(e, RCX);
    int slow_patch = emit_pt_null_jz(e);
    emit_mov_reg32_reg32(e, RDX, addr_reg);
    emit_and_reg32_imm32(e, RDX, 0xFFF);
    /* mov byte [rax + rdx], val_reg_low8 */
#ifdef JIT_ARCH_ARM64
    emit_store8_rof(e, val_reg, RAX, RDX);
#else
    /* val_reg is RBP here, so the REX prefix is mandatory: without it the
     * reg field names CH rather than BPL, and CH currently holds bits 8-15
     * of the page index -- the store lands, with the wrong byte. */
    emit_rex8(e, val_reg, RAX);
    emit8(e, 0x88);
    emit8(e, modrm(0, val_reg, 4));
    emit8(e, sib(0, RDX, RAX));
#endif
    int done_patch = emit_jmp_rel32(e);
    emit_patch_rel32(e, slow_patch);
    emit_jit_time_prefix(e, insn_idx);
    emit_call_cpu3(e, (void *)(uintptr_t)jit_mem_write8_slow,
                   addr_reg, val_reg);
    emit_patch_rel32(e, done_patch);
}

/* Emit memory write16 */
static void emit_mem_write16(emit_t *e, int addr_reg, int val_reg,
                             jit_state_t *jit, int insn_idx) {
    /* Verification needs the journal to see this store, and the inline
     * page-table path bypasses it. Give up the fast path for the
     * duration -- a verification run has already given up speed. */
    if (jit && jit->verify) {
        emit_jit_time_prefix(e, insn_idx);
        emit_call_cpu3(e, (void *)(uintptr_t)jit_mem_write16_journaled,
                       addr_reg, val_reg);
        return;
    }
    emit_mov_reg32_reg32(e, RCX, addr_reg);
    emit_shr_reg32_imm(e, RCX, 12);
    emit_pt_load_store(e, RCX);
    int slow_patch = emit_pt_null_jz(e);
    emit_mov_reg32_reg32(e, RDX, addr_reg);
    emit_and_reg32_imm32(e, RDX, 0xFFF);
    /* mov word [rax + rdx], val_reg_low16 */
#ifdef JIT_ARCH_ARM64
    emit_store16_rof(e, val_reg, RAX, RDX);
#else
    emit8(e, 0x66);
    emit_rex(e, 0, val_reg, RAX);
    emit8(e, 0x89);
    emit8(e, modrm(0, val_reg, 4));
    emit8(e, sib(0, RDX, RAX));
#endif
    int done_patch = emit_jmp_rel32(e);
    emit_patch_rel32(e, slow_patch);
    emit_jit_time_prefix(e, insn_idx);
    emit_call_cpu3(e, (void *)(uintptr_t)jit_mem_write16_slow,
                   addr_reg, val_reg);
    emit_patch_rel32(e, done_patch);
}


/* ===== Per-instruction compilation ===== */

/* Forward declarations for helpers used in instruction compilation */
static void emit_block_exit_ra(emit_t *e, regalloc_t *ra, int wb4,
                               uint32_t exit_pc, int insn_count,
                               jit_state_t *jit, bool loop_end_exit,
                               bool accelerator_fallthrough);
static void emit_jmp_to_epilogue(emit_t *e, jit_state_t *jit);
static void emit_dynamic_chain_or_epilogue(emit_t *e, jit_state_t *jit);
static void emit_dynamic_block_exit_ra(emit_t *e, regalloc_t *ra, int wb4,
                                       int pc_reg, int insn_count,
                                       jit_state_t *jit, bool allow_chain);
static void jit_chain_record(jit_state_t *jit, uint32_t target_pc,
                             uint32_t target_wb, uint8_t *jmp_site);

/* jit_dynamic_chain_lookup(jit, cpu, windowbase, pc) argument registers used
 * by indirect CALLX and RETW transfers.
 * RDX maps to X2 on AArch64 and is SysV arg3 on x86-64; the fourth argument
 * is X3/RCX respectively. Keeping dynamic targets in these registers avoids
 * an ABI shuffle at every indirect control transfer. */
#define JIT_DYNAMIC_WB_REG RDX
#ifdef JIT_ARCH_ARM64
#define JIT_DYNAMIC_PC_REG RBX
#else
#define JIT_DYNAMIC_PC_REG RCX
#endif

/* Emit a balanced runtime selector for a control transfer whose destination
 * PC is static but whose WINDOWBASE is architectural data. Each leaf is a
 * normal patchable chain site keyed by the exact destination window, so the
 * compiled successor can keep its constant physical-AR mapping. The value is
 * already masked to 0..15 by the caller; four unsigned comparisons select any
 * of the sixteen leaves. */
static void emit_windowbase_chain_tree(emit_t *e, jit_state_t *jit,
                                       uint32_t target_pc, int wb_reg,
                                       uint32_t first, uint32_t end) {
    if (end - first == 1u) {
        uint8_t *chain_site = e->ptr;
        emit_jmp_to_epilogue(e, jit);
        jit_chain_record(jit, target_pc, first, chain_site);
        return;
    }

    uint32_t middle = first + (end - first) / 2u;
    emit_cmp_reg32_imm32(e, wb_reg, (int32_t)middle);
    int lower_half = emit_jcc_rel32(e, CC_B);
    emit_windowbase_chain_tree(e, jit, target_pc, wb_reg, middle, end);
    emit_patch_rel32(e, lower_half);
    emit_windowbase_chain_tree(e, jit, target_pc, wb_reg, first, middle);
}

/* Side exit: a conditional branch in the middle of a trace. The taken
 * path jumps to a stub emitted after the block body; the fall-through
 * path keeps compiling. ar[] is flushed inline BEFORE the jcc so the
 * stub needs no flush (see jit_add_side_exit). */
typedef struct {
    int      patch_site;  /* emit-buffer offset of the jcc B instruction */
    uint32_t target_pc;   /* guest PC the taken path exits to */
    int      insn_count;  /* guest insns executed including the branch */
    uint32_t target_wb;   /* windowbase for the chain slot */
} side_exit_t;

/* A memory helper or special-register write can request interrupt polling in
 * the middle of an otherwise straight-line native block.  The interpreter
 * polls immediately after the instruction that caused the request, so the
 * JIT records the architectural prefix here and returns to the dispatcher at
 * that same boundary.  The dirty mask is the prefix mask, not the final block
 * mask: registers first written by a later instruction must not be published
 * on an earlier exit. */
typedef struct {
    int      patch_site;
    uint32_t next_pc;
    int      insn_count;
    uint8_t  dirty;
} irq_exit_t;

static void jit_add_irq_checkpoint(emit_t *e, const regalloc_t *ra,
                                   uint32_t next_pc, int insn_count,
                                   irq_exit_t *ix, int *ix_count) {
    emit_load8u_disp(e, RAX, REG_CPU, (int32_t)CPU_OFF_IRQ_CHECK);
    emit_test_reg32(e, RAX, RAX);
    ix[*ix_count].patch_site = emit_jcc_rel32(e, CC_NE);
    ix[*ix_count].next_pc = next_pc;
    ix[*ix_count].insn_count = insn_count;
    ix[*ix_count].dirty = ra->dirty;
    (*ix_count)++;
}

/* Record a conditional branch's taken path as a deferred side exit.
 * Emits: flush dirty regs (ar[] correct at branch point), then the
 * conditional jump to the not-yet-emitted stub. Fall-through continues. */
static void jit_add_side_exit(emit_t *e, regalloc_t *ra, int wb4, int cc,
                              uint32_t target_pc, int insn_count,
                              side_exit_t *sx, int *sx_count, jit_state_t *jit) {
    (void)jit;
    if (!ra->defer_flush) ra_flush(e, ra, wb4);
    int patch = emit_jcc_rel32(e, (uint8_t)cc);
    sx[*sx_count].patch_site = patch;
    sx[*sx_count].target_pc  = target_pc;
    sx[*sx_count].insn_count = insn_count;
    sx[*sx_count].target_wb  = (uint32_t)(wb4 / 4);
    (*sx_count)++;
}

/* Compile a single instruction. Returns 1 on success, 0 if we should abort the block.
 * Conditional branches record deferred side exits in sx[] (fall-through
 * keeps compiling); terminators emit a full exit and end the block. */
static int jit_compile_insn(emit_t *e, xtensa_cpu_t *cpu, int wb4, uint32_t insn,
                            int ilen, uint32_t pc, uint32_t next_pc, int insn_idx,
                            regalloc_t *ra, jit_state_t *jit,
                            side_exit_t *sx, int *sx_count) {
    if (ilen == 2) {
        /* Narrow instructions */
        int op0 = insn & 0xF;
        int t = (insn >> 4) & 0xF;
        int s = (insn >> 8) & 0xF;
        int r = (insn >> 12) & 0xF;

        switch (op0) {
        case 0x8: { /* L32I.N: at = mem32[as + r*4] */
            int areg = ra_addr_reg(e, ra, wb4, s, r << 2);
            emit_mem_read32(e, areg, RBX, insn_idx);
            ra_store_ar(e, ra,RBX, wb4, t);
            return 1;
        }
        case 0x9: { /* S32I.N: mem32[as + r*4] = at */
            int areg = ra_addr_reg(e, ra, wb4, s, r << 2);
            ra_load_ar(e, ra,RBP, wb4, t);
            emit_mem_write32(e, areg, RBP, jit, insn_idx);
            return 1;
        }
        case 0xA: { /* ADD.N: ar = as + at */
            /* Commutative, so either operand may be the in-place one. */
            int d = ra_inplace(e, ra, wb4, r, s);
            int other = t;
            if (d < 0) { d = ra_inplace(e, ra, wb4, r, t); other = s; }
            if (d >= 0) {
                ra_load_ar(e, ra,RBX, wb4, other);
                emit_add_reg32(e, d, RBX);
                return 1;
            }
            ra_load_ar(e, ra,RAX, wb4, s);
            ra_load_ar(e, ra,RBX, wb4, t);
            emit_add_reg32(e, RAX, RBX);
            ra_store_ar(e, ra,RAX, wb4, r);
            return 1;
        }
        case 0xB: { /* ADDI.N: ar = as + (t==0 ? -1 : t) */
            int32_t imm = (t == 0) ? -1 : t;
            int d = ra_inplace(e, ra, wb4, r, s);
            if (d >= 0) { emit_add_reg32_imm32(e, d, imm); return 1; }
            ra_load_ar(e, ra,RAX, wb4, s);
            emit_add_reg32_imm32(e, RAX, imm);
            ra_store_ar(e, ra,RAX, wb4, r);
            return 1;
        }
        case 0xC: { /* ST2: MOVI.N / BEQZ.N / BNEZ.N */
            int t_hi = t >> 2;
            if (t_hi < 2) {
                /* MOVI.N */
                int imm7 = ((t & 7) << 4) | r;
                int32_t val = (imm7 >= 96) ? (imm7 - 128) : imm7;
                emit_mov_reg_imm32(e, RAX, (uint32_t)val);
                ra_store_ar(e, ra,RAX, wb4, s);
                return 1;
            }
            /* BEQZ.N / BNEZ.N — conditional, side-exit */
            int imm6 = ((t & 3) << 4) | r;
            uint32_t target = next_pc + (uint32_t)imm6 + 2; /* +2 per ISA */
            ra_load_ar(e, ra,RAX, wb4, s);
            emit_test_reg32(e, RAX, RAX);
            /* BEQZ.N: taken if as == 0; BNEZ.N: taken if as != 0 */
            jit_add_side_exit(e, ra, wb4, t_hi == 2 ? CC_E : CC_NE,
                              target, insn_idx + 1, sx, sx_count, jit);
            return 1;
        }
        case 0xD: { /* ST3 */
            if (r == 0) {
                /* MOV.N: at = as */
                ra_load_ar(e, ra,RAX, wb4, s);
                ra_store_ar(e, ra,RAX, wb4, t);
                return 1;
            }
            if (r == 15) {
                if (t == 0) {
                    /* RET.N: pc = a0 */
                    ra_load_ar(e, ra,RAX, wb4, 0);
                    emit_store_cpu32(e, RAX, (int32_t)CPU_OFF_PC);
                    /* Set _pc_written = true */
                    emit_store32_disp_imm(e, REG_CPU, (int32_t)CPU_OFF_PC_WRITTEN, 1);
                    emit_block_exit_ra(e, ra, wb4, 0 /* will use cpu->pc */,
                                       insn_idx + 1, jit, false, false);
                    return 1;
                }
                if (t == 1) {
                    /* RETW.N — same as RETW but ilen=2 */
                    goto compile_retw;
                }
                if (t == 3) {
                    /* NOP.N */
                    return 1;
                }
            }
            return 0;
        }
        default: return 0;
        }
    }

    /* 24-bit instructions */
    int op0 = XT_OP0(insn);
    int t = XT_T(insn);
    int s = XT_S(insn);
    int r = XT_R(insn);
    int op1 = XT_OP1(insn);
    int op2 = XT_OP2(insn);
    int imm8 = XT_IMM8(insn);

    switch (op0) {
    case 0: { /* QRST */
        switch (op1) {
        case 0: { /* RST0 */
            switch (op2) {
            case 0: { /* ST0 specials */
                if (r == 2)
                    return xtensa_sync_encoding_valid(insn); /* functional no-op */
                if (r == 1) { /* MOVSP */
                    /* In architectural window mode MOVSP is a plain register
                     * move unless WOE is active outside an exception and all
                     * three possible caller windows have been spilled. That
                     * last case must raise AllocaCause at this exact opcode,
                     * so leave it to the interpreter. Legacy window mode has
                     * additional synthetic spill/copy bookkeeping and takes
                     * the same precise fallback. */
                    emit_load_cpu32(e, RAX,
                                    (int32_t)CPU_OFF_REAL_WINDOW_VECTORS);
                    emit_and_reg32_imm32(e, RAX, 0xFF);
                    emit_test_reg32(e, RAX, RAX);
                    int legacy_fallback = emit_jcc_rel32(e, CC_E);

                    emit_load_cpu32(e, RAX, (int32_t)CPU_OFF_PS);
                    emit_and_reg32_imm32(e, RAX,
                                         (1u << 18) | (1u << 4));
                    emit_cmp_reg32_imm32(e, RAX, 1u << 18);
                    int no_alloca_check = emit_jcc_rel32(e, CC_NE);

                    uint32_t wb = (uint32_t)wb4 >> 2;
                    uint32_t callers =
                        (1u << ((wb - 1u) & 15u)) |
                        (1u << ((wb - 2u) & 15u)) |
                        (1u << ((wb - 3u) & 15u));
                    emit_load_cpu32(e, RAX,
                                    (int32_t)CPU_OFF_WINDOWSTART);
                    emit_test_reg32_imm32(e, RAX, callers);
                    int caller_live = emit_jcc_rel32(e, CC_NE);

                    /* Execute a preceding native prefix, if any, then let
                     * xtensa_step_impl() retry MOVSP itself. Do not mark a PC
                     * write: returning to this opcode is an implementation
                     * split, not guest control flow. */
                    emit_patch_rel32(e, legacy_fallback);
                    ra_flush(e, ra, wb4);
                    emit_store_cpu32_imm(e, (int32_t)CPU_OFF_PC, pc);
                    emit_acc_add(e, insn_idx);
                    emit_jmp_to_epilogue(e, jit);

                    emit_patch_rel32(e, no_alloca_check);
                    emit_patch_rel32(e, caller_live);
                    ra_load_ar(e, ra, RAX, wb4, s);
                    ra_store_ar(e, ra, RAX, wb4, t);
                    return 1;
                }
                if (r == 6) {
                    /* RSIL: at = PS; PS.INTLEVEL = s */
                    emit_load_cpu32(e, RAX, (int32_t)CPU_OFF_PS);
                    ra_store_ar(e, ra,RAX, wb4, t);
                    /* PS = (PS & ~0xF) | (s & 0xF) */
                    emit_and_reg32_imm32(e, RAX, ~0xF);
                    emit_add_reg32_imm32(e, RAX, s & 0xF);
                    emit_store_cpu32(e, RAX, (int32_t)CPU_OFF_PS);
                    emit_ps_irq_check(e);
                    return 1;
                }
                /* RFWO/RFWU complete an architectural register-window
                 * exception after the vector has transferred a frame with
                 * S32E/L32E. The block is keyed by windowbase, so the bit
                 * changed in WINDOWSTART is known at compile time; OWB and
                 * the return PC remain live architectural state. */
                if (r == 3 && t == 0 && (s == 4 || s == 5)) {
                    ra_flush(e, ra, wb4);

                    emit_load_cpu32(e, RAX, (int32_t)CPU_OFF_PS);
                    emit_and_reg32_imm32(e, RAX, (int32_t)~(1u << 4));
                    emit_store_cpu32(e, RAX, (int32_t)CPU_OFF_PS);

                    emit_mov_reg_imm32(e, RBX, 1);
                    emit_store8_disp(e, RBX, REG_CPU,
                                     (int32_t)CPU_OFF_IRQ_CHECK);

                    emit_load_cpu32(e, RBX, (int32_t)CPU_OFF_WINDOWSTART);
                    if (s == 4)
                        emit_and_reg32_imm32(e, RBX,
                            (int32_t)~(1u << ((unsigned)wb4 >> 2)));
                    else
                        emit_or_reg32_imm32(e, RBX,
                            (int32_t)(1u << ((unsigned)wb4 >> 2)));
                    emit_store_cpu32(e, RBX,
                                     (int32_t)CPU_OFF_WINDOWSTART);

                    emit_shr_reg32_imm(e, RAX, 8);
                    emit_and_reg32_imm32(e, RAX, 15);
                    emit_store_cpu32(e, RAX,
                                     (int32_t)CPU_OFF_WINDOWBASE);

                    emit_load_cpu32(e, RAX, (int32_t)CPU_OFF_EPC);
                    emit_store_cpu32(e, RAX, (int32_t)CPU_OFF_PC);
                    emit_store32_disp_imm(e, REG_CPU,
                                          (int32_t)CPU_OFF_PC_WRITTEN, 1);
                    emit_acc_add(e, insn_idx + 1);
                    emit_jmp_to_epilogue(e, jit);
                    return 1;
                }
                /* RET: pc = a0 */
                int m = (insn >> 6) & 3;
                int nn = (insn >> 4) & 3;
                if (r == 0 && m == 2 && nn == 0) {
                    ra_load_ar(e, ra,RAX, wb4, 0);
                    emit_store_cpu32(e, RAX, (int32_t)CPU_OFF_PC);
                    emit_store32_disp_imm(e, REG_CPU, (int32_t)CPU_OFF_PC_WRITTEN, 1);
                    emit_block_exit_ra(e, ra, wb4, 0, insn_idx + 1, jit,
                                       false, false);
                    return 1;
                }
                /* RETW: window return (r==0, m==2, nn==1) */
                if (r == 0 && m == 2 && nn == 1) {
                    goto compile_retw;
                }
                /* JX: pc = as */
                if (r == 0 && m == 2 && nn == 2) {
                    ra_load_ar(e, ra, RAX, wb4, s);
                    emit_store_cpu32(e, RAX, (int32_t)CPU_OFF_PC);
                    emit_store32_disp_imm(e, REG_CPU, (int32_t)CPU_OFF_PC_WRITTEN, 1);
                    emit_block_exit_ra(e, ra, wb4, 0, insn_idx + 1, jit,
                                       false, false);
                    return 1;
                }
                /* CALLX0/4/8/12: pc = as, plus the return-address and window
                 * setup CALLn does with a static target. */
                if (r == 0 && m == 3) {
                    int call_nn = nn;
                    uint32_t ret_addr = call_nn == 0
                                      ? next_pc
                                      : ((uint32_t)call_nn << 30) |
                                        (next_pc & 0x3FFFFFFFu);
                    int32_t ret_ar_off = (int32_t)(CPU_OFF_AR +
                        (((uint32_t)(wb4 + call_nn * 4)) & 63) * 4);

                    /* Read the target *before* anything writes the
                     * return-address slot. CALLn encodes n as 0-3, so that
                     * slot is guest a0/a4/a8/a12 -- inside this window, and
                     * `callx8 a8` is the ordinary form -- so storing first
                     * would send the call to its own return address. */
                    ra_load_ar(e, ra, JIT_DYNAMIC_PC_REG, wb4, s);

                    if (call_nn != 0) {
                        emit_load_cpu32(e, RAX, (int32_t)CPU_OFF_PS);
                        emit_and_reg32_imm32(e, RAX, (int32_t)(~(3u << 16)));
                        emit_or_reg32_imm32(e, RAX,
                                            (int32_t)((uint32_t)call_nn << 16));
                        emit_store_cpu32(e, RAX, (int32_t)CPU_OFF_PS);
                    }
                    /* Same aliasing hazard as CALLn: drop the allocator's copy
                     * so the exit flush cannot write it back over the return
                     * address we are about to store. */
                    ra_invalidate(ra, call_nn * 4);
                    emit_store32_disp_imm(e, REG_CPU, ret_ar_off, ret_addr);
                    emit_dynamic_block_exit_ra(e, ra, wb4,
                                               JIT_DYNAMIC_PC_REG,
                                               insn_idx + 1, jit,
                                               true);
                    return 1;
                }
                /* Boolean ops */
                if (r >= 8 && r <= 11) {
                    /* ANY4/ALL4/ANY8/ALL8 */
                    return 0; /* skip for now */
                }
                return 0;
            }
            case 1: { /* AND: ar = as & at */
                int d = ra_inplace(e, ra, wb4, r, s);
                int other = t;
                if (d < 0) { d = ra_inplace(e, ra, wb4, r, t); other = s; }
                if (d >= 0) {
                    ra_load_ar(e, ra,RBX, wb4, other);
                    emit_and_reg32(e, d, RBX);
                    return 1;
                }
                ra_load_ar(e, ra,RAX, wb4, s);
                ra_load_ar(e, ra,RBX, wb4, t);
                emit_and_reg32(e, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 2: { /* OR: ar = as | at */
                int d = ra_inplace(e, ra, wb4, r, s);
                int other = t;
                if (d < 0) { d = ra_inplace(e, ra, wb4, r, t); other = s; }
                if (d >= 0) {
                    ra_load_ar(e, ra,RBX, wb4, other);
                    emit_or_reg32(e, d, RBX);
                    return 1;
                }
                ra_load_ar(e, ra,RAX, wb4, s);
                ra_load_ar(e, ra,RBX, wb4, t);
                emit_or_reg32(e, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 3: { /* XOR: ar = as ^ at */
                int d = ra_inplace(e, ra, wb4, r, s);
                int other = t;
                if (d < 0) { d = ra_inplace(e, ra, wb4, r, t); other = s; }
                if (d >= 0) {
                    ra_load_ar(e, ra,RBX, wb4, other);
                    emit_xor_reg32(e, d, RBX);
                    return 1;
                }
                ra_load_ar(e, ra,RAX, wb4, s);
                ra_load_ar(e, ra,RBX, wb4, t);
                emit_xor_reg32(e, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 4: { /* ST1: shift setup */
                switch (r) {
                case 0: /* SSR: SAR = as & 31 */
                    ra_load_ar(e, ra,RAX, wb4, s);
                    emit_and_reg32_imm32(e, RAX, 0x1F);
                    emit_store_cpu32(e, RAX, (int32_t)CPU_OFF_SAR);
                    return 1;
                case 1: /* SSL: SAR = 32 - (as & 31) */
                    ra_load_ar(e, ra,RAX, wb4, s);
                    emit_and_reg32_imm32(e, RAX, 0x1F);
                    emit_neg_reg32(e, RAX);
                    emit_add_reg32_imm32(e, RAX, 32);
                    emit_store_cpu32(e, RAX, (int32_t)CPU_OFF_SAR);
                    return 1;
                case 2: /* SSA8L: SAR = (as & 3) * 8 */
                    ra_load_ar(e, ra,RAX, wb4, s);
                    emit_and_reg32_imm32(e, RAX, 3);
                    emit_shl_reg32_imm(e, RAX, 3);
                    emit_store_cpu32(e, RAX, (int32_t)CPU_OFF_SAR);
                    return 1;
                case 3: /* SSA8B: SAR = 32 - (as & 3) * 8 */
                    ra_load_ar(e, ra,RAX, wb4, s);
                    emit_and_reg32_imm32(e, RAX, 3);
                    emit_shl_reg32_imm(e, RAX, 3);
                    emit_neg_reg32(e, RAX);
                    emit_add_reg32_imm32(e, RAX, 32);
                    emit_store_cpu32(e, RAX, (int32_t)CPU_OFF_SAR);
                    return 1;
                case 4: /* SSAI: SAR = imm5 */
                    emit_mov_reg_imm32(e, RAX, (uint32_t)(s | ((t & 1) << 4)));
                    emit_store_cpu32(e, RAX, (int32_t)CPU_OFF_SAR);
                    return 1;
                case 8: { /* ROTW: rotate the logical register window */
                    /* Before architectural window vectors are active, the
                     * interpreter's compatibility path can synthesize spills
                     * when WOE is set. Preserve that uncommon state exactly;
                     * architectural mode (and WOE-off startup code) only
                     * changes WINDOWBASE and is safe to emit directly. */
                    emit_load_cpu32(e, RAX,
                                    (int32_t)CPU_OFF_REAL_WINDOW_VECTORS);
                    emit_and_reg32_imm32(e, RAX, 0xFF);
                    emit_test_reg32(e, RAX, RAX);
                    int native_vectors = emit_jcc_rel32(e, CC_NE);

                    emit_load_cpu32(e, RAX, (int32_t)CPU_OFF_PS);
                    emit_test_reg32_imm32(e, RAX, 1u << 18); /* WOE */
                    int legacy_spill = emit_jcc_rel32(e, CC_NE);

                    emit_patch_rel32(e, native_vectors);
                    /* Publish dirty logical registers under the old mapping
                     * before the mapping itself changes. The immediate and
                     * block key make the destination window static, so the
                     * fallthrough can chain under its new cache key. */
                    ra_flush(e, ra, wb4);
                    uint32_t old_wb = (uint32_t)wb4 >> 2;
                    uint32_t new_wb = (old_wb +
                        (uint32_t)sign_extend((uint32_t)t, 4)) & 15u;
                    emit_store_cpu32_imm(e, (int32_t)CPU_OFF_WINDOWBASE,
                                         new_wb);
                    emit_store_cpu32_imm(e, (int32_t)CPU_OFF_PC, next_pc);
                    emit_store32_disp_imm(e, REG_CPU,
                                          (int32_t)CPU_OFF_PC_WRITTEN, 1);
                    emit_acc_add(e, insn_idx + 1);
                    uint8_t *chain_site = e->ptr;
                    emit_jmp_to_epilogue(e, jit);
                    jit_chain_record(jit, next_pc, new_wb, chain_site);

                    /* Execute the prefix natively, then leave ROTW itself at
                     * the current PC for synth_overflow_check() in the
                     * interpreter. As with ENTRY/RETW fallbacks, do not set
                     * _pc_written or create a chain back to the same opcode. */
                    emit_patch_rel32(e, legacy_spill);
                    ra_flush(e, ra, wb4);
                    emit_store_cpu32_imm(e, (int32_t)CPU_OFF_PC, pc);
                    emit_acc_add(e, insn_idx);
                    emit_jmp_to_epilogue(e, jit);
                    return 1;
                }
                case 14: case 15: { /* NSA / NSAU */
                    ra_load_ar(e, ra, RAX, wb4, s);
                    emit_mov_reg_imm32(e, RBX, 0);
                    emit_call_cpu3(e,
                        r == 14 ? (void *)(uintptr_t)jit_nsa_helper
                                : (void *)(uintptr_t)jit_nsau_helper,
                        RAX, RBX);
                    ra_store_ar(e, ra, RAX, wb4, t);
                    return 1;
                }
                default: return 0;
                }
            }
            case 6: { /* RT0 */
                if (s == 0) {
                    /* NEG: ar = -at */
                    ra_load_ar(e, ra,RAX, wb4, t);
                    emit_neg_reg32(e, RAX);
                    ra_store_ar(e, ra,RAX, wb4, r);
                    return 1;
                }
                if (s == 1) {
                    /* ABS: ar = |at| */
                    ra_load_ar(e, ra,RAX, wb4, t);
                    emit_mov_reg32_reg32(e, RBX, RAX);
                    emit_sar_reg32_imm(e, RBX, 31);
                    emit_xor_reg32(e, RAX, RBX);
                    emit_sub_reg32(e, RAX, RBX);
                    ra_store_ar(e, ra,RAX, wb4, r);
                    return 1;
                }
                return 0;
            }
            case 8: { /* ADD: ar = as + at */
                int d = ra_inplace(e, ra, wb4, r, s);
                int other = t;
                if (d < 0) { d = ra_inplace(e, ra, wb4, r, t); other = s; }
                if (d >= 0) {
                    ra_load_ar(e, ra,RBX, wb4, other);
                    emit_add_reg32(e, d, RBX);
                    return 1;
                }
                ra_load_ar(e, ra,RAX, wb4, s);
                ra_load_ar(e, ra,RBX, wb4, t);
                emit_add_reg32(e, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 9: { /* ADDX2: ar = (as << 1) + at */
                ra_load_ar(e, ra,RAX, wb4, s);
                emit_shl_reg32_imm(e, RAX, 1);
                ra_load_ar(e, ra,RBX, wb4, t);
                emit_add_reg32(e, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 10: { /* ADDX4: ar = (as << 2) + at */
                ra_load_ar(e, ra,RAX, wb4, s);
                emit_shl_reg32_imm(e, RAX, 2);
                ra_load_ar(e, ra,RBX, wb4, t);
                emit_add_reg32(e, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 11: { /* ADDX8: ar = (as << 3) + at */
                ra_load_ar(e, ra,RAX, wb4, s);
                emit_shl_reg32_imm(e, RAX, 3);
                ra_load_ar(e, ra,RBX, wb4, t);
                emit_add_reg32(e, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 12: { /* SUB: ar = as - at */
                ra_load_ar(e, ra,RAX, wb4, s);
                ra_load_ar(e, ra,RBX, wb4, t);
                emit_sub_reg32(e, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 13: { /* SUBX2: ar = (as << 1) - at */
                ra_load_ar(e, ra,RAX, wb4, s);
                emit_shl_reg32_imm(e, RAX, 1);
                ra_load_ar(e, ra,RBX, wb4, t);
                emit_sub_reg32(e, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 14: { /* SUBX4 */
                ra_load_ar(e, ra,RAX, wb4, s);
                emit_shl_reg32_imm(e, RAX, 2);
                ra_load_ar(e, ra,RBX, wb4, t);
                emit_sub_reg32(e, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 15: { /* SUBX8 */
                ra_load_ar(e, ra,RAX, wb4, s);
                emit_shl_reg32_imm(e, RAX, 3);
                ra_load_ar(e, ra,RBX, wb4, t);
                emit_sub_reg32(e, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            default: return 0;
            }
        } /* end RST0 */

        case 1: { /* RST1: shifts */
            switch (op2) {
            case 0: case 1: { /* SLLI: ar = as << sa (sa = 32 - ((op2&1)<<4 | t)) */
                int sa = 32 - (((op2 & 1) << 4) | t);
                if (sa >= 32) {
                    emit_mov_reg_imm32(e, RAX, 0);
                } else {
                    ra_load_ar(e, ra,RAX, wb4, s);
                    if (sa > 0) emit_shl_reg32_imm(e, RAX, (uint8_t)sa);
                }
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 2: case 3: { /* SRAI: ar = (int32)at >> sa */
                int sa = ((op2 & 1) << 4) | s;
                ra_load_ar(e, ra,RAX, wb4, t);
                if (sa > 0) emit_sar_reg32_imm(e, RAX, (uint8_t)sa);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 4: { /* SRLI: ar = at >> s */
                ra_load_ar(e, ra,RAX, wb4, t);
                if (s > 0) emit_shr_reg32_imm(e, RAX, (uint8_t)s);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 8: { /* SRC: ar = (as:at) >> SAR (SAR 0-32, 6 bits) */
                /* Load SAR into CL */
                emit_load_cpu32(e, RCX, (int32_t)CPU_OFF_SAR);
                emit_and_reg32_imm32(e, RCX, 0x3F);
                /* Build the 64-bit concatenation (as:at) in RAX. Both halves
                 * are loaded with 32-bit moves, which zero-extend, so a
                 * single 64-bit OR is enough -- and is the *only* thing that
                 * works here. A 32-bit `or eax, ebx` would zero RAX's upper
                 * half and silently turn SRC into a plain `at >> SAR`. */
                ra_load_ar(e, ra,RAX, wb4, s);
                emit_shl_reg64_imm(e, RAX, 32);  /* high 32 */
                ra_load_ar(e, ra,RBX, wb4, t);
#ifdef JIT_ARCH_ARM64
                emit_or_reg64(e, RAX, RBX);
#else
                emit8(e, rex(1, 0, 0, 0)); emit8(e, 0x09); emit8(e, modrm(3, RBX, RAX));
#endif
                /* Now shift right by CL */
                emit_shr_reg64_cl(e, RAX);
                /* Store low 32 bits */
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 9: { /* SRL: ar = at >> SAR (logical, SAR 0-32) */
                emit_load_cpu32(e, RCX, (int32_t)CPU_OFF_SAR);
                emit_and_reg32_imm32(e, RCX, 0x3F);
                ra_load_ar(e, ra,RAX, wb4, t);
                /* if SAR >= 32, result is 0 */
                emit_cmp_reg32_imm32(e, RCX, 32);
                int big_patch = emit_jcc_rel32(e, CC_AE);
                emit_shr_reg32_cl(e, RAX);
                int done_patch = emit_jmp_rel32(e);
                emit_patch_rel32(e, big_patch);
                emit_mov_reg_imm32(e, RAX, 0);
                emit_patch_rel32(e, done_patch);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 10: { /* SLL: ar = as << (32 - SAR) equivalent to (as:0) >> SAR */
                emit_load_cpu32(e, RCX, (int32_t)CPU_OFF_SAR);
                emit_and_reg32_imm32(e, RCX, 0x3F);
                ra_load_ar(e, ra,RAX, wb4, s);
                emit_shl_reg64_imm(e, RAX, 32);
                emit_shr_reg64_cl(e, RAX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 11: { /* SRA: ar = (int32)at >> SAR (arithmetic) */
                emit_load_cpu32(e, RCX, (int32_t)CPU_OFF_SAR);
                emit_and_reg32_imm32(e, RCX, 0x3F);
                ra_load_ar(e, ra,RAX, wb4, t);
                emit_cmp_reg32_imm32(e, RCX, 32);
                int big_patch = emit_jcc_rel32(e, CC_AE);
                emit_sar_reg32_cl(e, RAX);
                int done_patch = emit_jmp_rel32(e);
                emit_patch_rel32(e, big_patch);
                emit_sar_reg32_imm(e, RAX, 31);
                emit_patch_rel32(e, done_patch);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 12: { /* MUL16U: ar = (as & 0xFFFF) * (at & 0xFFFF) */
                ra_load_ar(e, ra,RAX, wb4, s);
                emit_and_reg32_imm32(e, RAX, 0xFFFF);
                ra_load_ar(e, ra,RBX, wb4, t);
                emit_and_reg32_imm32(e, RBX, 0xFFFF);
                emit_imul_reg32(e, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 13: { /* MUL16S: ar = sext16(as) * sext16(at) */
                ra_load_ar(e, ra,RAX, wb4, s);
                emit_movsx_reg32_reg16(e, RAX, RAX);
                ra_load_ar(e, ra,RBX, wb4, t);
                emit_movsx_reg32_reg16(e, RBX, RBX);
                emit_imul_reg32(e, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            default: return 0;
            }
        } /* end RST1 */

        case 2: { /* RST2 */
            switch (op2) {
            case 7: { /* SALT: ar = (int32)as < (int32)at ? 1 : 0 */
                ra_load_ar(e, ra,RAX, wb4, s);
                ra_load_ar(e, ra,RBX, wb4, t);
                emit_cmp_reg32(e, RAX, RBX);
#ifdef JIT_ARCH_ARM64
                emit_cset_reg32(e, CC_L, RAX);  /* rax = (as < at) ? 1 : 0 */
#else
                /* setl al; movzx eax, al */
                emit8(e, 0x0F); emit8(e, 0x9C); emit8(e, modrm(3, 0, RAX)); /* setl al */
                emit8(e, 0x0F); emit8(e, 0xB6); emit8(e, modrm(3, RAX, RAX)); /* movzx eax, al */
#endif
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 6: { /* SALTU: ar = as < at ? 1 : 0 (unsigned) */
                ra_load_ar(e, ra,RAX, wb4, s);
                ra_load_ar(e, ra,RBX, wb4, t);
                emit_cmp_reg32(e, RAX, RBX);
#ifdef JIT_ARCH_ARM64
                emit_cset_reg32(e, CC_B, RAX);  /* rax = (as <u at) ? 1 : 0 */
#else
                emit8(e, 0x0F); emit8(e, 0x92); emit8(e, modrm(3, 0, RAX)); /* setb al */
                emit8(e, 0x0F); emit8(e, 0xB6); emit8(e, modrm(3, RAX, RAX));
#endif
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 12: case 13: case 14: case 15: { /* QUOU/QUOS/REMU/REMS */
                static void *const div_fn[4] = {
                    (void *)(uintptr_t)jit_quou_helper,
                    (void *)(uintptr_t)jit_quos_helper,
                    (void *)(uintptr_t)jit_remu_helper,
                    (void *)(uintptr_t)jit_rems_helper,
                };
                /* A zero divisor is an exception, not a result. Leave through
                 * a side exit aimed at this same instruction so the
                 * interpreter re-executes it and raises the fault with the
                 * right EPC; insn_idx says this one has not run. */
                ra_load_ar(e, ra, RBX, wb4, t);
                emit_test_reg32(e, RBX, RBX);
                int div_ok = emit_jcc_rel32(e, CC_NE);
                ra_flush(e, ra, wb4);
                emit_store_cpu32_imm(e, (int32_t)CPU_OFF_PC, pc);
                emit_store32_disp_imm(e, REG_CPU, (int32_t)CPU_OFF_PC_WRITTEN, 1);
                emit_acc_add(e, insn_idx);
                emit_jmp_to_epilogue(e, jit);
                emit_patch_rel32(e, div_ok);
                ra_load_ar(e, ra, RAX, wb4, s);
                emit_call_cpu3(e, div_fn[op2 - 12], RAX, RBX);
                ra_store_ar(e, ra, RAX, wb4, r);
                return 1;
            }
            case 8: { /* MULL: ar = as * at */
                ra_load_ar(e, ra,RAX, wb4, s);
                ra_load_ar(e, ra,RBX, wb4, t);
                emit_imul_reg32(e, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 10: { /* MULUH: ar = (uint64)(as) * (uint64)(at) >> 32 */
                ra_load_ar(e, ra,RAX, wb4, s);
                ra_load_ar(e, ra,RBX, wb4, t);
                /* Use 64-bit multiply: need to zero-extend both to 64-bit */
#ifdef JIT_ARCH_ARM64
                /* 32-bit loads already zero-extended; UMULL + LSR #32 */
                emit_umulh32(e, RAX, RAX, RBX);
#else
                /* Both halves arrive zero-extended (a 32-bit mov clears the
                 * upper half), so a single 64-bit multiply of the extended
                 * values gives the full 64-bit product. rex() takes *bits*,
                 * not register numbers: passing RBX as the b argument set
                 * REX.B and multiplied by r11 instead. */
                emit_rex_w(e, RAX, RBX); emit8(e, 0x0F); emit8(e, 0xAF);
                emit8(e, modrm(3, RAX, RBX)); /* imul rax, rbx */
                emit_shr_reg64_imm(e, RAX, 32);
#endif
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 11: { /* MULSH: ar = (int64)(int32)as * (int64)(int32)at >> 32 */
                ra_load_ar(e, ra,RAX, wb4, s);
#ifdef JIT_ARCH_ARM64
                ra_load_ar(e, ra,RBX, wb4, t);
                /* SMULL sign-extends W inputs itself */
                emit_smulh32(e, RAX, RAX, RBX);
#else
                /* movsxd rax, eax */
                emit8(e, 0x48); emit8(e, 0x63); emit8(e, modrm(3, RAX, RAX));
                ra_load_ar(e, ra,RBX, wb4, t);
                emit8(e, 0x48); emit8(e, 0x63); emit8(e, modrm(3, RBX, RBX));
                emit_rex_w(e, RAX, RBX); emit8(e, 0x0F); emit8(e, 0xAF);
                emit8(e, modrm(3, RAX, RBX));
                emit_shr_reg64_imm(e, RAX, 32);
#endif
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            default: return 0;
            }
        } /* end RST2 */

        case 3: { /* RST3 */
            switch (op2) {
            case 0: { /* RSR: at = SR[sr] */
                int sr_num = XT_SR_NUM(insn);
                jit_plain_sr_t field;
                int32_t off;
                if (jit_plain_sr(sr_num, &field)) {
                    off = field.offset;
                } else switch (sr_num) {
                case XT_SR_PS:       off = CPU_OFF_PS; break;
                case XT_SR_WINDOWBASE: off = CPU_OFF_WINDOWBASE; break;
                case XT_SR_WINDOWSTART: off = CPU_OFF_WINDOWSTART; break;
                case XT_SR_INTENABLE: off = CPU_OFF_INTENABLE; break;
                case XT_SR_INTSET:   off = CPU_OFF_INTERRUPT; break;
                case XT_SR_CCOUNT:   off = CPU_OFF_CCOUNT; break;
                case XT_SR_PRID:
                    off = (int32_t)offsetof(xtensa_cpu_t, prid); break;
                case XT_SR_CCOMPARE0: case XT_SR_CCOMPARE1: case XT_SR_CCOMPARE2:
                    off = (int32_t)(CPU_OFF_CCOMPARE + (sr_num - XT_SR_CCOMPARE0) * 4); break;
                default: return 0; /* Unknown SR: fall back */
                }
                emit_load_cpu32(e, RAX, off);
                if (sr_num == XT_SR_ACCHI) { /* eight bits, read sign-extended */
                    emit_shl_reg32_imm(e, RAX, 24);
                    emit_sar_reg32_imm(e, RAX, 24);
                }
                if (sr_num == XT_SR_CCOUNT) {
                    /* CCOUNT advances once per guest instruction. The hook
                     * charges a native run only after it returns, so a read
                     * inside the run must add both completed chained blocks
                     * and the instructions preceding this one. Without this,
                     * ESP-IDF's cross-core clock calibration drifts by a few
                     * ticks whenever its RSR lands in a compiled block. */
#ifdef JIT_ARCH_ARM64
                    emit_add_reg32(e, RAX, REG_ACC);
#else
                    emit_load_cpu32(e, RBX, (int32_t)CPU_OFF_JIT_ACC);
                    emit_add_reg32(e, RAX, RBX);
#endif
                    emit_load_cpu32(e, RBX,
                                    (int32_t)CPU_OFF_JIT_TIME_ACCOUNTED);
                    emit_sub_reg32(e, RAX, RBX);
                    emit_add_reg32_imm32(e, RAX, insn_idx);
                }
                ra_store_ar(e, ra,RAX, wb4, t);
                return 1;
            }
            case 1: { /* WSR: SR[sr] = at */
                int sr_num = XT_SR_NUM(insn);
                if (sr_num == XT_SR_WINDOWBASE) {
                    /* The source may be dirty in the current block. Publish
                     * all logical registers while the old mapping is still
                     * active, then reload and mask the architectural value. */
                    ra_flush(e, ra, wb4);
                    emit_load32_disp(e, RAX, REG_CPU, ar_offset(wb4, t));
                    emit_and_reg32_imm32(e, RAX, 0xFu);
                    emit_store_cpu32(e, RAX, (int32_t)CPU_OFF_WINDOWBASE);
                    emit_store_cpu32_imm(e, (int32_t)CPU_OFF_PC, next_pc);
                    emit_store32_disp_imm(e, REG_CPU,
                                          (int32_t)CPU_OFF_PC_WRITTEN, 1);
                    emit_acc_add(e, insn_idx + 1);

                    /* WINDOWBASE is runtime data, but it has only sixteen
                     * architectural values. Give each destination its own
                     * ordinary chain site instead of always returning to the
                     * C dispatcher. This benefits any code that restores or
                     * rotates the register file through WSR WINDOWBASE while
                     * preserving the JIT's compile-time physical-AR mapping:
                     * every successor is still compiled under its exact WB
                     * cache key. An unavailable successor retains the normal
                     * epilogue jump and is patched when it becomes hot. */
                    emit_windowbase_chain_tree(e, jit, next_pc, RAX, 0u, 16u);
                    return 1;
                }
                if (sr_num == XT_SR_WINDOWSTART) {
                    /* WINDOWSTART is architecturally 16 bits. It also feeds
                     * the JIT's register-window collision guard, so terminate
                     * here and chain through the next block's fresh guard. */
                    ra_load_ar(e, ra, RAX, wb4, t);
                    emit_and_reg32_imm32(e, RAX, 0xFFFFu);
                    emit_store_cpu32(e, RAX,
                                     (int32_t)CPU_OFF_WINDOWSTART);
                    emit_block_exit_ra(e, ra, wb4, next_pc, insn_idx + 1,
                                       jit, false, true);
                    return 1;
                }
                if (sr_num == XT_SR_PS) {
                    /* A live window collision is rejected by the block's
                     * writes_ps guard, including a write which enables WOE
                     * before a later high-register operand. */
                    ra_load_ar(e, ra, RAX, wb4, t);
                    emit_store_cpu32(e, RAX, (int32_t)CPU_OFF_PS);
                    emit_ps_irq_check(e);
                    return 1;
                }
                jit_plain_sr_t field;
                if (!jit_plain_sr(sr_num, &field))
                    return 0;
                ra_load_ar(e, ra,RAX, wb4, t);
                if (field.write_mask != UINT32_MAX)
                    emit_and_reg32_imm32(e, RAX, field.write_mask);
                emit_store_cpu32(e, RAX, field.offset);
                /* This may start a loop; successors must be chosen under it.
                 * A block inside a loop never chains out. */
                if (jit->cur_lv == 0u && (sr_num == XT_SR_LBEG ||
                    sr_num == XT_SR_LEND || sr_num == XT_SR_LCOUNT))
                    emit_native_chain_barrier(e);
                return 1;
            }
            case 2: { /* SEXT: ar = sign_extend(as, t+8) */
                int bits = t + 8;
                ra_load_ar(e, ra,RAX, wb4, s);
                /* Shift left then arithmetic shift right to sign extend */
                int shift = 32 - bits;
                if (shift > 0) {
                    emit_shl_reg32_imm(e, RAX, (uint8_t)shift);
                    emit_sar_reg32_imm(e, RAX, (uint8_t)shift);
                }
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 3: { /* CLAMPS: clamp signed to -(2^(t+7)) .. (2^(t+7)-1) */
                int bits = t + 7;
                int32_t hi = (1 << bits) - 1;
                int32_t lo = -(1 << bits);
                ra_load_ar(e, ra,RAX, wb4, s);
                /* if (eax > hi) eax = hi; else if (eax < lo) eax = lo; */
                emit_cmp_reg32_imm32(e, RAX, hi);
                int gt_patch = emit_jcc_rel32(e, CC_G);
                emit_cmp_reg32_imm32(e, RAX, lo);
                int lt_patch = emit_jcc_rel32(e, CC_L);
                int done_patch = emit_jmp_rel32(e);
                emit_patch_rel32(e, gt_patch);
                emit_mov_reg_imm32(e, RAX, (uint32_t)hi);
                int done_patch2 = emit_jmp_rel32(e);
                emit_patch_rel32(e, lt_patch);
                emit_mov_reg_imm32(e, RAX, (uint32_t)lo);
                emit_patch_rel32(e, done_patch);
                emit_patch_rel32(e, done_patch2);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 4: { /* MIN (signed) */
                ra_load_ar(e, ra,RAX, wb4, s);
                ra_load_ar(e, ra,RBX, wb4, t);
                emit_cmp_reg32(e, RAX, RBX);
                emit_cmov_reg32(e, CC_G, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 5: { /* MAX (signed) */
                ra_load_ar(e, ra,RAX, wb4, s);
                ra_load_ar(e, ra,RBX, wb4, t);
                emit_cmp_reg32(e, RAX, RBX);
                emit_cmov_reg32(e, CC_L, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 6: { /* MINU (unsigned) */
                ra_load_ar(e, ra,RAX, wb4, s);
                ra_load_ar(e, ra,RBX, wb4, t);
                emit_cmp_reg32(e, RAX, RBX);
                emit_cmov_reg32(e, CC_A, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 7: { /* MAXU (unsigned) */
                ra_load_ar(e, ra,RAX, wb4, s);
                ra_load_ar(e, ra,RBX, wb4, t);
                emit_cmp_reg32(e, RAX, RBX);
                emit_cmov_reg32(e, CC_B, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 8: { /* MOVEQZ: if (at == 0) ar = as */
                /* Always give the register allocator one deterministic
                 * destination value.  Branching around ra_store_ar() leaves
                 * its compile-time dirty mapping live on the untaken path. */
                ra_load_ar(e, ra,RAX, wb4, r);
                ra_load_ar(e, ra,RBX, wb4, s);
                ra_load_ar(e, ra,RCX, wb4, t);
                emit_test_reg32(e, RCX, RCX);
                emit_cmov_reg32(e, CC_E, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 9: { /* MOVNEZ: if (at != 0) ar = as */
                ra_load_ar(e, ra,RAX, wb4, r);
                ra_load_ar(e, ra,RBX, wb4, s);
                ra_load_ar(e, ra,RCX, wb4, t);
                emit_test_reg32(e, RCX, RCX);
                emit_cmov_reg32(e, CC_NE, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 10: { /* MOVLTZ: if ((int32)at < 0) ar = as */
                ra_load_ar(e, ra,RAX, wb4, r);
                ra_load_ar(e, ra,RBX, wb4, s);
                ra_load_ar(e, ra,RCX, wb4, t);
                emit_test_reg32(e, RCX, RCX);
                emit_cmov_reg32(e, CC_S, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 11: { /* MOVGEZ: if ((int32)at >= 0) ar = as */
                ra_load_ar(e, ra,RAX, wb4, r);
                ra_load_ar(e, ra,RBX, wb4, s);
                ra_load_ar(e, ra,RCX, wb4, t);
                emit_test_reg32(e, RCX, RCX);
                emit_cmov_reg32(e, CC_NS, RAX, RBX);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 12: { /* MOVF: if (!bt) ar = as */
                /* Select rather than branch, for the same reason MOVEQZ does:
                 * jumping over ra_store_ar() leaves its compile-time dirty
                 * mapping live on the untaken path, so the block's exit flush
                 * writes a host register that was never loaded. */
                ra_load_ar(e, ra,RAX, wb4, r);
                ra_load_ar(e, ra,RBX, wb4, s);
                emit_load_cpu32(e, RCX, (int32_t)CPU_OFF_BR);
                emit_test_reg32_imm32(e, RCX, (uint32_t)(1 << t));
                emit_cmov_reg32(e, CC_E, RAX, RBX);   /* bit clear -> take as */
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 13: { /* MOVT: if (bt) ar = as */
                ra_load_ar(e, ra,RAX, wb4, r);
                ra_load_ar(e, ra,RBX, wb4, s);
                emit_load_cpu32(e, RCX, (int32_t)CPU_OFF_BR);
                emit_test_reg32_imm32(e, RCX, (uint32_t)(1 << t));
                emit_cmov_reg32(e, CC_NE, RAX, RBX);  /* bit set -> take as */
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 14: { /* RUR: r=destination, s/t=user-register number */
                int ur = (s << 4) | t;
                if ((cpu->has_pie && ur <= XT_UR_PIE_LAST) ||
                    (cpu->coprocessor_faults &&
                     (ur == XT_UR_FCR || ur == XT_UR_FSR)))
                    return 0; /* coprocessor state: may fault */
                if (ur == XT_UR_EXPSTATE)
                    emit_load_cpu32(e, RAX, (int32_t)offsetof(xtensa_cpu_t, expstate));
                else if (ur == XT_UR_THREADPTR)
                    emit_load_cpu32(e, RAX, (int32_t)offsetof(xtensa_cpu_t, threadptr));
                else if (ur == XT_UR_FCR)
                    emit_load_cpu32(e, RAX, (int32_t)offsetof(xtensa_cpu_t, fcr));
                else if (ur == XT_UR_FSR)
                    emit_load_cpu32(e, RAX, (int32_t)offsetof(xtensa_cpu_t, fsr));
                else if (ur == XT_UR_F64R_LO)
                    emit_load_cpu32(e, RAX, (int32_t)offsetof(xtensa_cpu_t, f64r_lo));
                else if (ur == XT_UR_F64R_HI)
                    emit_load_cpu32(e, RAX, (int32_t)offsetof(xtensa_cpu_t, f64r_hi));
                else if (ur == XT_UR_F64S)
                    emit_load_cpu32(e, RAX, (int32_t)offsetof(xtensa_cpu_t, f64s));
                else
                    emit_mov_reg_imm32(e, RAX, 0);
                ra_store_ar(e, ra,RAX, wb4, r);
                return 1;
            }
            case 15: { /* WUR: t=source, r/s=user-register number */
                int ur = (r << 4) | s;
                if ((cpu->has_pie && ur <= XT_UR_PIE_LAST) ||
                    (cpu->coprocessor_faults &&
                     (ur == XT_UR_FCR || ur == XT_UR_FSR)))
                    return 0; /* coprocessor state: may fault */
                ra_load_ar(e, ra,RAX, wb4, t);
                if (ur == XT_UR_EXPSTATE)
                    emit_store_cpu32(e, RAX, (int32_t)offsetof(xtensa_cpu_t, expstate));
                else if (ur == XT_UR_THREADPTR)
                    emit_store_cpu32(e, RAX, (int32_t)offsetof(xtensa_cpu_t, threadptr));
                else if (ur == XT_UR_FCR)
                    emit_store_cpu32(e, RAX, (int32_t)offsetof(xtensa_cpu_t, fcr));
                else if (ur == XT_UR_FSR)
                    emit_store_cpu32(e, RAX, (int32_t)offsetof(xtensa_cpu_t, fsr));
                else if (ur == XT_UR_F64R_LO)
                    emit_store_cpu32(e, RAX, (int32_t)offsetof(xtensa_cpu_t, f64r_lo));
                else if (ur == XT_UR_F64R_HI)
                    emit_store_cpu32(e, RAX, (int32_t)offsetof(xtensa_cpu_t, f64r_hi));
                else if (ur == XT_UR_F64S)
                    emit_store_cpu32(e, RAX, (int32_t)offsetof(xtensa_cpu_t, f64s));
                return 1;
            }
            default: return 0;
            }
        } /* end RST3 */

        case 4: case 5: { /* EXTUI: ar = (at >> shift) & mask */
            int shift = s | ((op1 & 1) << 4);
            uint32_t mask = (1u << (op2 + 1)) - 1;
            ra_load_ar(e, ra,RAX, wb4, t);
            if (shift > 0) emit_shr_reg32_imm(e, RAX, (uint8_t)shift);
            emit_and_reg32_imm32(e, RAX, (int32_t)mask);
            ra_store_ar(e, ra,RAX, wb4, r);
            return 1;
        }

        case 9: { /* LSC4: L32E/S32E window spill/fill stack transfers */
            int areg = ra_addr_reg(e, ra, wb4, s, (r << 2) - 64);
            if (op2 == 0) {
                emit_mem_read32(e, areg, RBX, insn_idx);
                ra_store_ar(e, ra, RBX, wb4, t);
                return 1;
            }
            if (op2 == 4) {
                ra_load_ar(e, ra, RBP, wb4, t);
                emit_mem_write32(e, areg, RBP, jit, insn_idx);
                return 1;
            }
            return 0;
        }

        default: return 0;
        }
    } /* end QRST */

    case 1: { /* L32R: at = mem32[pc_aligned + sext(imm16 << 2)] */
        uint16_t imm16 = (uint16_t)XT_IMM16(insn);
        uint32_t target = (next_pc & ~3u) + (0xFFFC0000u | ((uint32_t)imm16 << 2));
        /* Constant-fold literal pools backed by immutable ROM or executable
         * flash according to the active target. Flash-MMU and SPI writes
         * flush translated code before these bytes can change. Internal RAM
         * and data buses stay as runtime loads. */
        if (flexe_target_range_uses_backing(cpu->target, target, 4u,
                                            FLEXE_MEM_ROM) ||
            flexe_target_range_uses_backing(cpu->target, target, 4u,
                                            FLEXE_MEM_FLASH_INSN)) {
            uint32_t val = mem_read32(cpu->mem, target);
            emit_mov_reg_imm32(e, RBX, val);
            ra_store_ar(e, ra,RBX, wb4, t);
            return 1;
        }
        /* Load the literal value from guest memory */
        emit_mov_reg_imm32(e, RSI, target);
        emit_mem_read32(e, RSI, RBX, insn_idx);
        ra_store_ar(e, ra,RBX, wb4, t);
        return 1;
    }

    case 2: { /* LSAI: loads, stores, immediates */
        switch (r) {
        case 0x0: { /* L8UI */
            int areg = ra_addr_reg(e, ra, wb4, s, imm8);
            emit_mem_read8u(e, areg, RBX, insn_idx);
            ra_store_ar(e, ra,RBX, wb4, t);
            return 1;
        }
        case 0x1: { /* L16UI */
            int areg = ra_addr_reg(e, ra, wb4, s, imm8 << 1);
            emit_mem_read16u(e, areg, RBX, insn_idx);
            ra_store_ar(e, ra,RBX, wb4, t);
            return 1;
        }
        case 0x2: { /* L32I */
            int areg = ra_addr_reg(e, ra, wb4, s, imm8 << 2);
            emit_mem_read32(e, areg, RBX, insn_idx);
            ra_store_ar(e, ra,RBX, wb4, t);
            return 1;
        }
        case 0x4: { /* S8I */
            int areg = ra_addr_reg(e, ra, wb4, s, imm8);
            ra_load_ar(e, ra,RBP, wb4, t);
            emit_mem_write8(e, areg, RBP, jit, insn_idx);
            return 1;
        }
        case 0x5: { /* S16I */
            int areg = ra_addr_reg(e, ra, wb4, s, imm8 << 1);
            ra_load_ar(e, ra,RBP, wb4, t);
            emit_mem_write16(e, areg, RBP, jit, insn_idx);
            return 1;
        }
        case 0x6: { /* S32I */
            int areg = ra_addr_reg(e, ra, wb4, s, imm8 << 2);
            ra_load_ar(e, ra,RBP, wb4, t);
            emit_mem_write32(e, areg, RBP, jit, insn_idx);
            return 1;
        }
        case 0x7: /* Cache ops — no-op */
            return 1;
        case 0x9: { /* L16SI */
            int areg = ra_addr_reg(e, ra, wb4, s, imm8 << 1);
            emit_mem_read16s(e, areg, RBX, insn_idx);
            ra_store_ar(e, ra,RBX, wb4, t);
            return 1;
        }
        case 0xA: { /* MOVI: at = sext12(s:imm8) */
            int32_t imm12 = sign_extend(((uint32_t)s << 8) | (uint32_t)imm8, 12);
            emit_mov_reg_imm32(e, RAX, (uint32_t)imm12);
            ra_store_ar(e, ra,RAX, wb4, t);
            return 1;
        }
        case 0xB: { /* L32AI (acquire = no-op, same as L32I) */
            int areg = ra_addr_reg(e, ra, wb4, s, imm8 << 2);
            emit_mem_read32(e, areg, RBX, insn_idx);
            ra_store_ar(e, ra,RBX, wb4, t);
            return 1;
        }
        case 0xC: { /* ADDI: at = as + sext8(imm8) */
            int32_t simm8 = sign_extend(imm8, 8);
            int d = ra_inplace(e, ra, wb4, t, s);
            if (d >= 0) { emit_add_reg32_imm32(e, d, simm8); return 1; }
            ra_load_ar(e, ra,RAX, wb4, s);
            emit_add_reg32_imm32(e, RAX, simm8);
            ra_store_ar(e, ra,RAX, wb4, t);
            return 1;
        }
        case 0xD: { /* ADDMI: at = as + sext8(imm8) << 8 */
            int32_t simm8 = sign_extend(imm8, 8);
            int d = ra_inplace(e, ra, wb4, t, s);
            if (d >= 0) { emit_add_reg32_imm32(e, d, simm8 * 256); return 1; }
            ra_load_ar(e, ra,RAX, wb4, s);
            emit_add_reg32_imm32(e, RAX, simm8 * 256);
            ra_store_ar(e, ra,RAX, wb4, t);
            return 1;
        }
        case 0xE: { /* S32C1I: at = mem32[as+imm]; if it matched SCOMPARE1,
                    * the store happened. */
            int areg = ra_addr_reg(e, ra, wb4, s, imm8 << 2);
            ra_load_ar(e, ra, RBX, wb4, t);
            emit_jit_time_prefix(e, insn_idx);
            emit_call_cpu3(e, (void *)(uintptr_t)jit_s32c1i_helper, areg, RBX);
            ra_store_ar(e, ra, RAX, wb4, t);

            /* A failed CAS against a lock owned by the other emulated core
             * requests an immediate deterministic scheduler handoff. The
             * interpreter observes that request after this instruction; a
             * native chain must do the same rather than executing up to the
             * 400-instruction chain cap while the lock owner cannot run. */
            emit_test_reg32(e, JIT_HELPER_RESULT1, JIT_HELPER_RESULT1);
            int no_handoff = emit_jcc_rel32(e, CC_E);
            ra_flush(e, ra, wb4);
            emit_store_cpu32_imm(e, (int32_t)CPU_OFF_PC, next_pc);
            emit_store32_disp_imm(e, REG_CPU,
                                  (int32_t)CPU_OFF_PC_WRITTEN, 1);
            emit_acc_add(e, insn_idx + 1);
            emit_jmp_to_epilogue(e, jit);
            emit_patch_rel32(e, no_handoff);
            return 1;
        }
        case 0xF: { /* S32RI (release = no-op, same as S32I) */
            int areg = ra_addr_reg(e, ra, wb4, s, imm8 << 2);
            ra_load_ar(e, ra,RBP, wb4, t);
            emit_mem_write32(e, areg, RBP, jit, insn_idx);
            return 1;
        }
        default: return 0;
        }
    } /* end LSAI */

    case 5: { /* CALLN: CALL0/CALL4/CALL8/CALL12 */
        int call_nn = XT_N(insn);
        int32_t call_off = sign_extend(XT_OFFSET18(insn), 18);
        uint32_t call_target = (((pc >> 2) + (uint32_t)call_off + 1) << 2);
        uint32_t ret_addr = call_nn == 0
                          ? next_pc
                          : ((uint32_t)call_nn << 30) |
                            (next_pc & 0x3FFFFFFFu);
        int32_t ret_ar_off = (int32_t)(CPU_OFF_AR + (((uint32_t)(wb4 + call_nn*4)) & 63) * 4);

        /* Windowed calls select the ENTRY rotation. CALL0 neither rotates nor
         * changes CALLINC, and stores an ordinary full-width return address. */
        if (call_nn != 0) {
            emit_load_cpu32(e, RAX, (int32_t)CPU_OFF_PS);
            emit_and_reg32_imm32(e, RAX, (int32_t)(~(3u << 16)));
            emit_or_reg32_imm32(e, RAX,
                                (int32_t)((uint32_t)call_nn << 16));
            emit_store_cpu32(e, RAX, (int32_t)CPU_OFF_PS);
        }

        /* Write return address to a0/current or the callee's future a0 slot.
         *
         * CALLn encodes n as 0-3, so the slot is guest a0, a4, a8 or a12 --
         * inside this window, and so possibly a register the allocator is
         * holding. This store goes straight to memory, and the flush at the
         * block exit would then write the stale cached value back over the
         * return address. Drop the allocator's copy first: the guest's old
         * value there is dead, CALLn overwrites it unconditionally. */
        ra_invalidate(ra, call_nn * 4);
        emit_store32_disp_imm(e, REG_CPU, ret_ar_off, ret_addr);

        /* Block exit to callee. */
        emit_block_exit_ra(e, ra, wb4, call_target, insn_idx + 1, jit,
                           false, false);
        return 1;
    }

    case 6: { /* SI: J, BZ, BI0, BI1 */
        int nn = (insn >> 4) & 3;
        int m = (insn >> 6) & 3;

        if (nn == 0) {
            /* J: unconditional jump */
            int32_t offset = sign_extend(XT_OFFSET18(insn), 18);
            uint32_t target = next_pc + (uint32_t)offset + 1; /* +1 per ISA */
            emit_block_exit_ra(e, ra, wb4, target, insn_idx + 1, jit,
                               false, false);
            return 1;
        }

        if (nn == 1) {
            /* BZ: BEQZ/BNEZ/BLTZ/BGEZ */
            int32_t imm12 = sign_extend(XT_IMM12(insn), 12);
            uint32_t target = next_pc + (uint32_t)imm12 + 1; /* +1 per ISA */
            ra_load_ar(e, ra,RAX, wb4, s);
            emit_test_reg32(e, RAX, RAX);
            uint8_t cc;
            switch (m) {
            case 0: cc = CC_E; break;   /* BEQZ */
            case 1: cc = CC_NE; break;  /* BNEZ */
            case 2: cc = CC_S; break;   /* BLTZ (sign flag) */
            case 3: cc = CC_NS; break;  /* BGEZ */
            default: return 0;
            }
            jit_add_side_exit(e, ra, wb4, cc, target, insn_idx + 1,
                              sx, sx_count, jit);
            return 1;
        }

        if (nn == 2) {
            /* BI0: BEQI/BNEI/BLTI/BGEI with B4CONST table */
            static const int32_t b4c[16] = {
                -1, 1, 2, 3, 4, 5, 6, 7, 8, 10, 12, 16, 32, 64, 128, 256
            };
            int lr = XT_R(insn);
            int32_t offset8 = sign_extend(imm8, 8);
            uint32_t target = next_pc + (uint32_t)offset8 + 1; /* +1 per ISA */
            ra_load_ar(e, ra,RAX, wb4, s);
            emit_cmp_reg32_imm32(e, RAX, b4c[lr]);
            uint8_t cc;
            switch (m) {
            case 0: cc = CC_E; break;   /* BEQI */
            case 1: cc = CC_NE; break;  /* BNEI */
            case 2: cc = CC_L; break;   /* BLTI */
            case 3: cc = CC_GE; break;  /* BGEI */
            default: return 0;
            }
            jit_add_side_exit(e, ra, wb4, cc, target, insn_idx + 1,
                              sx, sx_count, jit);
            return 1;
        }

        if (nn == 3) {
            /* BI1: ENTRY, BF/BT, LOOP, BLTUI/BGEUI */
            if (m == 1) {
                int lr = XT_R(insn);
                if (lr == 0 || lr == 1) {
                    /* BF / BT */
                    int32_t offset8 = sign_extend(imm8, 8);
                    uint32_t target = next_pc + (uint32_t)offset8 + 1; /* +1 per ISA */
                    emit_load_cpu32(e, RBX, (int32_t)CPU_OFF_BR);
                    emit_test_reg32_imm32(e, RBX, (uint32_t)(1 << s));
                    /* BF: taken if bit NOT set (Z=1); BT: taken if set */
                    jit_add_side_exit(e, ra, wb4, lr == 0 ? CC_E : CC_NE,
                                      target, insn_idx + 1, sx, sx_count, jit);
                    return 1;
                }
                if (lr >= 8 && lr <= 10) {
                    /* LOOP establishes context for the instructions after
                     * it. End this block after publishing that context, so
                     * the next block is selected with the runtime loop
                     * variant and bound. Conditional forms branch directly
                     * to LEND when their count rejects the body. */
                    uint32_t loop_end = next_pc + (uint32_t)imm8 + 1u;
                    ra_load_ar(e, ra, RAX, wb4, s);
                    ra_flush(e, ra, wb4);
                    emit_store_cpu32_imm(e, (int32_t)CPU_OFF_LBEG, next_pc);
                    emit_store_cpu32_imm(e, (int32_t)CPU_OFF_LEND, loop_end);

                    int skip_body = -1;
                    if (lr == 9) {
                        emit_test_reg32(e, RAX, RAX); /* LOOPNEZ */
                        skip_body = emit_jcc_rel32(e, CC_E);
                    } else if (lr == 10) {
                        emit_cmp_reg32_imm32(e, RAX, 0); /* LOOPGTZ */
                        skip_body = emit_jcc_rel32(e, CC_LE);
                    }

                    emit_add_reg32_imm32(e, RAX, (uint32_t)-1);
                    emit_store_cpu32(e, RAX, (int32_t)CPU_OFF_LCOUNT);
                    emit_store_cpu32_imm(e, (int32_t)CPU_OFF_PC, next_pc);
                    /* The hook which entered this block was reached through
                     * the previous instruction's architectural PC write.
                     * LOOP's body is ordinary fallthrough, so do not let
                     * that stale edge escape across this context boundary. */
                    emit_store32_disp_imm(e, REG_CPU,
                                          (int32_t)CPU_OFF_PC_WRITTEN, 0);
                    emit_store32_disp_imm(e, REG_CPU,
                                          (int32_t)CPU_OFF_JIT_FALLTHROUGH, 1);
                    emit_acc_add(e, insn_idx + 1);
                    emit_jmp_to_epilogue(e, jit);

                    if (skip_body >= 0) {
                        emit_patch_rel32(e, skip_body);
                        emit_store_cpu32_imm(e, (int32_t)CPU_OFF_PC, loop_end);
                        emit_store32_disp_imm(e, REG_CPU,
                                              (int32_t)CPU_OFF_PC_WRITTEN, 1);
                        emit_acc_add(e, insn_idx + 1);
                        emit_jmp_to_epilogue(e, jit);
                    }
                    return 1;
                }
                return 0;
            }
            if (m == 2 || m == 3) {
                /* BLTUI / BGEUI */
                static const uint32_t b4cu[16] = {
                    32768, 65536, 2, 3, 4, 5, 6, 7, 8, 10, 12, 16, 32, 64, 128, 256
                };
                int lr = XT_R(insn);
                int32_t offset8 = sign_extend(imm8, 8);
                uint32_t target = next_pc + (uint32_t)offset8 + 1; /* +1 per ISA */
                ra_load_ar(e, ra,RAX, wb4, s);
                emit_cmp_reg32_imm32(e, RAX, (int32_t)b4cu[lr]);
                uint8_t cc = (m == 2) ? CC_B : CC_AE;
                jit_add_side_exit(e, ra, wb4, cc, target, insn_idx + 1,
                                  sx, sx_count, jit);
                return 1;
            }
            if (m == 0) {
                /* ENTRY: callee prologue — rotate window, set SP, guard overflow */
                int entry_s = XT_S(insn);
                uint32_t frame_size = (uint32_t)XT_IMM12(insn) << 3;

                /* Load PS → RAX; extract runtime CALLINC → RCX.  CALLINC is
                 * deliberately not part of the block key: a bare ENTRY is
                 * used by xthal_window_spill and can reach the same (PC, WB)
                 * with a different value than the one present at compile
                 * time. */
                emit_load_cpu32(e, RAX, (int32_t)CPU_OFF_PS);
                emit_mov_reg32_reg32(e, RCX, RAX);
                emit_shr_reg32_imm(e, RCX, 16);
                emit_and_reg32_imm32(e, RCX, 3);

                /* Hardware faults only if ENTRY crosses a live window (or a
                 * high source operand reaches one). Test that exact runtime
                 * prefix. The block-wide guard excludes ENTRY because using
                 * its compile-time CALLINC here would make block reuse both
                 * over-conservative and potentially unsafe. */
                int overflow_fb[8];
                int overflow_fb_count = 0;
                unsigned source_need = (unsigned)entry_s >> 2;
                emit_load_cpu32(e, RBX, (int32_t)CPU_OFF_WINDOWSTART);
                for (unsigned adjacent = 1; adjacent <= 3; adjacent++) {
                    int skip_test = -1;
                    if (source_need < adjacent) {
                        emit_cmp_reg32_imm32(e, RCX, (int32_t)adjacent);
                        skip_test = emit_jcc_rel32(e, CC_B);
                    }
                    emit_test_reg32_imm32(
                        e, RBX,
                        1u << ((((unsigned)wb4 >> 2) + adjacent) & 15u));
                    overflow_fb[overflow_fb_count++] =
                        emit_jcc_rel32(e, CC_NE);
                    if (skip_test >= 0)
                        emit_patch_rel32(e, skip_test);
                }

                /* Before guest vectors are ready, Flexe's compatibility path
                 * eagerly synthesizes spills for the callee's reachable
                 * windows. Preserve that behavior whenever another window is
                 * live. Once architectural vectors are active and mapped,
                 * unrelated caller frames may remain resident exactly as they
                 * do on hardware; the callee block will guard any a4-a15
                 * access that actually reaches them. */
                emit_mov_reg32_reg32(e, RDX, RBX);
                emit_and_reg32_imm32(e, RDX,
                                     (int32_t)~(1u << ((unsigned)wb4 >> 2)));
                emit_test_reg32(e, RDX, RDX);
                int no_other_windows = emit_jcc_rel32(e, CC_E);

                emit_load_cpu32(e, RAX,
                                (int32_t)CPU_OFF_REAL_WINDOW_VECTORS);
                emit_and_reg32_imm32(e, RAX, 0xFF);
                emit_test_reg32(e, RAX, RAX);
                overflow_fb[overflow_fb_count++] = emit_jcc_rel32(e, CC_E);

                emit_load_cpu32(e, RAX, (int32_t)CPU_OFF_PS);
                emit_and_reg32_imm32(e, RAX, (1u << 18) | (1u << 4));
                emit_cmp_reg32_imm32(e, RAX, 1u << 18); /* WOE && !EXCM */
                overflow_fb[overflow_fb_count++] = emit_jcc_rel32(e, CC_NE);

                emit_load_cpu32(e, RAX, (int32_t)CPU_OFF_VECBASE);
                emit_cmp_reg32_imm32(e, RAX,
                                     (int32_t)cpu->target->iram_start);
                overflow_fb[overflow_fb_count++] = emit_jcc_rel32(e, CC_B);
                emit_cmp_reg32_imm32(e, RAX,
                                     (int32_t)cpu->target->iram_end);
                overflow_fb[overflow_fb_count++] = emit_jcc_rel32(e, CC_AE);
                emit_mov_reg32_reg32(e, RCX, RAX);
                emit_shr_reg32_imm(e, RCX, 12);
                emit_pt_load(e, RCX); /* WindowOverflow4 at VECBASE + 0. */
                emit_test_reg64(e, RAX, RAX);
                overflow_fb[overflow_fb_count++] = emit_jcc_rel32(e, CC_E);
                emit_patch_rel32(e, no_other_windows);

                /* The readiness checks use both scratch registers, so reload
                 * the architectural value needed by the ENTRY body. */
                emit_load_cpu32(e, RAX, (int32_t)CPU_OFF_PS);
                emit_mov_reg32_reg32(e, RCX, RAX);
                emit_shr_reg32_imm(e, RCX, 16);
                emit_and_reg32_imm32(e, RCX, 3);

                /* Save old_wb → RBX */
                emit_load_cpu32(e, RBX, (int32_t)CPU_OFF_WINDOWBASE);

                /* FLUSH DIRTY REGS before windowbase changes */
                ra_flush(e, ra, wb4);

                /* Compute new SP: load current as (caller's ar[s]), subtract frame_size */
                /* entry_s is in caller's window (current wb4) */
                emit_load32_disp(e, RSI, REG_CPU, ar_offset(wb4, entry_s));
                emit_sub_reg32_imm32(e, RSI, (int32_t)frame_size);

                /* Compute new_wb = (old_wb + callinc) & 15 */
                emit_mov_reg32_reg32(e, RDX, RBX);
                emit_add_reg32(e, RDX, RCX);
                emit_and_reg32_imm32(e, RDX, 15);

                /* Write new SP to ar[(new_wb*4+1) & 63] */
                /* Compute index: new_wb*4+1 = RDX*4+1 */
                emit_mov_reg32_reg32(e, RDI, RDX);
                emit_shl_reg32_imm(e, RDI, 2);
                emit_add_reg32_imm32(e, RDI, 1);
                emit_and_reg32_imm32(e, RDI, 63);
                /* Store: cpu->ar[edi] = esi */
                emit_store32_sib(e, RSI, REG_CPU, RDI, (int32_t)CPU_OFF_AR);

                /* Store new_wb → WINDOWBASE */
                emit_store_cpu32(e, RDX, (int32_t)CPU_OFF_WINDOWBASE);

                /* ENTRY records how far this frame rotated. RETW needs this
                 * when a tail-call frame has an a0 whose high bits are zero. */
                emit_store8_index(e, RCX, REG_CPU, RDX,
                                  (int32_t)CPU_OFF_WINDOW_CALLSIZE);

                /* Set WS[new_wb]: mov eax,1; shl eax,cl; or [ws], eax */
                emit_mov_reg_imm32(e, RAX, 1);
                emit_mov_reg32_reg32(e, RCX, RDX);  /* cl = new_wb */
                emit_shl_reg32_cl(e, RAX);
                emit_or_mem32_reg(e, REG_CPU, (int32_t)CPU_OFF_WINDOWSTART, RAX);

                /* Update PS: OWB=old_wb, CALLINC untouched. Only CALLn/CALLXn
                 * write CALLINC; ENTRY leaving it alone is what lets
                 * xthal_window_spill walk the file with a run of bare ENTRYs
                 * after one call12. Must match the interpreter or the
                 * differential test catches it -- which is how this was
                 * found. */
                emit_load_cpu32(e, RAX, (int32_t)CPU_OFF_PS);
                emit_and_reg32_imm32(e, RAX, (int32_t)(~(0xFu << 8)));
                emit_mov_reg32_reg32(e, RCX, RBX);  /* old_wb */
                emit_shl_reg32_imm(e, RCX, 8);
                emit_or_reg32(e, RAX, RCX);
                emit_store_cpu32(e, RAX, (int32_t)CPU_OFF_PS);

                /* ENTRY changes the register-window context on an ordinary
                 * fallthrough. End the native run at that architectural
                 * boundary so xtensa_step_impl() can refresh its derived
                 * window state, then use the private fallthrough marker to
                 * select a block under the new WINDOWBASE without notifying
                 * firmware observers. Directly chaining across ENTRY made
                 * the JIT's result depend on whether its callee body happened
                 * to be compiled already. */
                emit_store_cpu32_imm(e, (int32_t)CPU_OFF_PC, pc + 3);
                emit_store32_disp_imm(e, REG_CPU,
                                      (int32_t)CPU_OFF_PC_WRITTEN, 0);
                emit_store32_disp_imm(e, REG_CPU,
                                      (int32_t)CPU_OFF_JIT_FALLTHROUGH, 1);
                emit_acc_add(e, insn_idx + 1);
                emit_jmp_to_epilogue(e, jit);

                /* A real ENTRY collision is an architectural control-flow
                 * transition, so enter the guest's vector without decoding
                 * ENTRY a second time. Pre-vector and synthetic compatibility
                 * states still resume at the exact instruction in C. */
                for (int i = 0; i < overflow_fb_count; i++)
                    emit_patch_rel32(e, overflow_fb[i]);
                /* Dirty bits deliberately survive the main-path ra_flush(),
                 * so this emits the same valid writeback without storing
                 * host registers that were never loaded on the fallback. */
                ra_flush(e, ra, wb4);
                emit_mov_reg_imm32(e, RAX, pc);
                emit_mov_reg_imm32(e, RBX, 0);
                emit_call_cpu3(e,
                    (void *)(uintptr_t)jit_entry_overflow_helper, RAX, RBX);
                emit_test_reg32(e, RAX, RAX);
                int legacy_overflow = emit_jcc_rel32(e, CC_E);
                emit_acc_add(e, insn_idx + 1);
                emit_jmp_to_epilogue(e, jit);

                emit_patch_rel32(e, legacy_overflow);
                emit_store_cpu32_imm(e, (int32_t)CPU_OFF_PC, pc);
                emit_acc_add(e, insn_idx);  /* ENTRY itself didn't run */
                emit_jmp_to_epilogue(e, jit);
                return 1;
            }
        }
        return 0;
    } /* end SI */

    case 7: { /* B: RRI8 conditional branches */
        int32_t offset = sign_extend(imm8, 8);
        uint32_t target = next_pc + (uint32_t)offset + 1; /* +1 per ISA */
        ra_load_ar(e, ra,RAX, wb4, s);
        ra_load_ar(e, ra,RBX, wb4, t);

        uint8_t cc;
        int is_bit_test = 0;
        switch (r) {
        case 0: /* BNONE: (as & at) == 0 */
            emit_test_reg32(e, RAX, RBX);
            cc = CC_E; break;
        case 1: /* BEQ */
            emit_cmp_reg32(e, RAX, RBX);
            cc = CC_E; break;
        case 2: /* BLT (signed) */
            emit_cmp_reg32(e, RAX, RBX);
            cc = CC_L; break;
        case 3: /* BLTU (unsigned) */
            emit_cmp_reg32(e, RAX, RBX);
            cc = CC_B; break;
        case 4: /* BALL: (~as & at) == 0 */
            emit_mov_reg32_reg32(e, RCX, RAX);
            /* not ecx */
            emit_not_reg32(e, RCX);
            emit_test_reg32(e, RCX, RBX);
            cc = CC_E; break;
        case 5: /* BBC: !(as & (1 << (at & 31))) */
            emit_mov_reg32_reg32(e, RCX, RBX);
            emit_and_reg32_imm32(e, RCX, 31);
#ifdef JIT_ARCH_ARM64
            /* W9 = 1 << bit; TST as, W9 → Z=1 iff bit clear */
            emit_bt_mask(e, RCX);
            emit_test_reg32(e, RAX, ARM64_SCRATCH);
#else
            /* bt eax, ecx */
            emit8(e, 0x0F); emit8(e, 0xA3); emit8(e, modrm(3, RCX, RAX));
#endif
            cc = JIT_CC_BIT_CLEAR;
            is_bit_test = 1; break;
        case 6: case 7: { /* BBCI */
            int bit = t | ((r & 1) << 4);
#ifdef JIT_ARCH_ARM64
            emit_test_reg32_imm32(e, RAX, 1u << bit);
#else
            /* bt eax, imm8 */
            emit8(e, 0x0F); emit8(e, 0xBA); emit8(e, modrm(3, 4, RAX)); emit8(e, (uint8_t)bit);
#endif
            cc = JIT_CC_BIT_CLEAR;
            is_bit_test = 1; break;
        }
        case 8: /* BANY: (as & at) != 0 */
            emit_test_reg32(e, RAX, RBX);
            cc = CC_NE; break;
        case 9: /* BNE */
            emit_cmp_reg32(e, RAX, RBX);
            cc = CC_NE; break;
        case 10: /* BGE (signed) */
            emit_cmp_reg32(e, RAX, RBX);
            cc = CC_GE; break;
        case 11: /* BGEU (unsigned) */
            emit_cmp_reg32(e, RAX, RBX);
            cc = CC_AE; break;
        case 12: /* BNALL: (~as & at) != 0 */
            emit_mov_reg32_reg32(e, RCX, RAX);
            emit_not_reg32(e, RCX);
            emit_test_reg32(e, RCX, RBX);
            cc = CC_NE; break;
        case 13: /* BBS: (as & (1 << (at & 31))) != 0 */
            emit_mov_reg32_reg32(e, RCX, RBX);
            emit_and_reg32_imm32(e, RCX, 31);
#ifdef JIT_ARCH_ARM64
            emit_bt_mask(e, RCX);
            emit_test_reg32(e, RAX, ARM64_SCRATCH);
#else
            emit8(e, 0x0F); emit8(e, 0xA3); emit8(e, modrm(3, RCX, RAX));
#endif
            cc = JIT_CC_BIT_SET;
            is_bit_test = 1; break;
        case 14: case 15: { /* BBSI */
            int bit = t | ((r & 1) << 4);
#ifdef JIT_ARCH_ARM64
            emit_test_reg32_imm32(e, RAX, 1u << bit);
#else
            emit8(e, 0x0F); emit8(e, 0xBA); emit8(e, modrm(3, 4, RAX)); emit8(e, (uint8_t)bit);
#endif
            cc = JIT_CC_BIT_SET;
            is_bit_test = 1; break;
        }
        default: return 0;
        }
        (void)is_bit_test;

        jit_add_side_exit(e, ra, wb4, cc, target, insn_idx + 1,
                          sx, sx_count, jit);
        return 1;
    } /* end B */

    default:
        return 0;
    }

    /* RETW / RETW.N handler — reached via goto from RETW and RETW.N cases */
    if (0) {
compile_retw: ;
        /* 1. Load a0 directly (spilled, not in regalloc) */
        emit_load32_disp(e, RAX, REG_CPU, ar_offset(wb4, 0));

        /* 2. Extract nn = a0[31:30] */
        emit_mov_reg32_reg32(e, RCX, RAX);
        emit_shr_reg32_imm(e, RCX, 30);
        emit_and_reg32_imm32(e, RCX, 3);

        /* Tail-called frames do not encode their creation callsize in a0.
         * The interpreter resolves those through window_callsize[]; leave
         * this uncommon case to it instead of rotating by zero. */
        emit_test_reg32(e, RCX, RCX);
        int callsize_fb = emit_jcc_rel32(e, CC_E);

        /* 3. Compute ret_wb = (windowbase - nn) & 15. RDX is the
         * third integer argument register on both supported hosts. */
        emit_load_cpu32(e, RDX, (int32_t)CPU_OFF_WINDOWBASE);
        emit_sub_reg32(e, RDX, RCX);
        emit_and_reg32_imm32(e, RDX, 15);  /* RDX = ret_wb */

        /* 4. Compute return_pc = (a0 & 0x3FFFFFFF), in the fourth
         * integer argument register for the dynamic-target lookup. */
        emit_and_reg32_imm32(e, RAX, 0x3FFFFFFF);
        emit_or_reg32_imm32(e, RAX, (int32_t)(pc & 0xC0000000u));
        emit_mov_reg32_reg32(e, JIT_DYNAMIC_PC_REG, RAX);

        /* 5. Underflow guard: check WS[ret_wb], fallback if clear. */
        emit_load_cpu32(e, RSI, (int32_t)CPU_OFF_WINDOWSTART);
        emit_bt_reg_reg(e, RSI, RDX);  /* test bit ret_wb of WS */
        int fill_fb = emit_jcc_rel32(e, JIT_CC_BIT_CLEAR);  /* bit clear → need fill */

        /* 6. Flush dirty regs BEFORE window rotation */
        ra_flush(e, ra, wb4);

        /* 7. Clear WS[current_wb] */
        emit_load_cpu32(e, RDI, (int32_t)CPU_OFF_WINDOWBASE);
        emit_btr_reg_reg(e, RSI, RDI);
        emit_store_cpu32(e, RSI, (int32_t)CPU_OFF_WINDOWSTART);

        /* 8. Store ret_wb → WINDOWBASE */
        emit_store_cpu32(e, RDX, (int32_t)CPU_OFF_WINDOWBASE);

        /* 9. Store return_pc → cpu->pc, exit with insn_count. RETW does
         * not change PS.OWB; that field belongs to exception/window traps. */
        emit_store_cpu32(e, JIT_DYNAMIC_PC_REG, (int32_t)CPU_OFF_PC);
        emit_store32_disp_imm(e, REG_CPU, (int32_t)CPU_OFF_PC_WRITTEN, 1);
        emit_acc_add(e, insn_idx + 1);
        /* RETW's target is dynamic. Resolve it against the same exact
         * (PC, windowbase, loop-context) table as the C dispatcher and enter
         * the target's guarded chain entry when it is already compiled. A
         * loop-bounded source must still return through C so LEND semantics
         * remain visible there. */
        if (jit->cur_lv == 0u && !jit->no_chain)
            emit_dynamic_chain_or_epilogue(e, jit);
        else
            emit_jmp_to_epilogue(e, jit);

        /* Missing caller window: take the architectural underflow exception
         * directly, but leave synthetic/legacy fills to the interpreter. */
        emit_patch_rel32(e, fill_fb);
        ra_flush(e, ra, wb4);
        emit_mov_reg_imm32(e, RAX, pc);
        emit_mov_reg_imm32(e, RBX, 0);
        emit_call_cpu3(e,
            (void *)(uintptr_t)jit_retw_underflow_helper, RAX, RBX);
        emit_test_reg32(e, RAX, RAX);
        int legacy_fill = emit_jcc_rel32(e, CC_E);
        emit_acc_add(e, insn_idx + 1);
        emit_jmp_to_epilogue(e, jit);

        /* Dirty bits survive the main-path ra_flush(), allowing these side
         * exits to write back exactly the guest registers touched by the
         * prefix. The fill path already flushed before calling the helper;
         * emitting the same stores twice is harmless on its cold fallback. */
        emit_patch_rel32(e, legacy_fill);
        emit_patch_rel32(e, callsize_fb);
        ra_flush(e, ra, wb4);
        emit_store_cpu32_imm(e, (int32_t)CPU_OFF_PC, pc);
        emit_acc_add(e, insn_idx);  /* RETW itself didn't run */
        emit_jmp_to_epilogue(e, jit);
        return 1;
    }

    return 0; /* unreachable */
}

/* Jump to shared epilogue stub */
static void emit_jmp_to_epilogue(emit_t *e, jit_state_t *jit) {
    emit_jmp_rel32_to(e, jit->epilogue_stub);
}

/* Call the exact dynamic-target resolver while the block's native frame is
 * still live, then tail-jump to the returned chain entry. Callee-saved guest
 * registers survive the helper; x86's caller-saved allocated registers need
 * the same four-register save used by the memory slow paths. */
static void emit_dynamic_chain_or_epilogue(emit_t *e, jit_state_t *jit) {
#ifdef JIT_ARCH_ARM64
    emit_mov_reg_reg(e, RCX, REG_CPU); /* X1 = cpu */
    emit_mov_reg_imm64(e, RAX, (uint64_t)(uintptr_t)jit); /* X0 = jit */
    emit_mov_reg_imm64(e, ARM64_SCRATCH,
                       (uint64_t)(uintptr_t)jit_dynamic_chain_lookup);
    emit_call_reg(e, ARM64_SCRATCH);
#else
    emit_push(e, R8); emit_push(e, R9); emit_push(e, R10); emit_push(e, R11);
    emit_mov_reg_imm64(e, RDI, (uint64_t)(uintptr_t)jit);
    emit_mov_reg_reg(e, RSI, REG_CPU);
    emit_mov_reg_imm64(e, RAX,
                       (uint64_t)(uintptr_t)jit_dynamic_chain_lookup);
    emit_call_reg(e, RAX);
    emit_pop(e, R11); emit_pop(e, R10); emit_pop(e, R9); emit_pop(e, R8);
#endif

    emit_test_reg64(e, RAX, RAX);
    int miss = emit_jcc_rel32(e, CC_E);
#ifdef JIT_ARCH_ARM64
    emit32(e, 0xD61F0000u | ((uint32_t)(RAX & 31) << 5)); /* BR X0 */
#else
    emit8(e, 0xFF);
    emit8(e, modrm(3, 4, RAX)); /* JMP RAX */
#endif
    emit_patch_rel32(e, miss);
    emit_jmp_to_epilogue(e, jit);
}

/* Publish and resolve a runtime control-flow destination while the source
 * block's native frame is still live. All indirect transfers whose windowbase
 * stays fixed share this exit; RETW publishes its rotated window separately. */
static void emit_dynamic_block_exit_ra(emit_t *e, regalloc_t *ra, int wb4,
                                       int pc_reg, int insn_count,
                                       jit_state_t *jit, bool allow_chain) {
    ra_flush(e, ra, wb4);
    emit_store_cpu32(e, pc_reg, (int32_t)CPU_OFF_PC);
    emit_store32_disp_imm(e, REG_CPU, (int32_t)CPU_OFF_PC_WRITTEN, 1);
    emit_store32_disp_imm(e, REG_CPU,
                          (int32_t)CPU_OFF_JIT_FALLTHROUGH, 0);
    emit_acc_add(e, insn_count);

    if (allow_chain && jit->cur_lv == 0u && !jit->no_chain) {
        emit_mov_reg_imm32(e, JIT_DYNAMIC_WB_REG, (uint32_t)(wb4 / 4));
        emit_dynamic_chain_or_epilogue(e, jit);
    } else {
        emit_jmp_to_epilogue(e, jit);
    }
}

/* Emit a side-exit stub body (no ra flush — done inline at the branch).
 * Accumulates insn_count into RAX (chained runs accumulate) and sets
 * _pc_written so the interpreter's hook gate re-dispatches compiled
 * code on the very next step. */
static void emit_side_exit_body(emit_t *e, regalloc_t *ra, int wb4,
                                const side_exit_t *sx, jit_state_t *jit) {
    emit_patch_rel32(e, sx->patch_site);
    if (ra->defer_flush) ra_flush(e, ra, wb4);
    emit_store_cpu32_imm(e, (int32_t)CPU_OFF_PC, sx->target_pc);
    emit_store32_disp_imm(e, REG_CPU, (int32_t)CPU_OFF_PC_WRITTEN, 1);
    emit_store32_disp_imm(e, REG_CPU,
                          (int32_t)CPU_OFF_JIT_FALLTHROUGH, 0);
    emit_acc_add(e, sx->insn_count);

    uint8_t *chain_site = e->ptr;
    emit_jmp_to_epilogue(e, jit);
    jit_chain_record(jit, sx->target_pc, sx->target_wb, chain_site);
}

/* Emit the block exit sequence WITH register allocation:
 * 1. Flush dirty regs
 * 2. Store exit PC (if known) + mark _pc_written
 * 3. Accumulate return value (chained runs keep a running total in RAX)
 * 4. Record chain slot (if static target) and jmp to epilogue */
/* Close a zero-overhead loop's back-edge in native code.
 *
 * A block covering a whole LOOP body otherwise pays a full dispatcher
 * round-trip per iteration: return to jit_pc_hook, decrement LCOUNT there,
 * re-hash the PC and call back in. Loop bodies compilers emit are typically a
 * handful of instructions, so that dispatch dominates the work. Jump straight
 * back to the block's own chain entry instead, which re-checks the chain cap
 * so timers, preemption and the batch budget stay live.
 *
 * Only correct when the block starts at LBEG: a block covering just the tail
 * of a body must still go through the hook, because its entry is not where
 * the loop resumes.
 *
 * LBEG and LEND are re-read and compared every iteration rather than trusted
 * from compile time. The block cache is keyed on (pc, windowbase) and not on
 * the loop context, and the body may itself contain a WSR to LBEG/LEND, so
 * the compile-time loop is not guaranteed to be the live one. Either check
 * failing simply falls out to the hook, which handles the general case.
 */
/* Compare a 32-bit field of the CPU struct against an immediate. x86 can do
 * that against memory directly; ARM64 has to load it into a register first,
 * so callers must not rely on RAX surviving. */
static inline void emit_cmp_cpu32_imm(emit_t *e, int32_t off, uint32_t imm) {
#ifdef JIT_ARCH_ARM64
    emit_load_cpu32(e, RAX, off);
    emit_cmp_reg32_imm32(e, RAX, imm);
#else
    emit_cmp32_disp_imm(e, REG_CPU, off, imm);
#endif
}

/* Whether any instruction in the block can change the loop registers.
 *
 * The native back-edge re-reads LBEG and LEND from the CPU struct every
 * iteration, because the body is allowed to WSR them and the block cache does
 * not key on their values. Almost no body does: a compiler emits LOOP for a
 * counted loop and never touches the registers again. When the block provably
 * cannot, those two loads and their compares are dead work on the hottest
 * path there is, and the check can be made once on entry instead.
 *
 * Only WSR and XSR reach the loop registers (op0=0/op1=3, op2=1 and op2=6
 * respectively, with the SR number in bits 15:8), and RSR cannot write. Any
 * instruction that is not one of those is answered no; anything unrecognised
 * would have failed to compile and so cannot be in the block at all. */
static bool jit_block_writes_loop_sr(const jit_scan_t *scan) {
    for (int i = 0; i < scan->count; i++) {
        if (scan->ilens[i] != 3) continue;      /* narrow forms cannot WSR */
        uint32_t insn = scan->insns[i];
        if ((insn & 0xF) != 0) continue;        /* not QRST */
        if (((insn >> 16) & 0xF) != 3) continue;/* not RST3 */
        uint32_t op2 = (insn >> 20) & 0xF;
        if (op2 != 1 && op2 != 6) continue;     /* not WSR, not XSR */
        uint32_t sr = (insn >> 8) & 0xFF;
        if (sr == XT_SR_LBEG || sr == XT_SR_LEND || sr == XT_SR_LCOUNT)
            return true;
    }
    return false;
}

/* Whether a block gets the native back-edge. Kept in one place so the
 * verifier can bound its reference run the same way the block behaves. */
static bool jit_block_self_loops(const xtensa_cpu_t *cpu,
                                 const jit_scan_t *scan, uint32_t pc) {
    return scan->ends_at_lend && pc == cpu->lbeg;
}

static void emit_loop_backedge_exit(emit_t *e, regalloc_t *ra, int wb4,
                                    uint32_t lbeg, uint32_t lend,
                                    int insn_count, jit_state_t *jit,
                                    uint8_t *loop_entry, bool recheck_sr) {
    /* No flush here. The block preloaded its guest registers at the chain
     * entry and they stay resident for the whole loop; only a path that
     * actually leaves the body writes them back. Flushing every iteration
     * meant storing the allocated registers and reloading them immediately
     * on re-entry, which on a short body was a sizeable share of the work. */
    emit_load_cpu32(e, RCX, (int32_t)CPU_OFF_LCOUNT);
    emit_cmp_reg32_imm32(e, RCX, 0);
    int done = emit_jcc_rel32(e, CC_E);
    /* LBEG/LEND only need re-reading if the body can rewrite them; when it
     * cannot, the caller has already checked them once on entry. */
    int other_lend = -1, other_lbeg = -1;
    if (recheck_sr) {
        emit_cmp_cpu32_imm(e, (int32_t)CPU_OFF_LEND, lend);
        other_lend = emit_jcc_rel32(e, CC_NE);
        emit_cmp_cpu32_imm(e, (int32_t)CPU_OFF_LBEG, lbeg);
        other_lbeg = emit_jcc_rel32(e, CC_NE);
    }

    emit_add_reg32_imm32(e, RCX, (uint32_t)-1);
    emit_store_cpu32(e, RCX, (int32_t)CPU_OFF_LCOUNT);
    /* PC and _pc_written are not published per iteration: nothing between
     * here and an exit reads them, and every exit sets them itself. */
    emit_acc_add(e, insn_count);
    emit_jmp_rel32_to(e, loop_entry);

    /* Loop finished, or this is not the loop the block was compiled for:
     * exit exactly as a plain loop-end block would, and let jit_pc_hook
     * decide what the arrival at LEND means. */
    emit_patch_rel32(e, done);
    if (other_lend >= 0) emit_patch_rel32(e, other_lend);
    if (other_lbeg >= 0) emit_patch_rel32(e, other_lbeg);
    ra_flush(e, ra, wb4);
    emit_store_cpu32_imm(e, (int32_t)CPU_OFF_PC, lend);
    emit_store32_disp_imm(e, REG_CPU, (int32_t)CPU_OFF_PC_WRITTEN, 1);
    emit_store32_disp_imm(e, REG_CPU,
                          (int32_t)CPU_OFF_JIT_FALLTHROUGH, 0);
    emit_store32_disp_imm(e, REG_CPU, (int32_t)CPU_OFF_LOOP_EXIT, 1);
    emit_acc_add(e, insn_count);
    emit_jmp_to_epilogue(e, jit);
}

static void emit_block_exit_ra(emit_t *e, regalloc_t *ra, int wb4,
                               uint32_t exit_pc, int insn_count,
                               jit_state_t *jit, bool loop_end_exit,
                               bool accelerator_fallthrough) {
    /* Flush dirty regs to memory */
    ra_flush(e, ra, wb4);

    if (exit_pc != 0) {
        emit_store_cpu32_imm(e, (int32_t)CPU_OFF_PC, exit_pc);
        emit_store32_disp_imm(e, REG_CPU, (int32_t)CPU_OFF_PC_WRITTEN,
                              accelerator_fallthrough ? 0u : 1u);
        emit_store32_disp_imm(e, REG_CPU,
                              (int32_t)CPU_OFF_JIT_FALLTHROUGH,
                              accelerator_fallthrough ? 1u : 0u);
        /* Flag a fall-through onto LEND so jit_pc_hook can tell a genuine
         * back-edge from a side exit that merely branches there. This must
         * not ride on _pc_written: clearing that would also close the hook
         * gate for any ROM or firmware stub sitting at the exit PC. */
        if (loop_end_exit)
            emit_store32_disp_imm(e, REG_CPU, (int32_t)CPU_OFF_LOOP_EXIT, 1);
    }
    emit_acc_add(e, insn_count);

    /* Record chain slot for static targets. Never chain a loop-body exit:
     * a native jump straight into a block compiled at LEND would bypass
     * jit_pc_hook entirely, and with it the lcount decrement and the branch
     * back to LBEG -- the loop would run once and fall out. */
    uint8_t *chain_site = e->ptr;
    emit_jmp_to_epilogue(e, jit);
    /* Emit the default epilogue jump before asking for a chain patch. If the
     * target is already compiled, jit_chain_record() rewrites this site
     * immediately; recording first let the default jump overwrite its patch. */
    if (exit_pc != 0 && jit && !loop_end_exit)
        jit_chain_record(jit, exit_pc, (uint32_t)(wb4 / 4), chain_site);
}

/* (Legacy emit_block_exit removed — all exits go through emit_block_exit_ra) */

/* Patch a recorded chain-slot jump site to target `target`.
 * x86: jmp_site points at the 0xE9 opcode byte; rel32 follows.
 * ARM64: jmp_site points at a 4-byte B instruction; rewrite the imm26.
 * Caller holds the W^X write window; icache is invalidated here. */
static void jit_patch_chain_site(uint8_t *jmp_site, uint8_t *target) {
#ifdef JIT_ARCH_ARM64
    int64_t byte_delta = (int64_t)(target - jmp_site);
    uint32_t insn = arm64_encode_b((int32_t)(byte_delta / 4));
    memcpy(jmp_site, &insn, 4);
    jit_icache_invalidate(jmp_site, 4);
#else
    int32_t rel = (int32_t)(target - (jmp_site + 5));
    memcpy(jmp_site + 1, &rel, 4);
#endif
}

/* Chain newly compiled block: patch any pending sites that target (pc, wb) */
/* Chaining is recorded and resolved for the unbounded variant only. A chain
 * site is patched to whichever block later compiles at its target, and there
 * is no way to tell from the site which variant the jump will be executed
 * under -- so the loop-bounded variant is simply never a chain target. */
static void jit_chain_new_block(jit_state_t *jit, uint32_t pc, uint32_t wb,
                                uint32_t lv, uint8_t *entry_ptr) {
    /* Only the unbounded variant may satisfy a pending chain site. A site
     * records "jump here once something compiles at this PC", with no way to
     * say which variant the jump will execute under -- patching it to a
     * loop-bounded block would enter a body that stops at some other loop's
     * LEND. */
    if (lv != 0u) return;
    uint32_t idx = jit_pend_key(pc, wb);
    chain_pending_t *p = &jit->pend[idx];
    if (p->n == 0u || p->pc != pc || p->windowbase != (uint8_t)wb)
        return;
    for (uint32_t i = 0; i < p->n; i++) {
        jit_patch_chain_site(p->site[i], entry_ptr);
        jit->stats.chains_patched++;
    }
    p->n = 0;
}

/* Record a block exit's jump site for later chaining.
 * If the target is already compiled, patch immediately (we're inside the
 * compile-time W^X window). Otherwise pend it for jit_chain_new_block.
 * Also appends to jit->dt[] when set (descent target collection). */
static void jit_chain_record(jit_state_t *jit, uint32_t target_pc,
                             uint32_t target_wb, uint8_t *jmp_site) {
    /* A loop-bounded block neither chains out nor is chained to. Its
     * successor inside the same body must also stop at LEND, and a chain
     * site cannot say which variant it will run under, so linking either
     * direction would splice in a block that runs straight through LEND. */
    if (jit->cur_lv != 0u) return;

    /* Differential verification is deliberately block-local. A native chain
     * can span a scheduling or timer boundary which the instruction-by-
     * instruction reference observes inside its replay window. The resulting
     * paths are both valid at their respective boundaries but are no longer a
     * comparison of one basic block from identical external state.
     *
     * The native loop back-edge is deliberately *not* suppressed: it stays
     * inside one block, and fn()'s return value says exactly how many guest
     * instructions it covered, so the reference run can replay it. Normal
     * stock-ROM and compute gates exercise cross-block chaining. */
    if (jit->no_chain) return;
    if (jit->dt && jit->dt_count < JIT_MAX_BLOCK_INSNS * 2) {
        jit->dt[jit->dt_count][0] = target_pc;
        jit->dt[jit->dt_count][1] = target_wb;
        jit->dt_count++;
    }

    jit_block_t *tb = jit_lookup(jit, target_pc, target_wb, 0u);
    if (tb && tb->chain_entry) {
        jit_patch_chain_site(jmp_site, (uint8_t *)tb->chain_entry);
        jit->stats.chains_patched++;
        return;
    }

    uint32_t idx = jit_pend_key(target_pc, target_wb);
    chain_pending_t *p = &jit->pend[idx];
    if (p->n == 0u || p->pc != target_pc ||
        p->windowbase != (uint8_t)target_wb) {
        p->pc = target_pc;
        p->windowbase = (uint8_t)target_wb;
        p->n = 0;
    }
    if (p->n < CHAIN_PENDING_MAX)
        p->site[p->n++] = jmp_site;
    /* else: full — chain opportunity dropped, exit still works via epilogue */
}

/* Compile a block and return the function pointer */
static jit_block_fn jit_compile_block(jit_state_t *jit, xtensa_cpu_t *cpu,
                                      uint32_t pc, jit_scan_t *scan) {
    static int no_chain = -1;
    if (__builtin_expect(no_chain < 0, 0))
        no_chain = getenv("FLEXE_JIT_NOCHAIN") != NULL;
    jit->no_chain = no_chain || jit->verify;

    /* Check code cache space (worst case: ~512 bytes per guest instruction for ENTRY/RETW) */
    size_t needed = (size_t)scan->count * 512 + 512;
    if (jit->code_size + needed > jit->code_capacity) {
        /* Cache full: stop compiling new blocks. Everything already in the
         * cache (blocks, chains) keeps working; unpatched exits just return
         * to the dispatcher. Flushing instead would thrash hot blocks. */
        jit->compile_disabled = true;
        return NULL;
    }

    uint8_t *code_start = jit->code_cache + jit->code_size;
    emit_t e;
    jit_wx_write_begin();
    emit_init(&e, code_start, jit->code_capacity - jit->code_size);

    /* Prologue: save callee-saved registers. */
#ifdef JIT_ARCH_ARM64
    /* stp x19,x20 / x21,x22 / x23,x24 / x25,x26 / x27,x28 / x29,x30 —
     * 6 pairs, 96 bytes, keeps SP 16-byte aligned for C calls in slow
     * paths. X29/X30 saved because BLR in slow paths clobbers LR;
     * X27 is the guest-insn accumulator (REG_ACC). */
    emit32(&e, 0xA9BF53F3u);  /* stp x19, x20, [sp, #-16]! */
    emit32(&e, 0xA9BF5BF5u);  /* stp x21, x22, [sp, #-16]! */
    emit32(&e, 0xA9BF63F7u);  /* stp x23, x24, [sp, #-16]! */
    emit32(&e, 0xA9BF6BF9u);  /* stp x25, x26, [sp, #-16]! */
    emit32(&e, 0xA9BF73FBu);  /* stp x27, x28, [sp, #-16]! */
    emit32(&e, 0xA9BF7BFDu);  /* stp x29, x30, [sp, #-16]! */
    /* x0 = cpu pointer (AAPCS64 first arg) */
    emit_mov_reg_reg(&e, REG_CPU, RAX);  /* x26 = cpu */
#else
    /* 6 pushes + return address = 7 slots = 56 bytes → RSP % 16 = 8.
     * sub rsp,8 to realign to 16 before any C calls (mem_read/write slow paths). */
    emit_push(&e, RBX);
    emit_push(&e, RBP);
    emit_push(&e, R15);
    emit_push(&e, R14);
    emit_push(&e, R13);
    emit_push(&e, R12);
    emit_sub_reg64_imm32(&e, RSP, 8);

    /* rdi = cpu pointer (System V ABI first arg) */
    emit_mov_reg_reg(&e, REG_CPU, RDI);  /* r15 = cpu */
#endif

    /* Load mem pointer */
    emit_load64_disp(&e, REG_MEM, REG_CPU, (int32_t)CPU_OFF_MEM);

    /* C entry: zero the guest-insn accumulator. Chained blocks arrive
     * with REG_ACC already accumulated from predecessor blocks. */
    emit_acc_zero(&e);
    emit_store_cpu32_imm(&e, (int32_t)CPU_OFF_JIT_TIME_PREFIX, 0u);
    emit_store_cpu32_imm(&e, (int32_t)CPU_OFF_JIT_TIME_ACCOUNTED, 0u);
#ifdef JIT_ARCH_ARM64
    emit_load32_disp(&e, REG_CHAIN_LIMIT, REG_CPU,
                     (int32_t)CPU_OFF_JIT_CHAIN_LIMIT);
#endif

    /* Windowbase * 4 — compile-time constant per block */
    int wb4 = (int)(cpu->windowbase * 4);

    /* Chain entry point: chained blocks jump here (stack already has
     * callee-saved regs, REG_CPU=cpu, REG_MEM=mem, and the guest-instruction
     * accumulator carries all predecessor work). */
    int c_entry = emit_jmp_rel32(&e); /* the dispatcher checked the limit */
    emit_fwd_barrier(&e);   /* chained blocks enter here */
    uint8_t *chain_entry = e.ptr;

    /* A chained predecessor may have consumed the complete scheduler/timer
     * horizon. Check the next whole block before any of its entry guards:
     * the register-window collision guard below can itself take a precise
     * guest exception, so placing the cap after it let that instruction run
     * one step beyond the caller's batch. */
    int entry_cap_ok = emit_acc_cap_jcc(&e, (unsigned)scan->count);
    emit_jmp_to_epilogue(&e, jit);
    emit_patch_rel32(&e, entry_cap_ok);
    emit_patch_rel32(&e, c_entry);
    emit_fwd_barrier(&e);

    /* Native blocks address the physical AR file directly, so they must test
     * register-window collisions before touching an aliased high register.
     * Determine the highest adjacent window this block's actual operands
     * reach. A block confined to a0-a3 needs no check; a block reaching a4-a7
     * checks WB+1, and so on. If the first instruction is itself the faulting
     * access, take the architectural exception here and enter the arbitrary
     * guest vector directly. A later fault still resumes in the interpreter,
     * which preserves every prefix side effect before raising at the precise
     * PC. This guard is at the chain entry as well as the C entry:
     * CALL8/CALLX8 commonly reaches a compiled callee without returning to
     * the dispatcher.
     *
     * The guard is deliberately per block rather than an eager spill.  A
     * block that only uses a0-a3 is allowed by the ISA to leave the collision
     * untouched, while the interpreter's operand check identifies the first
     * instruction that really crosses the boundary.  Collisions occur only
     * when the 64-register ring wraps, so this slow path is cold. */
    unsigned window_need = 0;
    unsigned head_window_need = 0;
    bool writes_ps = false;
    for (int i = 0; i < scan->count; i++) {
        /* ENTRY depends on runtime PS.CALLINC and has a dedicated dynamic
         * guard in its emitter. Specializing the block-wide mask from the
         * compile-time value would make reuse at another CALLINC incorrect. */
        bool is_entry = scan->ilens[i] == 3 &&
                        XT_OP0(scan->insns[i]) == 6 &&
                        XT_N(scan->insns[i]) == 3 &&
                        XT_M(scan->insns[i]) == 0;
        unsigned need = is_entry ? 0u :
                        xtensa_window_operand_need(cpu, scan->insns[i],
                                                   scan->ilens[i]);
        if (i == 0) head_window_need = need;
        if (need > window_need) window_need = need;
        if (scan->ilens[i] == 3 && XT_OP0(scan->insns[i]) == 0 &&
            XT_OP1(scan->insns[i]) == 3 && XT_OP2(scan->insns[i]) == 1 &&
            XT_SR_NUM(scan->insns[i]) == XT_SR_PS)
            writes_ps = true;
    }
    int window_collision = -1;
    if (window_need > 0) {
        const uint32_t w = (uint32_t)wb4 >> 2;
        uint32_t collision_mask = 0;
        for (unsigned adjacent = 1; adjacent <= window_need; adjacent++)
            collision_mask |= 1u << ((w + adjacent) & 15u);

        int window_safe[1];
        int window_safe_count = 0;
        /* A mid-block WSR PS can enable WOE before a later high-register
         * access. In that rare case, a live collision always falls back so
         * the interpreter can test PS at the precise instruction. */
        if (!writes_ps) {
            emit_load_cpu32(&e, RAX, (int32_t)CPU_OFF_PS);
            emit_and_reg32_imm32(&e, RAX, (1u << 18) | (1u << 4));
            emit_cmp_reg32_imm32(&e, RAX, 1u << 18); /* WOE && !EXCM */
            window_safe[window_safe_count++] = emit_jcc_rel32(&e, CC_NE);
        }
        emit_load_cpu32(&e, RAX, (int32_t)CPU_OFF_WINDOWSTART);
        emit_test_reg32_imm32(&e, RAX, collision_mask);
        window_collision = emit_jcc_rel32(&e, CC_NE);
        for (int i = 0; i < window_safe_count; i++)
            emit_patch_rel32(&e, window_safe[i]);
    }

    /* Register allocator: lazy load — regs are loaded from ar[] on first
     * use, so blocks only pay for the guest regs they actually touch. */
    regalloc_t ra;
    ra_init(&ra, scan);

    /* A block that closes its own loop back-edge natively runs its body many
     * times per entry, and lazy loading made every iteration reload the
     * registers it touches and write them all back at the edge -- a pure
     * round trip through memory for values that were already in host
     * registers. Load them once here and let them stay resident for the
     * whole loop instead. Every path out of the body (side exit, loop end,
     * chain cap) flushes what is dirty, and nothing in between reads
     * cpu->ar: the memory slow path takes only (mem, addr, val), and no
     * peripheral model touches guest registers. */
    const bool self_loop = jit_block_self_loops(cpu, scan, pc);
    /* Whether the back-edge has to re-read LBEG/LEND on every iteration, or
     * whether one check on entry is enough because the body cannot write
     * them. */
    const bool recheck_sr = self_loop && jit_block_writes_loop_sr(scan);
    ra.defer_flush = self_loop ? 1u : 0u;
    int sr_bail[2];
    int sr_bail_count = 0;
    if (self_loop) {
        for (int i = 0; i < RA_COUNT; i++) {
            if (ra.greg[i] < 0) continue;
            emit_load32_disp(&e, RA_HOST[i], REG_CPU,
                             ar_offset(wb4, ra.greg[i]));
            ra.loaded |= (uint8_t)(1u << i);
        }

        if (!recheck_sr) {
            /* The live loop must be the one this block was compiled for.
             * Entering under a different loop whose LEND falls elsewhere in
             * the body would run the back-edge against the wrong bounds, so
             * check once here and hand such an entry back to the
             * interpreter having executed nothing. */
            emit_cmp_cpu32_imm(&e, (int32_t)CPU_OFF_LEND, cpu->lend);
            sr_bail[sr_bail_count++] = emit_jcc_rel32(&e, CC_NE);
            emit_cmp_cpu32_imm(&e, (int32_t)CPU_OFF_LBEG, cpu->lbeg);
            sr_bail[sr_bail_count++] = emit_jcc_rel32(&e, CC_NE);
        }
    }

    /* Loop entry: the native back-edge lands here, past the preload. */
    emit_fwd_barrier(&e);   /* the native back-edge enters here */
    uint8_t *loop_entry = e.ptr;

    /* Native self-loop back-edges re-enter below the external entry check so
     * resident guest registers stay in host registers. Recheck their horizon
     * here on every iteration. The failing exit must flush those registers;
     * which ones are dirty is only known once the body is emitted, so it is
     * deferred to a stub after the body. */
    int cap_fail = -1;
    if (self_loop) {
        int cap_ok = emit_acc_cap_jcc(&e, (unsigned)scan->count);
        cap_fail = emit_jmp_rel32(&e);
        emit_patch_rel32(&e, cap_ok);
    }

    /* Deferred side exits for conditional branches */
    side_exit_t sx[JIT_MAX_BLOCK_INSNS];
    int sx_count = 0;

    /* Deferred interrupt-poll exits.  They are kept out of the hot body so
     * the common path pays only a byte load, test and predicted-not-taken
     * branch. */
    irq_exit_t ix[JIT_MAX_BLOCK_INSNS];
    int ix_count = 0;

    /* Compile each instruction */
    int last_compiled = 0;
    for (int i = 0; i < scan->count; i++) {
        uint32_t next_pc = (i + 1 < scan->count) ? scan->pcs[i + 1] : scan->end_pc;
        int ok = jit_compile_insn(&e, cpu, wb4, scan->insns[i], scan->ilens[i],
                                  scan->pcs[i], next_pc, i, &ra, jit,
                                  sx, &sx_count);
        if (!ok) {
            if (i == 0) { jit_wx_write_end(code_start, 0); return NULL; }
            /* End block before this instruction */
            emit_block_exit_ra(&e, &ra, wb4, scan->pcs[i], i, jit,
                               false, true);
            last_compiled = i;
            break;
        }
        last_compiled = i + 1;

        /* A native block may only continue past an instruction while no
         * interrupt-state change is waiting to be observed. Terminators
         * emit their exit inline and cannot reach a checkpoint here. Every
         * other instruction needs one, including the final fallthrough: that
         * exit may be patched directly to a compiled successor, so treating
         * it as an implicit dispatcher boundary can defer an IRQ across an
         * entire native chain. */
        int cls = classify_for_jit(scan->insns[i], scan->ilens[i]);
        if (cls != 1)
            jit_add_irq_checkpoint(&e, &ra, next_pc, i + 1,
                                   ix, &ix_count);
    }

    /* If last instruction wasn't a terminator, add fallthrough exit.
     * cls 3 (conditional branch) also falls through to scan->end_pc. */
    if (last_compiled == scan->count) {
        int last_cls = classify_for_jit(scan->insns[scan->count - 1], scan->ilens[scan->count - 1]);
        if (last_cls == 0 || last_cls == 3) {
            if (self_loop)
                emit_loop_backedge_exit(&e, &ra, wb4, cpu->lbeg, cpu->lend,
                                        scan->count, jit, loop_entry,
                                        recheck_sr);
            else
                emit_block_exit_ra(&e, &ra, wb4, scan->end_pc, scan->count,
                                   jit, scan->ends_at_lend, true);
        }
    }

    /* Entered under a loop this block was not compiled for. Nothing has run
     * and nothing is dirty -- the registers still hold what the preload read
     * -- so just leave the PC where it was and let the interpreter take it. */
    if (sr_bail_count) {
        for (int k = 0; k < sr_bail_count; k++)
            emit_patch_rel32(&e, sr_bail[k]);
        emit_store_cpu32_imm(&e, (int32_t)CPU_OFF_PC, pc);
        emit_store32_disp_imm(&e, REG_CPU, (int32_t)CPU_OFF_PC_WRITTEN, 1);
        emit_jmp_to_epilogue(&e, jit);
    }

    /* Chain cap reached with the loop still running: write the resident
     * registers back, leave the PC at the body head, and hand control to the
     * dispatcher so timers and preemption get their turn. */
    if (cap_fail >= 0) {
        emit_patch_rel32(&e, cap_fail);
        ra_flush(&e, &ra, wb4);
        emit_store_cpu32_imm(&e, (int32_t)CPU_OFF_PC, pc);
        emit_store32_disp_imm(&e, REG_CPU, (int32_t)CPU_OFF_PC_WRITTEN, 1);
        emit_jmp_to_epilogue(&e, jit);
    }

    /* Emit the deferred side-exit stubs (targets of the in-body jcc's) */
    for (int k = 0; k < sx_count; k++) {
        if (sx[k].target_pc == pc) {
            /* Self-target (loop back-edge to this block's own head): the
             * exit pc never changes and _pc_written is already set from
             * the interpreted branch that first got us here, so the full
             * stub's stores are dead work. Emit just the accounting + jump. */
            emit_patch_rel32(&e, sx[k].patch_site);
            if (ra.defer_flush) ra_flush(&e, &ra, wb4);
            emit_acc_add(&e, sx[k].insn_count);
            uint8_t *chain_site = e.ptr;
            emit_jmp_to_epilogue(&e, jit);
            jit_chain_record(jit, sx[k].target_pc, sx[k].target_wb,
                             chain_site);
        } else {
            emit_side_exit_body(&e, &ra, wb4, &sx[k], jit);
        }
    }

    /* Return at the precise instruction boundary where irq_check became
     * observable.  Ordinary blocks flush only values written by that prefix.
     * A native self-loop must flush the complete final dirty set: on its
     * second and later iterations, values written later in the previous
     * iteration remain resident in the preloaded host registers. */
    for (int k = 0; k < ix_count; k++) {
        emit_patch_rel32(&e, ix[k].patch_site);
        uint8_t dirty = ra.defer_flush ? ra.dirty : ix[k].dirty;
        ra_flush_mask(&e, &ra, wb4, dirty);
        emit_store_cpu32_imm(&e, (int32_t)CPU_OFF_PC, ix[k].next_pc);
        emit_store32_disp_imm(&e, REG_CPU,
                              (int32_t)CPU_OFF_PC_WRITTEN, 1);
        emit_acc_add(&e, ix[k].insn_count);
        emit_jmp_to_epilogue(&e, jit);
    }

    /* Keep the uncommon register-window transition out of the hot block
     * layout. The prologue's single collision branch lands here only when a
     * live aliased window exists; ordinary execution falls straight into the
     * register allocator and body above. */
    if (window_collision >= 0) {
        emit_patch_rel32(&e, window_collision);
        if (head_window_need > 0u) {
            /* Ask the CPU model whether the head instruction is the precise
             * fault. A collision first reached later in the block makes the
             * helper decline and retains the interpreter's prefix effects. */
            emit_mov_reg_imm32(&e, RAX, pc);
            emit_mov_reg_imm32(&e, RBX, head_window_need);
            emit_call_cpu3(
                &e, (void *)(uintptr_t)xtensa_try_window_overflow_exception,
                RAX, RBX);
            emit_test_reg32(&e, RAX, RAX);
            int exact_fallback = emit_jcc_rel32(&e, CC_E);
            emit_acc_add(&e, 1);
            emit_jmp_to_epilogue(&e, jit);
            emit_patch_rel32(&e, exact_fallback);
        }
        /* The helper declines later faults, legacy mode, disabled WOE and
         * unavailable guest vectors without mutation. */
        emit_store_cpu32_imm(&e, (int32_t)CPU_OFF_PC, pc);
        emit_store32_disp_imm(&e, REG_CPU,
                              (int32_t)CPU_OFF_PC_WRITTEN, 1);
        emit_jmp_to_epilogue(&e, jit);
    }

    if (!emit_ok(&e)) { jit_wx_write_end(code_start, 0); return NULL; }

    jit->code_size += emit_size(&e);
    jit->stats.blocks_compiled++;
    jit->last_chain_entry = chain_entry;

    /* FLEXE_JIT_DUMP=<dir> writes each block's machine code to
     * <dir>/blk_<pc>.bin, for `objdump -D -b binary -m i386:x86-64`. Reading
     * the emitted code is the only way to judge its quality; the hex in
     * FLEXE_JIT_DEBUG is word-swapped for eyeballing, not for a disassembler. */
    {
        static const char *dump_dir = (const char *)-1;
        if (__builtin_expect(dump_dir == (const char *)-1, 0))
            dump_dir = getenv("FLEXE_JIT_DUMP");
        if (__builtin_expect(dump_dir != NULL, 0)) {
            char path[512];
            snprintf(path, sizeof path, "%s/blk_%08X.bin", dump_dir, pc);
            FILE *f = fopen(path, "wb");
            if (f) {
                fwrite(code_start, 1, emit_size(&e), f);
                fclose(f);
            }
        }
    }

    static int dbg_jit = -1;
    if (__builtin_expect(dbg_jit < 0, 0))
        dbg_jit = getenv("FLEXE_JIT_DEBUG") != NULL;
    if (__builtin_expect(dbg_jit, 0)) {
        fprintf(stderr, "[JIT] compile pc=0x%08X wb=%d insns=%d size=%zu host=%p cache=%p\n",
                pc, cpu->windowbase, scan->count, emit_size(&e),
                (void *)code_start, (void *)jit->code_cache);
        for (size_t bi = 0; bi < emit_size(&e); bi += 4)
            fprintf(stderr, "      +%03zx: %02x%02x%02x%02x\n", bi,
                    code_start[bi+3], code_start[bi+2], code_start[bi+1], code_start[bi]);
    }

    /* Patch any pending chain sites that target this block.
     * Chain sites jump to chain_entry (past prologue), not code_start.
     * NOTE: still inside the W^X write window — chain patches mutate
     * previously-emitted code in the cache. */
    jit_chain_new_block(jit, pc, cpu->windowbase,
                        jit_loop_variant(cpu, pc), chain_entry);

    jit_wx_write_end(code_start, emit_size(&e));
    return (jit_block_fn)code_start;
}


/* ===== Public API ===== */

/* Emit the shared epilogue stub: restore callee-saved regs saved by the
 * block prologue, then return to the C caller (jit_pc_hook). Return value
 * (block insn count) is already in RAX/X0. */
static void jit_emit_epilogue_stub(emit_t *e) {
#ifdef JIT_ARCH_ARM64
    /* Return value: guest-insn accumulator X27 → W0 (before restore). */
    emit_mov_reg32_reg32(e, RAX, REG_ACC);
    emit32(e, 0xA8C17BFDu);  /* ldp x29, x30, [sp], #16 */
    emit32(e, 0xA8C173FBu);  /* ldp x27, x28, [sp], #16 */
    emit32(e, 0xA8C16BF9u);  /* ldp x25, x26, [sp], #16 */
    emit32(e, 0xA8C163F7u);  /* ldp x23, x24, [sp], #16 */
    emit32(e, 0xA8C15BF5u);  /* ldp x21, x22, [sp], #16 */
    emit32(e, 0xA8C153F3u);  /* ldp x19, x20, [sp], #16 */
    emit_ret(e);
#else
    /* Return value: guest-insn accumulator cpu->jit_acc → EAX. Must happen
     * while REG_CPU is still live, i.e. before the pops below. */
    emit_load_cpu32(e, RAX, (int32_t)CPU_OFF_JIT_ACC);
    /* Matches prologue: 6 pushes + sub rsp,8 → add rsp,8 + 6 pops + ret. */
    emit_add_reg64_imm32(e, RSP, 8);
    emit_pop(e, R12);
    emit_pop(e, R13);
    emit_pop(e, R14);
    emit_pop(e, R15);
    emit_pop(e, RBP);
    emit_pop(e, RBX);
    emit_ret(e);
#endif
}

jit_state_t *jit_init(void) {
    jit_state_t *jit = calloc(1, sizeof(jit_state_t));
    if (!jit) return NULL;

    /* mmap executable code cache */
#if defined(JIT_NEEDS_WX)
    jit->code_cache = mmap(NULL, JIT_CODE_CACHE_SIZE,
                           PROT_READ | PROT_WRITE | PROT_EXEC,
                           MAP_PRIVATE | MAP_ANONYMOUS | MAP_JIT, -1, 0);
#else
    jit->code_cache = mmap(NULL, JIT_CODE_CACHE_SIZE,
                           PROT_READ | PROT_WRITE | PROT_EXEC,
                           MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
#endif
    if (jit->code_cache == MAP_FAILED) {
        free(jit);
        return NULL;
    }
    jit->code_capacity = JIT_CODE_CACHE_SIZE;
    jit->code_size = 0;

    /* Emit shared epilogue stub at the start of the code cache. */
    jit_wx_write_begin();
    emit_t stub_e;
    emit_init(&stub_e, jit->code_cache, 64);
    jit->epilogue_stub = stub_e.ptr;
    jit_emit_epilogue_stub(&stub_e);
    jit->code_size = emit_size(&stub_e);
    jit_wx_write_end(jit->code_cache, jit->code_size);

    static int dbg_init = -1;
    if (dbg_init < 0) dbg_init = getenv("FLEXE_JIT_DEBUG") != NULL;
    if (dbg_init)
        fprintf(stderr, "[JIT] Initialized: %u MB code cache, %u-entry hash table, epilogue at +0\n",
                JIT_CODE_CACHE_SIZE / (1024 * 1024), JIT_HASH_SIZE);

    return jit;
}

/* Set a bit in the JIT bitmap for a compiled block PC */
static void jit_bitmap_set(jit_state_t *jit, uint32_t pc) {
    uint32_t idx = (pc >> 2) & (HOOK_BITMAP_BITS - 1);
    jit->jit_bitmap[idx / 64] |= (1ULL << (idx & 63));
}


/* ===== Differential block verification =====
 *
 * Runs a compiled block, undoes everything it did, re-runs the identical
 * guest instructions through the interpreter, and compares. The interpreter
 * is the reference, so execution continues from *its* state -- a wrong block
 * is reported rather than allowed to corrupt the run, which means a firmware
 * image can be taken all the way to completion under verification and every
 * bad block along the way gets named.
 *
 * Only architectural state is compared. ccount and cycle_count are excluded
 * on purpose: the two engines account for a block's cost differently by
 * design (the hook adds block_insns - 1 for a native block), and that is not
 * a miscompile.
 */
#define MEM_JOURNAL_MAX_COMPARE 1024

typedef struct {
    uint32_t ar[64];
    uint32_t pc, sar, ps, lbeg, lend, lcount, windowbase, windowstart;
    uint32_t expstate, threadptr, fcr, fsr, f64r_lo, f64r_hi, f64s, cpenable;
    uint16_t br;
} jit_arch_state_t;

static void jit_arch_capture(const xtensa_cpu_t *cpu, jit_arch_state_t *st) {
    memcpy(st->ar, cpu->ar, sizeof st->ar);
    st->pc = cpu->pc;             st->sar = cpu->sar;
    st->ps = cpu->ps;             st->lbeg = cpu->lbeg;
    st->lend = cpu->lend;         st->lcount = cpu->lcount;
    st->windowbase = cpu->windowbase;
    st->windowstart = cpu->windowstart;
    st->expstate = cpu->expstate;   st->threadptr = cpu->threadptr;
    st->fcr = cpu->fcr;             st->fsr = cpu->fsr;
    st->f64r_lo = cpu->f64r_lo;     st->f64r_hi = cpu->f64r_hi;
    st->f64s = cpu->f64s;
    st->cpenable = cpu->cpenable;
    st->br = cpu->br;
}

/* Print the guest instructions of a block that miscompiled. A block address
 * alone leaves the next step -- finding out which instruction it was -- to a
 * disassembler and a load-address calculation, and stock ROMs have no symbols
 * to make that easy. Printed once per block. */
static void jit_report_block_source(const xtensa_cpu_t *cpu, uint32_t pc) {
    if (!cpu) return;
    char line[128];
    uint32_t at = pc;
    for (int i = 0; i < 24; i++) {
        int len = xtensa_disasm(cpu, at, line, sizeof line);
        if (len <= 0) break;
        fprintf(stderr, "[jit-verify]   %08X: %s\n", at, line);
        at += (uint32_t)len;
    }
}

static int jit_arch_report(const jit_arch_state_t *ref,
                           const jit_arch_state_t *got, uint32_t pc) {
    int diffs = 0;
    for (int i = 0; i < 64; i++) {
        if (ref->ar[i] != got->ar[i]) {
            fprintf(stderr, "[jit-verify] block %08X: ar[%d] interp=%08X "
                    "jit=%08X\n", pc, i, ref->ar[i], got->ar[i]);
            diffs++;
        }
    }
#define JV_CMP(field, fmt) \
    if (ref->field != got->field) { \
        fprintf(stderr, "[jit-verify] block %08X: " #field \
                " interp=" fmt " jit=" fmt "\n", pc, ref->field, got->field); \
        diffs++; \
    }
    JV_CMP(pc, "%08X") JV_CMP(sar, "%u") JV_CMP(ps, "%08X")
    JV_CMP(lbeg, "%08X") JV_CMP(lend, "%08X") JV_CMP(lcount, "%u")
    JV_CMP(windowbase, "%u") JV_CMP(windowstart, "%04X")
    JV_CMP(expstate, "%08X") JV_CMP(threadptr, "%08X")
    JV_CMP(fcr, "%08X") JV_CMP(fsr, "%08X")
    JV_CMP(f64r_lo, "%08X") JV_CMP(f64r_hi, "%08X") JV_CMP(f64s, "%08X")
    JV_CMP(cpenable, "%08X")
#undef JV_CMP
    if (ref->br != got->br) {
        fprintf(stderr, "[jit-verify] block %08X: br interp=%04X jit=%04X\n",
                pc, ref->br, got->br);
        diffs++;
    }
    return diffs;
}

/* Apply the post-block bookkeeping the fast path performs, so the state the
 * verifier compares is the state the rest of the emulator would see. */
static void jit_apply_block_exit(xtensa_cpu_t *cpu) {
    uint32_t loop_exit = cpu->jit_loop_exit;
    cpu->jit_loop_exit = 0;
    if (loop_exit && cpu->lcount > 0 && cpu->pc == cpu->lend) {
        cpu->lcount--;
        cpu->pc = cpu->lbeg;
        cpu->_pc_written = 1;
    }
}

/* The native block runs *first* and is then undone, which is only possible
 * because verification compiles stores through mem_write*_journaled(). Its
 * returned instruction count bounds the interpreter replay exactly. */
static int jit_run_block_verified(jit_state_t *jit, xtensa_cpu_t *cpu,
                                  uint32_t pc, jit_block_fn fn) {
    xtensa_cpu_t before = *cpu;

    mem_journal_begin();
    int n_jit = fn(cpu);
    if (n_jit > 0) jit_apply_block_exit(cpu);
    int unsafe = g_mem_journal_unsafe;
    int nwrites = g_mem_journal_count;
    mem_journal_pause();

    if (n_jit <= 0) {
        mem_journal_end();
        return n_jit;
    }
    /* MMIO in the window: the block cannot be undone, because reading a
     * device register to save it is itself a side effect. Keep the native
     * result and count a skip. */
    if (unsafe || nwrites > MEM_JOURNAL_MAX_COMPARE) {
        jit->verify_skipped++;
        jit->verify_skip_mmio++;
        mem_journal_end();
        return n_jit;
    }

    jit_arch_state_t jit_state;
    jit_arch_capture(cpu, &jit_state);

    /* What the block left at every address it touched, and what was there
     * before, so an address only the interpreter writes can be compared too. */
    uint32_t waddr[MEM_JOURNAL_MAX_COMPARE];
    uint32_t wjit[MEM_JOURNAL_MAX_COMPARE];
    int wn = nwrites;
    for (int i = 0; i < wn; i++) {
        waddr[i] = g_mem_journal[i].addr;
        wjit[i] = mem_read32(cpu->mem, waddr[i]);
    }
    mem_journal_rollback(cpu->mem);
    mem_journal_end();
    *cpu = before;

    /* Reference run: the same guest instructions, interpreted. Journalled as
     * well, so a store the block *failed* to make is caught too. */
    mem_journal_begin();
    /* A stub emulates a whole guest function in a single dispatch, so it
     * costs one instruction of the reference run's budget while standing in
     * for many. Exact service-hook addresses cannot occur inside a translated
     * block, but either side of a verified replay may reach one after the
     * block exits. Such runs cover different ground for the same instruction
     * budget, so skip rather than report a mismatch caused by stub counting. */
    uint64_t stubs_before = jit->verify_stub_hits;
    uint64_t irqs_before = g_xtensa_irq_dispatched;
    jit->verify_active = true;
    for (int i = 0; i < n_jit && cpu->running; i++)
        xtensa_step(cpu);
    jit->verify_active = false;
    bool ref_used_stub = jit->verify_stub_hits != stubs_before;
    int iwrites = g_mem_journal_count;
    int ionly[MEM_JOURNAL_MAX_COMPARE];
    int in = iwrites < MEM_JOURNAL_MAX_COMPARE ? iwrites
                                               : MEM_JOURNAL_MAX_COMPARE;
    for (int i = 0; i < in; i++)
        ionly[i] = i;
    mem_journal_pause();

    /* An interrupt or exception taken by the reference run is not a
     * miscompile: a native block defers interrupts to its exit, while
     * xtensa_step() checks after every instruction. */
    if (ref_used_stub || cpu->exception ||
        g_xtensa_irq_dispatched != irqs_before ||
        (XT_PS_EXCM(cpu->ps) && !XT_PS_EXCM(before.ps))) {
        jit->verify_skipped++;
        if (ref_used_stub) jit->verify_skip_stub++;
        else if (g_xtensa_irq_dispatched != irqs_before) jit->verify_skip_irq++;
        else jit->verify_skip_exc++;
        mem_journal_end();
        cpu->ccount = before.ccount;
        cpu->cycle_count = before.cycle_count;
        cpu->insn_count = before.insn_count;
        return n_jit;
    }

    jit_arch_state_t interp_state;
    jit_arch_capture(cpu, &interp_state);

    jit->verify_blocks++;
    int diffs = jit_arch_report(&interp_state, &jit_state, pc);
    for (int i = 0; i < wn; i++) {
        uint32_t got = mem_read32(cpu->mem, waddr[i]);
        if (got != wjit[i]) {
            fprintf(stderr, "[jit-verify] block %08X: mem[%08X] interp=%08X "
                    "jit=%08X\n", pc, waddr[i], got, wjit[i]);
            diffs++;
        }
    }
    /* Addresses only the reference touched: the block left them untouched, so
     * its value is whatever was there before. */
    for (int k = 0; k < in; k++) {
        uint32_t addr = g_mem_journal[ionly[k]].addr;
        bool seen = false;
        for (int i = 0; i < wn; i++)
            if (waddr[i] == addr) { seen = true; break; }
        if (seen) continue;
        uint32_t got = mem_read32(cpu->mem, addr);
        uint32_t was = g_mem_journal[ionly[k]].old;
        if (got != was) {
            fprintf(stderr, "[jit-verify] block %08X: mem[%08X] interp=%08X "
                    "jit=%08X (block never wrote it)\n", pc, addr, got, was);
            diffs++;
        }
    }
    mem_journal_end();
    if (diffs > 0) {
        jit->verify_mismatches++;
        /* Name the instructions once per bad block, not once per report. */
        static uint32_t last_reported = 0xFFFFFFFFu;
        if (pc != last_reported) {
            last_reported = pc;
            jit_report_block_source(cpu, pc);
        }
    }

    /* Continue from the reference state: it is by definition correct, so a
     * verification run of a whole firmware image stays on the rails and
     * reports every bad block instead of derailing at the first. Cycle
     * accounting is left to the caller, which adds n_jit - 1 on top of the
     * step that dispatched here. */
    cpu->ccount = before.ccount;
    cpu->cycle_count = before.cycle_count;
    cpu->insn_count = before.insn_count;
    return n_jit;
}

/* Continue hot counting from metadata the dispatcher already found. Keeping
 * this separate lets the miss path reuse its exact way-table match instead of
 * entering jit_get_block() and probing the same set a second time. */
static jit_block_fn jit_consider_block(jit_state_t *jit, xtensa_cpu_t *cpu,
                                       uint32_t pc, uint32_t wb,
                                       jit_block_t *block);

/* Compute one native chain's event horizon before entering generated code.
 * A block remains the smallest interruptible JIT unit, but no successor may
 * begin after this limit. The wrap-safe timer distance matches the CPU timer
 * cache, and zero native_span_room means a direct/single-step caller with no
 * external batch boundary. */
static uint32_t jit_chain_limit(const xtensa_cpu_t *cpu) {
    if (cpu->irq_check)
        return 0u;

    uint32_t limit = JIT_CHAIN_CAP;
    if (cpu->native_span_room != 0u && cpu->native_span_room < limit)
        limit = cpu->native_span_room;

    if (cpu->next_timer_event != UINT32_MAX) {
        uint32_t distance = cpu->next_timer_event - cpu->ccount;
        if ((int32_t)distance <= 0)
            return 0u;
        if (distance < limit)
            limit = distance;
    }
    return limit;
}

/* JIT pc_hook: called by the interpreter for every bitmap-marked PC.
 * Direct hash lookup (no JIT bitmap check) — O(1) with one memory access.
 * Flow: check JIT hash → if hit, run block; if miss, forward to ROM stubs. */
static int jit_pc_hook(xtensa_cpu_t *cpu, uint32_t pc, void *ctx) {
    jit_state_t *jit = ctx;
    const bool accelerator_fallthrough = cpu->jit_fallthrough_dispatch != 0;
    jit->stats.hook_calls++;

    /* Inside a verification re-run: the interpreter is the reference, so it
     * must not dispatch back into the code being checked. ROM stubs stay
     * live -- they are part of the semantics being compared. */
    if (__builtin_expect(jit->verify_active, 0)) {
        if (jit->original_hook && !accelerator_fallthrough) {
            /* Only a stub that actually handled the call counts. The hook
             * fires at every bitmap-marked PC, and the bitmap is the merged
             * one, so most of those dispatches are just JIT block entries
             * being forwarded and mean nothing here. */
            int r = jit->original_hook(cpu, pc, jit->original_hook_ctx);
            if (r > 0) jit->verify_stub_hits++;
            return r;
        }
        return 0;
    }

    /* Exact service addresses can never contain translated guest code. Skip
     * JIT metadata entirely for them: this preserves ordinary ROM translation
     * without making high-frequency ROM calls pay a hash lookup. A bitmap bit
     * is deliberately insufficient here because it aliases unrelated PCs. */
    bool original_hook_maybe = true;
    if (jit->orig_bitmap) {
        uint32_t idx = (pc >> 2) & (HOOK_BITMAP_BITS - 1);
        original_hook_maybe =
            ((jit->orig_bitmap[idx / 64] >> (idx & 63)) & 1u) != 0u;
    }
    if (original_hook_maybe && cpu->pc_hook_contains &&
        cpu->pc_hook_contains(pc, cpu->pc_hook_contains_ctx)) {
        if (jit->original_hook && !accelerator_fallthrough)
            return jit->original_hook(cpu, pc, jit->original_hook_ctx);
        return 0;
    }

    /* Addresses outside the target's translation profile remain on the
     * original hook/interpreter path without paying for a hash probe. */
    if (__builtin_expect(!jit_pc_is_candidate(cpu, pc), 0)) {
        if (jit->original_hook && !accelerator_fallthrough)
            return jit->original_hook(cpu, pc, jit->original_hook_ctx);
        return 0;
    }

    /* Direct hash table probe for firmware-space PCs */
    uint32_t wb = cpu->windowbase;
    uint32_t lv = jit_loop_variant(cpu, pc);
    jit_block_t *set = jit_set_of(jit, pc, wb, lv);
    jit_block_t *b = set;
    jit_block_t *known = b;
    /* Way scan. A hit is overwhelmingly in way 0 because a compiled block is
     * only displaced within its set when every way holds compiled code, so the
     * common case is one compare. */
    if (__builtin_expect(!(b->code &&
                           jit_block_matches(b, pc, wb, lv)), 0)) {
        b = NULL;
        known = NULL;
        for (unsigned w = 0; w < JIT_WAYS; w++) {
            jit_block_t *candidate = &set[w];
            if (jit_block_matches(candidate, pc, wb, lv)) {
                known = candidate;
                if (candidate->code)
                    b = candidate;
                break;
            }
        }
    }

    jit_block_fn fn = NULL;
    if (__builtin_expect(b != NULL, 1)) {
        /* The loop-variant key already keeps a block compiled outside a loop
         * from being reused inside one. What it cannot express is a block
         * bounded at one loop's LEND being reached under a *different* loop
         * whose LEND falls inside it -- both are variant 1. Rare enough to
         * be worth an interpreter round-trip rather than a third slot, and
         * it costs one predicted-not-taken test on lcount, which is zero
         * whenever no loop is running. An unbounded block may not even end at
         * LEND: only a bounded one takes the back-edge there. */
        if (__builtin_expect(cpu->lcount != 0, 0) &&
            cpu->lend > pc && cpu->lend < b->end_pc + (lv ? 0u : 1u)) {
            fn = NULL;
            jit->stats.loop_bound_rejects++;
        } else
            fn = (jit_block_fn)b->code;
    } else if (known) {
        /* The way scan already found this exact cold or uncompileable key. */
        if (!(known->flags & JIT_BLK_UNCOMPILABLE))
            fn = jit_consider_block(jit, cpu, pc, wb, known);
    } else {
        /* New hash key — create metadata, then hot-count it. */
        fn = jit_get_block(jit, cpu, pc);
    }

    if (fn) {
        /* A block which does not fit is left to the interpreter. */
        if (!b) b = known ? known : jit_lookup(jit, pc, wb, lv);
        uint32_t limit = jit_chain_limit(cpu);
        if (!b || b->guest_insns > limit) fn = NULL;

        /* Code outside a zero-overhead loop can branch back into its body
         * while the loop is live: libgcc's __divdf3 does. A chain would enter
         * the unbounded variant there and run through LEND without taking the
         * back-edge, so run this block alone and select each successor here.
         * LCOUNT is rarely nonzero outside a loop body. */
        cpu->jit_chain_limit = lv == 0u && cpu->lcount != 0u ? 0u : limit;
    }

    if (fn) {
        jit->execution_depth++;
        int block_insns = __builtin_expect(jit->verify, 0)
                        ? jit_run_block_verified(jit, cpu, pc, fn)
                        : fn(cpu);
        jit->execution_depth--;
        if (jit->invalidate_pending)
            jit_flush(jit);

        if (block_insns > 0) {
            /* Apply the zero-overhead loop back-edge. Only a fall-through
             * onto LEND closes the loop; a side exit that branches there is
             * a break out of it and must not consume an iteration.
             * jit_run_block_verified() has already done this for its own
             * comparison, so skip it there. */
            if (!jit->verify) jit_apply_block_exit(cpu);

            /* Slow MMIO paths publish the exact native prefix before calling
             * a device model. Charge only the remainder here; the enclosing
             * interpreter dispatch adds the final instruction below us. */
            uint32_t accounted = cpu->jit_time_accounted;
            cpu->jit_time_accounted = 0u;
            cpu->jit_time_prefix = 0u;
            uint32_t before_dispatch = (uint32_t)(block_insns - 1);
            if (accounted > before_dispatch)
                accounted = before_dispatch;
            uint32_t remaining = before_dispatch - accounted;
            cpu->ccount += remaining;
            cpu->cycle_count += (uint64_t)remaining;

            jit->stats.blocks_executed++;
            jit->stats.insns_jitted += (uint64_t)block_insns;

            /* Grow the chain: hot-count the block's exit target. After a
             * few visits it compiles and this block's exit gets patched
             * to jump straight into it. Without this, compilation only
             * triggers on jit_run's batch sampling and chains never form. */
            uint32_t npc = cpu->pc;
            if (__builtin_expect(jit_pc_is_candidate(cpu, npc), 1))
                jit_get_block(jit, cpu, npc);

            return block_insns; /* Handled; expose exact guest work */
        }
    }

    /* Accelerator fallthrough is an internal dispatch point, not an
     * architectural branch/call. A firmware observer may intentionally be
     * registered at both sides of the split; forwarding here would present
     * an extra edge that the guest never took. */
    if (jit->original_hook && !accelerator_fallthrough) {
        return jit->original_hook(cpu, pc, jit->original_hook_ctx);
    }

    return 0;
}

static void jit_code_invalidate(void *ctx, uint32_t addr, size_t len) {
    (void)addr;
    (void)len;
    jit_flush(ctx);
}

/* Install JIT as a pc_hook, chaining with the existing hook */
void jit_install_hook(jit_state_t *jit, xtensa_cpu_t *cpu) {
    if (!jit || !cpu) return;
    if (!jit_target_supported(cpu->target)) {
        fprintf(stderr,
                "[jit] %s native translation is not validated; using the interpreter\n",
                cpu->target ? cpu->target->display_name : "unknown-target");
        return;
    }
    /* Save the original hook */
    jit->original_hook = cpu->pc_hook;
    jit->original_hook_ctx = cpu->pc_hook_ctx;

    /* Swap in the merged hook bitmap (ROM bits | JIT bits). Done once —
     * both cores share firmware code, so one merged copy serves all. */
    if (!jit->merged_bitmap) {
        jit->orig_bitmap = (const uint64_t *)cpu->pc_hook_bitmap;
        jit->merged_bitmap = malloc(HOOK_BITMAP_WORDS * sizeof(uint64_t));
        if (jit->merged_bitmap) {
            if (jit->orig_bitmap)
                memcpy(jit->merged_bitmap, jit->orig_bitmap,
                       HOOK_BITMAP_WORDS * sizeof(uint64_t));
            else
                memset(jit->merged_bitmap, 0, HOOK_BITMAP_WORDS * sizeof(uint64_t));
        }
    }
    if (jit->merged_bitmap)
        cpu->pc_hook_bitmap = jit->merged_bitmap;

    /* Install JIT hook */
    cpu->pc_hook = jit_pc_hook;
    cpu->pc_hook_ctx = jit;
    cpu->accelerated_blocks = true;
    cpu->record_branch_targets = true;
    cpu->code_invalidate = jit_code_invalidate;
    cpu->code_invalidate_ctx = jit;
    jit->mem = cpu->mem;
    xtensa_code_watch_attach(cpu);

    /* The bitmap stays the same — JIT bits are added on top of ROM stub bits.
     * The interpreter's bitmap test will fire for both stubs and JIT blocks. */
}

void jit_destroy(jit_state_t *jit) {
    if (!jit) return;
    if (jit->code_cache && jit->code_cache != MAP_FAILED)
        munmap(jit->code_cache, jit->code_capacity);
    free(jit->merged_bitmap);
    free(jit);
}

void jit_flush(jit_state_t *jit) {
    if (!jit) return;
    if (jit->execution_depth != 0) {
        jit->invalidate_pending = true;
        return;
    }
    memset(jit->hash, 0, sizeof(jit->hash));
    memset(jit->pend, 0, sizeof(jit->pend));
    memset(jit->jit_bitmap, 0, sizeof(jit->jit_bitmap));
    if (jit->merged_bitmap) {
        if (jit->orig_bitmap)
            memcpy(jit->merged_bitmap, jit->orig_bitmap,
                   HOOK_BITMAP_WORDS * sizeof(uint64_t));
        else
            memset(jit->merged_bitmap, 0,
                   HOOK_BITMAP_WORDS * sizeof(uint64_t));
    }
    jit->last_chain_entry = NULL;
    jit->dt = NULL;
    jit->dt_count = 0;
    jit->compile_disabled = false;
    jit->invalidate_pending = false;
    /* No translation remains, so stores need not report JIT bytes until
     * blocks are compiled again. */
    if (jit->mem) mem_code_clear(jit->mem, MEM_CODE_JIT);
    /* Reset code cache but preserve epilogue stub. Re-emit it to be safe. */
    jit_wx_write_begin();
    emit_t stub_e;
    emit_init(&stub_e, jit->code_cache, 64);
    jit->epilogue_stub = stub_e.ptr;
    jit_emit_epilogue_stub(&stub_e);
    jit->code_size = emit_size(&stub_e);
    jit_wx_write_end(jit->code_cache, jit->code_size);
    jit->stats.cache_flushes++;
}

/* Force-compile (pc, wb) if not already compiled, then recursively
 * compile its static branch targets up to JIT_DESCEND_DEPTH levels.
 *
 * Why: the interpreter only fires the hook at control-flow targets whose
 * bitmap bit is set. A block compiled from batch sampling usually sits in
 * the MIDDLE of a hot region — straight-line execution never reaches it,
 * so without descent the compiled block is dead code. Following static
 * exit targets (in particular back-edges) compiles the loop head, whose
 * bit IS hit on every iteration. */
#define JIT_DESCEND_DEPTH 1
static void jit_compile_now(jit_state_t *jit, xtensa_cpu_t *cpu,
                            uint32_t pc, uint32_t wb, int depth) {
    if (depth > JIT_DESCEND_DEPTH || jit->compile_disabled) return;
    /* Cache-pressure adaptive: once the cache is 75% full, only genuinely
     * hot code may compile (the last quarter is reserved for it). */
    if (jit->code_size > (jit->code_capacity * 3) / 4 && depth > 0) return;
    uint32_t lv = jit_loop_variant(cpu, pc);
    jit_block_t *b = jit_get_or_create(jit, pc, wb, lv);
    if (b->code) return;

    jit_scan_t scan;
    jit_scan_block(jit, cpu, pc, &scan);
    /* A scan that produced nothing is never compilable, whatever wants to
     * chain to it: the emitted block would contain no guest instructions, so
     * a chain jumping into it runs straight off the end into whatever the code
     * cache holds next. The old `< 4` test filtered these out as a side
     * effect; relaxing it for chain targets without saying so explicitly
     * crashed NerdMiner inside the code cache. */
    /* Compile every non-empty hot trace, including one-instruction return and
     * ENTRY tails. The set-associative cache keeps these small but frequently
     * reached blocks from evicting an already compiled neighbour. */
    if (scan.count == 0) {
        /* Nothing compilable at this PC. Record it, or every later execution
         * pays for the same scan again. */
        b->flags |= JIT_BLK_UNCOMPILABLE;
        return;
    }

    uint32_t saved_wb = cpu->windowbase;
    cpu->windowbase = wb;

    /* Collect static branch targets for the descent loop. Save/restore the
     * parent's collection state — recursive descent calls reuse the field. */
    uint32_t dt[JIT_MAX_BLOCK_INSNS * 2][2];
    uint32_t (*saved_dt)[2] = jit->dt;
    int saved_dt_count = jit->dt_count;
    uint32_t saved_lv = jit->cur_lv;
    jit->dt = dt;
    jit->dt_count = 0;
    jit->cur_lv = lv;

    jit_block_fn fn = jit_compile_block(jit, cpu, pc, &scan);
    int dt_count = jit->dt_count;
    jit->dt = saved_dt;
    jit->dt_count = saved_dt_count;
    jit->cur_lv = saved_lv;
    cpu->windowbase = saved_wb;
    if (!fn) {
        /* Codegen declined this block, and will decline it again: the scan it
         * works from depends only on the instruction stream and the loop
         * context the cache key already distinguishes. Without recording that,
         * every later sample of a hot PC pays for the whole scan and the
         * failed codegen again -- 12,399 times over one Marauder run.
         *
         * Not when the code cache simply ran out of room, though: that is a
         * property of the cache rather than of this block, and marking it
         * would keep the block from ever compiling after a flush. */
        if (!jit->compile_disabled)
            b->flags |= JIT_BLK_UNCOMPILABLE;
        return;
    }

    /* FLEXE_COMPILEDBG lists every block as it compiles. Diffing that list
     * between a passing and a failing run is what localises a miscompile to
     * a block: an identical list means the fault is value-dependent inside a
     * block that was already there, a longer one names the new suspect. */
    {
        static int dbg = -1;
        if (dbg < 0) dbg = getenv("FLEXE_COMPILEDBG") != NULL;
        if (dbg)
            fprintf(stderr, "[compile] pc=%08X wb=%u insns=%d end=%08X "
                    "lend_block=%d lcount=%u lbeg=%08X lend=%08X\n",
                    pc, wb, scan.count, scan.end_pc, (int)scan.ends_at_lend,
                    cpu->lcount, cpu->lbeg, cpu->lend);
    }
    b->code = (void *)fn;
    b->chain_entry = (void *)jit->last_chain_entry;
    b->guest_insns = (uint16_t)scan.count;
    b->end_pc = scan.end_pc;

    /* A guest store that changes these bytes must drop this translation.
     * Only writable RAM is tracked; flash and ROM ranges are ignored. */
    if (scan.end_pc > pc) {
        jit->mem = cpu->mem;
        mem_code_protect(cpu->mem, pc, scan.end_pc - pc, MEM_CODE_JIT);
    }

    /* Set JIT bitmap bit so the interpreter's hook fires for this PC */
    jit_bitmap_set(jit, pc);
    if (cpu->pc_hook_bitmap) {
        uint64_t *bm = (uint64_t *)(uintptr_t)cpu->pc_hook_bitmap;
        uint32_t idx = (pc >> 2) & (HOOK_BITMAP_BITS - 1);
        bm[idx / 64] |= (1ULL << (idx & 63));
    }

    /* Descend into static branch targets recorded during this compile.
     * Backward edges only: those are loop back-edges, whose targets (loop
     * heads) are the PCs the interpreter's hook actually hits each
     * iteration. Forward paths get compiled lazily via exit hot-counting. */
    for (int i = 0; i < dt_count; i++) {
        if (dt[i][0] < pc)
            jit_compile_now(jit, cpu, dt[i][0], dt[i][1], depth + 1);
    }
}

static jit_block_fn jit_consider_block(jit_state_t *jit, xtensa_cpu_t *cpu,
                                       uint32_t pc, uint32_t wb,
                                       jit_block_t *b) {
    if (b->code)
        return (jit_block_fn)b->code;
    /* A translation-time rejection is permanent until jit_flush(): neither
     * the instruction bytes nor the exact architectural cache key changed.
     * Do not dirty the two-megabyte metadata table just to grow a counter that
     * can never trigger another compile. */
    if (b->flags & JIT_BLK_UNCOMPILABLE)
        return NULL;

    /* Cache-pressure adaptive threshold: the last quarter of the cache is
     * reserved for code that is hot for real. */
    uint32_t threshold = JIT_HOT_THRESHOLD;
    if (jit->code_size > (jit->code_capacity * 3) / 4)
        threshold = 64;
    b->exec_count++;
    if (b->exec_count < threshold)
        return NULL;  /* Not hot yet */

    jit_compile_now(jit, cpu, pc, wb, 0);
    return (b->code) ? (jit_block_fn)b->code : NULL;
}

jit_block_fn jit_get_block(jit_state_t *jit, xtensa_cpu_t *cpu, uint32_t pc) {
    if (!jit || !cpu || !jit_pc_is_candidate(cpu, pc))
        return NULL;
    uint32_t wb = cpu->windowbase;
    uint32_t lv = jit_loop_variant(cpu, pc);
    /* A cold or merely hot-counted PC needs an entry anyway. Probing first
     * repeated the hash, tag, and way scan on every such miss. */
    jit_block_t *b = jit_get_or_create(jit, pc, wb, lv);
    return jit_consider_block(jit, cpu, pc, wb, b);
}

/* Main JIT execution loop.
 * With jit_install_hook, the interpreter's pc_hook dispatches compiled JIT
 * blocks transparently via the bitmap. The native chain cap and interpreter
 * timer checks already bound latency, so consume the caller's whole batch;
 * subdividing it into 1000-instruction slices caused ten times more sampling
 * and compilation work in mostly-cold production firmware. */
__attribute__((hot))
int jit_run(jit_state_t *jit, xtensa_cpu_t *cpu, int max_cycles) {
    if (!jit || !cpu || !jit_target_supported(cpu->target))
        return xtensa_run(cpu, max_cycles);

    uint64_t jit_insns_before = jit->stats.insns_jitted;

    /* Match xtensa_run(): even a core whose running flag is clear gets one
     * dispatch so a hook at its current PC can complete a stop/start service
     * transition.  Gating the wrapper on running skipped that dispatch only
     * when JIT support was installed, changing dual-core scheduling even if
     * no block had compiled. */
    int executed = xtensa_run(cpu, max_cycles);

    /* Hot-counting: check if current PC is a JIT candidate.
     * Triggers compilation for frequently-visited firmware PCs.
     * Once compiled, the bitmap ensures the hook dispatches directly.
     *
     * Do not re-enter xtensa_run() here when it returns short. A short return
     * is an execution-boundary decision made by the CPU core (for example a
     * dual-core handoff), and the session scheduler must observe it before
     * deciding which core runs next. */
    uint32_t pc = cpu->pc;
    if (__builtin_expect(jit_pc_is_candidate(cpu, pc), 1)) {
        jit_get_block(jit, cpu, pc);
    }
        /* Also offer the two most recent control-transfer targets.
         *
         * The batch-boundary PC alone is a poor candidate: it is wherever the
         * instruction budget happened to run out, which is rarely the head of
         * anything. Branch targets are where compiled blocks should begin,
         * and the hot ones recur, so they cross the threshold quickly.
         *
         * The whole ring, and the loop bound says so. This comment used to
         * claim the bound was two and that eight "cost Marauder 3.6% while
         * gaining nothing" -- but the code has always read XT_BR_RING_SIZE,
         * so that was never what shipped. Re-measured 2026-09-05, best of
         * three at a 900M-cycle budget: eight is 5% *faster* than two on
         * NerdMiner (0.694s vs 0.728s) and level on Marauder. Two is the
         * regression, not the win.
         *
         * The benefit is not from compiling *more* -- JIT coverage barely
         * moves -- but from compiling blocks that start where control flow
         * actually enters, which chain far better. */
    for (unsigned k = 0; k < XT_BR_RING_SIZE; k++) {
        uint32_t bt = cpu->br_ring[(cpu->br_ring_idx - 1u - k) &
                                   (XT_BR_RING_SIZE - 1)];
        if (bt != pc && jit_pc_is_candidate(cpu, bt))
            jit_get_block(jit, cpu, bt);
    }
        /* Inside an active zero-overhead loop, sample LBEG as well.  LOOP
         * itself is not compilable, so a block sampled at an arbitrary PC in
         * the body can only ever reach LEND — yielding short tail fragments
         * that re-dispatch every iteration.  The profitable block is the one
         * starting at LBEG, which spans the whole body and which jit_pc_hook
         * already branches back to when a block ends at LEND.  Compilers emit
         * LOOP for exactly the hot inner loops that matter most, so without
         * this the JIT stays near interpreter speed on loop-heavy code. */
    if (__builtin_expect(cpu->lcount > 0, 0)) {
        uint32_t lbeg = cpu->lbeg;
        if (lbeg != pc && jit_pc_is_candidate(cpu, lbeg))
            jit_get_block(jit, cpu, lbeg);
    }

    /* CCOUNT is hardware time, not an instruction-retirement counter: delay
     * and scheduler stubs legitimately fast-forward it by millions of ticks.
     * xtensa_run() already reports exact guest work, including native blocks,
     * so use that value for batching and statistics. */
    uint64_t jit_insns_delta = jit->stats.insns_jitted - jit_insns_before;
    if ((uint64_t)executed > jit_insns_delta)
        jit->stats.insns_interp += (uint64_t)executed - jit_insns_delta;
    return executed;
}

const jit_stats_t *jit_get_stats(const jit_state_t *jit) {
    return &jit->stats;
}

bool jit_verify_enabled(const jit_state_t *jit) {
    return jit && jit->verify;
}

void jit_set_verify(jit_state_t *jit, bool enable) {
    if (!jit || jit->verify == enable) return;
    /* Store codegen and chain policy both differ in verification mode. Any
     * existing block was emitted under the old policy and must not survive
     * the transition. */
    jit->verify = enable;
    jit_flush(jit);
}

uint64_t jit_verify_mismatch_count(const jit_state_t *jit) {
    return jit ? jit->verify_mismatches : 0;
}

void jit_verify_summary(const jit_state_t *jit) {
    if (!jit || !jit->verify) return;
    fprintf(stderr, "[jit-verify] %llu blocks checked, %llu mismatching, "
            "%llu skipped (mmio=%llu stub=%llu irq=%llu exc=%llu)\n",
            (unsigned long long)jit->verify_blocks,
            (unsigned long long)jit->verify_mismatches,
            (unsigned long long)jit->verify_skipped,
            (unsigned long long)jit->verify_skip_mmio,
            (unsigned long long)jit->verify_skip_stub,
            (unsigned long long)jit->verify_skip_irq,
            (unsigned long long)jit->verify_skip_exc);
}

void jit_print_stats(const jit_state_t *jit, uint64_t retired_insns) {
    const jit_stats_t *s = &jit->stats;
    fprintf(stderr, "\n[JIT Statistics]\n");
    fprintf(stderr, "  Blocks compiled: %llu\n", (unsigned long long)s->blocks_compiled);
    fprintf(stderr, "  Blocks executed: %llu\n", (unsigned long long)s->blocks_executed);

    /* Coverage against instructions the guest actually retired.
     *
     * This number has been wrong twice, both times too low, so treat any
     * figure recorded before 2026-09-04 as unusable. It first divided by
     * insns_jitted + insns_interp, where insns_interp counts idle and
     * fast-forwarded cycles. Switching to xtensa_retired_insns() was supposed
     * to fix it, but that counter was itself inflated 6.7x -- xtensa_run()
     * credited halted dispatches as retired instructions. True coverage on the
     * stock ROMs is 22.5% to 46%, not the 1.4% and then 6.7% reported.
     *
     * The cross-check that keeps it honest, and which is cheap to repeat:
     * insns_jitted plus the instructions the interpreter stepped must equal
     * what the same scenario retires under --no-jit. On Marauder v1.15.1 that
     * is 204.2M + 262.7M = 466.9M against 463.6M.
     *
     * Mean instructions per entry is printed beside it because coverage alone
     * cannot distinguish "compiles a lot" from "compiles long units": a taken
     * control transfer arrives every 4.2-6.1 guest instructions on these ROMs,
     * so an entry averaging 8.9 is already spanning basic blocks. */
    if (retired_insns > 0)
        fprintf(stderr, "  Insns JIT:       %llu of %llu retired (%.1f%%)\n",
                (unsigned long long)s->insns_jitted,
                (unsigned long long)retired_insns,
                100.0 * (double)s->insns_jitted / (double)retired_insns);
    else
        fprintf(stderr, "  Insns JIT:       %llu\n",
                (unsigned long long)s->insns_jitted);
    fprintf(stderr, "  Hook calls:      %llu (blocks per dispatch %.2f)\n",
            (unsigned long long)s->hook_calls,
            s->hook_calls ? (double)s->blocks_executed / (double)s->hook_calls
                          : 0.0);
    fprintf(stderr, "  Insns/entry:     %.1f\n",
            s->blocks_executed
                ? (double)s->insns_jitted / (double)s->blocks_executed : 0.0);
    /* Kept for continuity, but note it is cycles-with-idle, not instructions. */
    fprintf(stderr, "  Batch cycles:    %llu (includes idle)\n",
            (unsigned long long)s->insns_interp);
    fprintf(stderr, "  Fallbacks:       %llu\n", (unsigned long long)s->fallbacks);
    fprintf(stderr, "  Cache flushes:   %llu\n", (unsigned long long)s->cache_flushes);
    fprintf(stderr, "  Chains patched:  %llu\n", (unsigned long long)s->chains_patched);
    fprintf(stderr, "  Loop-bound rej:  %llu\n",
            (unsigned long long)s->loop_bound_rejects);
    fprintf(stderr, "  Code cache:      %zu / %zu KB\n",
            jit->code_size / 1024, jit->code_capacity / 1024);
}

#endif /* !_MSC_VER */
