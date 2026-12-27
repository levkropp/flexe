/* ESP32-S3 processor instruction extensions. Semantics follow the ESP32-S3
 * Technical Reference Manual, section 1.8; where that is ambiguous they were
 * measured on an ESP32-S3, and the comment says so. */
#include "msvc_compat.h"
#include "pie.h"
#include "memory.h"

#include <stdio.h>
#include <string.h>

/* Lane type, memory access made beside the operation, and address update. */
enum { PIE_T_NONE, PIE_T_S8, PIE_T_U8, PIE_T_S16, PIE_T_U16, PIE_T_S32 };
enum {
    PIE_M_NONE, PIE_M_LD, PIE_M_ST, PIE_M_LDBC,
    PIE_M_LD_QUP, PIE_M_LDBC_QUP, /* also realign QS1:QS0 into QS0 */
    PIE_M_LD_UA, PIE_M_LD_R32,    /* FFT loads: unaligned, word-reversed */
};
enum {
    PIE_STEP_NONE, PIE_STEP_16, PIE_STEP_M16, PIE_STEP_LANE,
    PIE_STEP_IMM, PIE_STEP_REG,
};

typedef struct {
    const char *name;
    uint32_t mask, match;
    uint8_t  op, lane, mem, step;
    uint8_t  length, field_count, segment_count;
    uint8_t  field[8]; /* operands in assembler order */
    struct { uint8_t field, pos, width, lo; } segment[12];
} pie_entry_t;

#include "pie_table.h"

typedef struct {
    uint32_t insn;
    uint8_t  length;     /* zero marks an empty cache slot */
    uint8_t  coprocessors;
    int32_t  imm;        /* the address or byte immediate, scaled */
    const pie_entry_t *entry;
    uint8_t  f[PIE_F_COUNT];
} pie_insn_t;

typedef xtensa_q_t q_t;

/* ===== Decoding ===== */

static const pie_entry_t *pie_find(uint32_t insn, int ilen) {
    const uint16_t *start = ilen == 4 ? pie_start4 : pie_start3;
    const uint8_t *item = ilen == 4 ? pie_item4 : pie_item3;
    unsigned key = (insn >> (ilen * 8 - 8)) & 0xFFu;
    for (unsigned i = start[key]; i < start[key + 1u]; i++) {
        const pie_entry_t *entry = &pie_entry[item[i]];
        if ((insn & entry->mask) == entry->match) return entry;
    }
    return NULL;
}

static int32_t pie_scale_immediate(unsigned field, uint32_t raw,
                                   unsigned width) {
    int32_t value = sign_extend(raw, (int)width);
    switch (field) {
    case PIE_F_IMM16: return value * 16;
    case PIE_F_IMM8:  return value * 8;
    case PIE_F_IMM4:  return value * 4;
    case PIE_F_IMM2:  return (int32_t)raw * 2;
    default:          return (int32_t)raw;
    }
}

static bool pie_decode(uint32_t insn, int ilen, pie_insn_t *d) {
    const pie_entry_t *entry = pie_find(insn, ilen);
    if (!entry) return false;
    uint8_t width[PIE_F_COUNT] = {0};
    memset(d, 0, sizeof(*d));
    d->insn = insn;
    d->length = (uint8_t)ilen;
    d->entry = entry;
    for (unsigned i = 0; i < entry->segment_count; i++) {
        unsigned field = entry->segment[i].field;
        uint32_t bits = (insn >> entry->segment[i].pos) &
                        ((1u << entry->segment[i].width) - 1u);
        d->f[field] |= (uint8_t)(bits << entry->segment[i].lo);
        width[field] = (uint8_t)(width[field] + entry->segment[i].width);
    }
    for (unsigned field = PIE_F_IMM1; field <= PIE_F_IMM8; field++)
        if (width[field])
            d->imm = pie_scale_immediate(field, d->f[field], width[field]);

    switch (entry->op) {
    case PIE_LDF_128: case PIE_LDF_64: case PIE_STF_128: case PIE_STF_64:
        d->coprocessors = 1u << XT_CP_FPU;
        break;
    case PIE_SET_BIT_GPIO_OUT: case PIE_CLR_BIT_GPIO_OUT:
    case PIE_WR_MASK_GPIO_OUT: case PIE_GET_GPIO_IN:
        break; /* usable with every coprocessor disabled (measured) */
    default:
        d->coprocessors = 1u << XT_CP_PIE;
        break;
    }
    return true;
}

/* Vector kernels are short loops, so remember recent decodes. */
#define PIE_CACHE_SIZE 256u

static const pie_insn_t *pie_lookup(uint32_t insn, int ilen) {
    static _Thread_local pie_insn_t cache[PIE_CACHE_SIZE];
    pie_insn_t *d = &cache[(insn * 0x9E3779B1u) >> 24];
    if (d->insn != insn || d->length != ilen) {
        if (!pie_decode(insn, ilen, d)) {
            d->length = 0;
            return NULL;
        }
    }
    return d;
}

unsigned xtensa_pie_window_need(uint32_t insn, int ilen) {
    static const uint8_t registers[] = {
        PIE_F_AD, PIE_F_AS, PIE_F_AT, PIE_F_AU, PIE_F_AX, PIE_F_AY,
    };
    const pie_insn_t *d = pie_lookup(insn, ilen);
    unsigned highest = 0;
    if (!d) return 0;
    for (unsigned i = 0; i < sizeof(registers); i++)
        if (d->f[registers[i]] > highest) highest = d->f[registers[i]];
    return highest >> 2;
}

bool xtensa_pie_disasm(uint32_t insn, int ilen, char *buf, int bufsize) {
    pie_insn_t d;
    if (!pie_decode(insn, ilen, &d)) return false;
    const pie_entry_t *entry = d.entry;
    int used = snprintf(buf, (size_t)bufsize, "%s", entry->name);
    for (unsigned i = 0; i < entry->field_count; i++) {
        unsigned field = entry->field[i];
        if (used < 0 || used >= bufsize) break;
        const char *separator = i ? ", " : "\t";
        size_t room = (size_t)(bufsize - used);
        if (field == PIE_F_NONE)
            used += snprintf(buf + used, room, "%s0", separator);
        else if (field >= PIE_F_IMM1 && field <= PIE_F_IMM8)
            used += snprintf(buf + used, room, "%s%d", separator, (int)d.imm);
        else if (field >= PIE_F_IMM1)
            used += snprintf(buf + used, room, "%s%u", separator, d.f[field]);
        else
            used += snprintf(buf + used, room, "%s%c%u", separator,
                             pie_field_name[field][0], d.f[field]);
    }
    return true;
}

/* ===== State access ===== */

static q_t load128(xtensa_cpu_t *cpu, uint32_t addr) {
    q_t v;
    addr &= ~15u;
    const uint8_t *host = mem_get_ptr(cpu->mem, addr);
    if (host) {
        memcpy(&v, host, sizeof(v));
    } else {
        for (unsigned i = 0; i < 4u; i++)
            v.u32[i] = mem_read32(cpu->mem, addr + i * 4u);
    }
    return v;
}

static void store128(xtensa_cpu_t *cpu, uint32_t addr, const q_t *v) {
    addr &= ~15u;
    for (unsigned i = 0; i < 4u; i++)
        mem_write32(cpu->mem, addr + i * 4u, v->u32[i]);
}

/* LD.QR and ST.QR do not align the address (measured). */
static q_t load_unaligned(xtensa_cpu_t *cpu, uint32_t addr) {
    q_t v;
    if (!(addr & 15u)) return load128(cpu, addr);
    for (unsigned i = 0; i < 16u; i++)
        v.u8[i] = mem_read8(cpu->mem, addr + i);
    return v;
}

static void store_unaligned(xtensa_cpu_t *cpu, uint32_t addr, const q_t *v) {
    if (!(addr & 15u)) {
        store128(cpu, addr, v);
        return;
    }
    for (unsigned i = 0; i < 16u; i++)
        mem_write8(cpu->mem, addr + i, v->u8[i]);
}

static uint64_t load64(xtensa_cpu_t *cpu, uint32_t addr) {
    addr &= ~7u;
    uint64_t low = mem_read32(cpu->mem, addr);
    return low | (uint64_t)mem_read32(cpu->mem, addr + 4u) << 32;
}

static void store64(xtensa_cpu_t *cpu, uint32_t addr, uint64_t v) {
    addr &= ~7u;
    mem_write32(cpu->mem, addr, (uint32_t)v);
    mem_write32(cpu->mem, addr + 4u, (uint32_t)(v >> 32));
}

/* QACC_H:QACC_L is 320 bits: eight 40-bit or sixteen 20-bit accumulators. */
#define MASK40 UINT64_C(0xFFFFFFFFFF)
#define MASK20 UINT64_C(0xFFFFF)

static uint64_t qacc_get(const xtensa_cpu_t *cpu, unsigned lane, bool wide) {
    uint64_t v = 0;
    memcpy(&v, cpu->pie.qacc + (wide ? lane : lane / 2u) * 5u, 5);
    return wide ? v : (v >> (lane & 1u ? 20 : 0)) & MASK20;
}

static void qacc_set(xtensa_cpu_t *cpu, unsigned lane, bool wide,
                     uint64_t value) {
    uint8_t *at = cpu->pie.qacc + (wide ? lane : lane / 2u) * 5u;
    if (!wide) {
        unsigned shift = lane & 1u ? 20 : 0;
        uint64_t v = 0;
        memcpy(&v, at, 5);
        value = (v & ~(MASK20 << shift)) | (value & MASK20) << shift;
    }
    memcpy(at, &value, 5);
}

static int64_t signed40(uint64_t v) {
    return (int64_t)(v << 24) >> 24;
}

static int64_t signed20(uint64_t v) {
    return (int64_t)(v << 44) >> 44;
}

static int64_t clamp(int64_t v, int64_t low, int64_t high) {
    return v < low ? low : v > high ? high : v;
}

/* Right shifts give zero, even for negative values, once the shift reaches
 * the width of the value being shifted (measured). */
static int64_t shift_right(int64_t v, unsigned shift, unsigned width) {
    return shift < width ? v >> shift : 0;
}

/* The accumulator shift of EE.SRCMB and EE.SRS.ACCX. Their last operand is
 * documented as always 0, but Espressif's libraries also use 1, which first
 * moves the value away from zero by half of the signed shift operand,
 * wrapping at the accumulator width (measured). */
static int64_t shift_accumulator(int64_t v, uint32_t amount, bool adjust,
                                 unsigned width) {
    if (adjust) {
        int64_t half = (int32_t)amount >> 1;
        if (width == 20u) /* keeps the sign bit and the low 19 bits */
            half = (half & 0x7FFFF) - (half < 0 ? 0x80000 : 0);
        uint64_t sum = (uint64_t)(v < 0 ? v - half : v + half);
        v = width == 40u ? signed40(sum) : signed20(sum);
    }
    return shift_right(v, amount & (width == 40u ? 63u : 31u), width);
}

static unsigned lane_bits(unsigned lane) {
    return lane == PIE_T_S8 || lane == PIE_T_U8 ? 8u :
           lane == PIE_T_S32 ? 32u : 16u;
}

static bool lane_signed(unsigned lane) {
    return lane != PIE_T_U8 && lane != PIE_T_U16;
}

static int64_t lane_get(const q_t *q, unsigned lane, unsigned i) {
    switch (lane) {
    case PIE_T_S8:  return q->s8[i];
    case PIE_T_U8:  return q->u8[i];
    case PIE_T_U16: return q->u16[i];
    case PIE_T_S32: return q->s32[i];
    default:        return q->s16[i];
    }
}

static void lane_set(q_t *q, unsigned lane, unsigned i, int64_t v) {
    switch (lane_bits(lane)) {
    case 8:  q->u8[i] = (uint8_t)v; break;
    case 16: q->u16[i] = (uint16_t)v; break;
    default: q->u32[i] = (uint32_t)v; break;
    }
}

/* Bytes `shift`..`shift`+15 of the 256-bit value high:low. */
static q_t align_right(const q_t *low, const q_t *high, unsigned shift) {
    uint8_t bytes[32];
    q_t v;
    memcpy(bytes, low, 16);
    memcpy(bytes + 16, high, 16);
    memcpy(&v, bytes + shift, 16);
    return v;
}

uint32_t xtensa_pie_rur(const xtensa_cpu_t *cpu, int ur) {
    const xtensa_pie_state_t *pie = &cpu->pie;
    uint32_t v = 0;
    if (ur == 0) return (uint32_t)pie->accx;
    if (ur == 1) return (uint32_t)(pie->accx >> 32) & 0xFFu;
    if (ur <= 6) memcpy(&v, pie->qacc + 20 + (ur - 2) * 4, 4);
    else if (ur <= 11) memcpy(&v, pie->qacc + (ur - 7) * 4, 4);
    else if (ur == 12) v = pie->gpio_out;
    else if (ur == 13) v = pie->sar_byte;
    else if (ur == 14) v = pie->fft_bit_width;
    else if (ur <= XT_UR_PIE_LAST) v = pie->ua_state.u32[ur - 15];
    return v;
}

static void pie_gpio_write(xtensa_cpu_t *cpu, uint32_t value) {
    uint8_t old = cpu->pie.gpio_out;
    cpu->pie.gpio_out = (uint8_t)value;
    if (cpu->cpu_gpio_out && old != cpu->pie.gpio_out)
        cpu->cpu_gpio_out(cpu->cpu_gpio_ctx, cpu->pie.gpio_out,
                          old ^ cpu->pie.gpio_out);
}

void xtensa_pie_wur(xtensa_cpu_t *cpu, int ur, uint32_t value) {
    xtensa_pie_state_t *pie = &cpu->pie;
    if (ur == 0) pie->accx = (pie->accx & ~UINT64_C(0xFFFFFFFF)) | value;
    else if (ur == 1)
        pie->accx = (uint32_t)pie->accx | (uint64_t)(value & 0xFFu) << 32;
    else if (ur <= 6) memcpy(pie->qacc + 20 + (ur - 2) * 4, &value, 4);
    else if (ur <= 11) memcpy(pie->qacc + (ur - 7) * 4, &value, 4);
    else if (ur == 12) pie_gpio_write(cpu, value & 0xFFu);
    else if (ur == 13) pie->sar_byte = value & 15u;
    else if (ur == 14) pie->fft_bit_width = value & 15u;
    else if (ur <= XT_UR_PIE_LAST) pie->ua_state.u32[ur - 15] = value;
}

/* ===== Execution ===== */

/* Multiply complex lane `k` of two registers, optionally by the conjugate of
 * the second, into re and im. The sum of products is held in 32 bits before
 * the shift: EE.CMUL saturates it and EE.FFT.CMUL wraps it (measured). */
static void complex_multiply(const q_t *a, const q_t *b, unsigned k,
                             bool conjugate, bool saturate, unsigned shift,
                             int16_t *re, int16_t *im) {
    int64_t ar = a->s16[2 * k], ai = a->s16[2 * k + 1];
    int64_t br = b->s16[2 * k], bi = b->s16[2 * k + 1];
    if (conjugate) bi = -bi;
    int64_t r = ar * br - ai * bi, i = ar * bi + ai * br;
    if (saturate) {
        r = clamp(r, INT32_MIN, INT32_MAX);
        i = clamp(i, INT32_MIN, INT32_MAX);
    }
    *re = (int16_t)shift_right((int32_t)r, shift, 32);
    *im = (int16_t)shift_right((int32_t)i, shift, 32);
}

static uint16_t reverse_bits(uint32_t v, unsigned count) {
    uint32_t r = 0;
    for (unsigned i = 0; i < count; i++)
        r |= ((v >> i) & 1u) << (count - 1u - i);
    return (uint16_t)r;
}

static void vector_multiply_accumulate(xtensa_cpu_t *cpu, unsigned lane,
                                       bool to_accx, const q_t *x,
                                       const q_t *y) {
    unsigned count = 128u / lane_bits(lane);
    bool is_signed = lane_signed(lane), wide = lane_bits(lane) == 16;
    if (to_accx) {
        int64_t sum = is_signed ? signed40(cpu->pie.accx)
                                : (int64_t)cpu->pie.accx;
        for (unsigned i = 0; i < count; i++)
            sum += lane_get(x, lane, i) * lane_get(y, lane, i);
        sum = is_signed ? clamp(sum, -(INT64_C(1) << 39),
                                (INT64_C(1) << 39) - 1)
                        : clamp(sum, 0, (INT64_C(1) << 40) - 1);
        cpu->pie.accx = (uint64_t)sum & MASK40;
        return;
    }
    unsigned bits = wide ? 40u : 20u;
    int64_t high = is_signed ? (INT64_C(1) << (bits - 1u)) - 1
                             : (INT64_C(1) << bits) - 1;
    int64_t low = is_signed ? -high - 1 : 0;
    for (unsigned i = 0; i < count; i++) {
        uint64_t raw = qacc_get(cpu, i, wide);
        int64_t sum = !is_signed ? (int64_t)raw
                                 : wide ? signed40(raw) : signed20(raw);
        sum += lane_get(x, lane, i) * lane_get(y, lane, i);
        qacc_set(cpu, i, wide, (uint64_t)clamp(sum, low, high));
    }
}

/* One radix-2 butterfly with a complex twiddle, on complex lane `k`. Sums
 * and differences wrap to 16 bits before the twiddle (measured). */
static void fft_ams(const q_t *x, const q_t *y, const q_t *m, unsigned k,
                    bool sel, unsigned shift, int16_t sum[2],
                    int16_t difference[2]) {
    int32_t xr = x->s16[2 * k], xi = x->s16[2 * k + 1];
    int32_t yr = y->s16[2 * k], yi = y->s16[2 * k + 1];
    int32_t mr = m->s16[2 * k], mi = m->s16[2 * k + 1];
    int16_t t0 = (int16_t)(xr + yr), t1 = (int16_t)(xi - yi);
    int64_t dr = (int16_t)(xr - yr), si = (int16_t)(xi + yi);
    if (sel) mi = -mi;
    int64_t re = dr * mr - si * mi, im = dr * mi + si * mr;
    int16_t t2 = (int16_t)shift_right((int32_t)re, shift, 32);
    int16_t t3 = (int16_t)shift_right((int32_t)im, shift, 32);
    sum[0] = (int16_t)(t0 + t2);
    sum[1] = (int16_t)(t1 + t3);
    difference[0] = (int16_t)(t0 - t2);
    difference[1] = (int16_t)(t3 - t1);
}

bool xtensa_pie_exec(xtensa_cpu_t *cpu, uint32_t insn, int ilen) {
    const pie_insn_t *d = pie_lookup(insn, ilen);
    if (!d) return false;
    if (d->coprocessors &&
        xtensa_coprocessor_fault(cpu, d->coprocessors,
                                 cpu->pc - (uint32_t)ilen))
        return true;

#define F(name) d->f[PIE_F_##name]
    const pie_entry_t *entry = d->entry;
    xtensa_pie_state_t *pie = &cpu->pie;
    q_t *q = pie->q;
    unsigned lane = entry->lane, lanes = 128u / lane_bits(lane);
    unsigned sar = cpu->sar & 63u;
    uint32_t as = ar_read(cpu, F(AS)), next_as = as;

    /* Every operand is read before any result is written. Fields an
     * instruction lacks decode as zero and are not used. */
    const q_t x = q[F(QX)], y = q[F(QY)];
    const q_t s = q[F(QS)], s0 = q[F(QS0)], s1 = q[F(QS1)], v = q[F(QV)];
    q_t loaded = {.u64 = {0, 0}};
    q_t out;

    switch (entry->mem) {
    case PIE_M_LD: case PIE_M_LD_QUP: case PIE_M_LD_UA: case PIE_M_LD_R32:
        loaded = load128(cpu, as);
        break;
    case PIE_M_LDBC: case PIE_M_LDBC_QUP:
        if (lane_bits(lane) == 8)
            memset(&loaded, mem_read8(cpu->mem, as), sizeof(loaded));
        else
            for (unsigned i = 0; i < 8u; i++)
                loaded.u16[i] = mem_read16(cpu->mem, as & ~1u);
        break;
    default:
        break;
    }

    switch (entry->step) {
    case PIE_STEP_16:   next_as = as + 16u; break;
    case PIE_STEP_M16:  next_as = as - 16u; break;
    case PIE_STEP_LANE: next_as = as + lane_bits(lane) / 8u; break;
    case PIE_STEP_IMM:  next_as = as + (uint32_t)d->imm; break;
    case PIE_STEP_REG:  next_as = as + ar_read(cpu, F(AD)); break;
    default: break;
    }

    switch (entry->op) {
    /* --- Logic and moves --- */
    case PIE_ANDQ:
        for (unsigned i = 0; i < 2u; i++)
            q[F(QA)].u64[i] = x.u64[i] & y.u64[i];
        break;
    case PIE_ORQ:
        for (unsigned i = 0; i < 2u; i++)
            q[F(QA)].u64[i] = x.u64[i] | y.u64[i];
        break;
    case PIE_XORQ:
        for (unsigned i = 0; i < 2u; i++)
            q[F(QA)].u64[i] = x.u64[i] ^ y.u64[i];
        break;
    case PIE_NOTQ:
        for (unsigned i = 0; i < 2u; i++) q[F(QA)].u64[i] = ~x.u64[i];
        break;
    case PIE_MV_QR:  q[F(QA)] = x; break;
    case PIE_ZERO_Q: memset(&q[F(QA)], 0, sizeof(q_t)); break;
    case PIE_ZERO_QACC: memset(pie->qacc, 0, sizeof(pie->qacc)); break;
    case PIE_ZERO_ACCX: pie->accx = 0; break;
    case PIE_MOVI_32_A: ar_write(cpu, F(AU), s.u32[F(SEL4)]); break;
    case PIE_MOVI_32_Q: q[F(QU)].u32[F(SEL4)] = as; break;

    /* --- Lane arithmetic and comparison --- */
    case PIE_VADDS: case PIE_VSUBS: {
        int64_t high = (INT64_C(1) << (lane_bits(lane) - 1u)) - 1;
        for (unsigned i = 0; i < lanes; i++) {
            int64_t a = lane_get(&x, lane, i), b = lane_get(&y, lane, i);
            lane_set(&out, lane, i,
                     clamp(entry->op == PIE_VADDS ? a + b : a - b,
                           -high - 1, high));
        }
        q[F(QA)] = out;
        break;
    }
    case PIE_VMAX: case PIE_VMIN:
    case PIE_VCMP_EQ: case PIE_VCMP_GT: case PIE_VCMP_LT:
        for (unsigned i = 0; i < lanes; i++) {
            int64_t a = lane_get(&x, lane, i), b = lane_get(&y, lane, i);
            int64_t r = entry->op == PIE_VMAX ? (a >= b ? a : b) :
                        entry->op == PIE_VMIN ? (a <= b ? a : b) :
                        entry->op == PIE_VCMP_EQ ? -(int64_t)(a == b) :
                        entry->op == PIE_VCMP_GT ? -(int64_t)(a > b) :
                                                   -(int64_t)(a < b);
            lane_set(&out, lane, i, r);
        }
        q[F(QA)] = out;
        break;

    /* --- Multiplication --- */
    case PIE_VMUL:
        for (unsigned i = 0; i < lanes; i++)
            lane_set(&out, lane, i,
                     shift_right(lane_get(&x, lane, i) * lane_get(&y, lane, i),
                                 sar, 2u * lane_bits(lane)));
        q[F(QZ)] = out;
        break;
    case PIE_CMUL: {
        /* sel4[0] picks the half of QZ, sel4[1] the conjugate of QX. */
        unsigned half = (F(SEL4) & 1u) * 2u;
        for (unsigned k = half; k < half + 2u; k++) {
            int16_t re, im;
            complex_multiply(&y, &x, k, F(SEL4) & 2u, true, sar, &re, &im);
            q[F(QZ)].s16[2 * k] = re;
            q[F(QZ)].s16[2 * k + 1] = im;
        }
        break;
    }
    case PIE_VMULAS_ACCX:
        vector_multiply_accumulate(cpu, lane, true, &x, &y);
        break;
    case PIE_VMULAS_QACC:
        vector_multiply_accumulate(cpu, lane, false, &x, &y);
        break;
    case PIE_VSMULAS_QACC: {
        unsigned pick = lane == PIE_T_S8 ? F(SEL16) : F(SEL8);
        for (unsigned i = 0; i < lanes; i++)
            lane_set(&out, lane, i, lane_get(&y, lane, pick));
        vector_multiply_accumulate(cpu, lane, false, &x, &out);
        break;
    }
    case PIE_VRELU: case PIE_VPRELU: {
        /* Lanes above zero pass through; the rest are scaled. */
        bool vector = entry->op == PIE_VPRELU;
        const q_t in = vector ? x : s;
        unsigned shift = ar_read(cpu, F(AY)) &
                         (lane == PIE_T_S8 ? 31u : 63u);
        int32_t scale = lane == PIE_T_S8 ? (int8_t)ar_read(cpu, F(AX))
                                         : (int16_t)ar_read(cpu, F(AX));
        for (unsigned i = 0; i < lanes; i++) {
            int64_t a = lane_get(&in, lane, i);
            int64_t b = vector ? lane_get(&y, lane, i) : scale;
            lane_set(&out, lane, i,
                     a <= 0 ? shift_right(a * b, shift, 2u * lane_bits(lane))
                            : a);
        }
        q[vector ? F(QZ) : F(QS)] = out;
        break;
    }

    /* --- Accumulator transfer --- */
    case PIE_SRCMB_QACC: {
        bool wide = lane == PIE_T_S16;
        int64_t high = (INT64_C(1) << (lane_bits(lane) - 1u)) - 1;
        for (unsigned i = 0; i < lanes; i++) {
            uint64_t raw = qacc_get(cpu, i, wide);
            int64_t a = shift_accumulator(wide ? signed40(raw) : signed20(raw),
                                          as, F(SEL2), wide ? 40u : 20u);
            qacc_set(cpu, i, wide, (uint64_t)a);
            lane_set(&out, lane, i, clamp(a, -high - 1, high));
        }
        q[F(QU)] = out;
        break;
    }
    case PIE_SRS_ACCX: {
        int64_t a = shift_accumulator(signed40(pie->accx), as, F(SEL2), 40);
        pie->accx = (uint64_t)a & MASK40;
        ar_write(cpu, F(AU), (uint32_t)clamp(a, INT32_MIN, INT32_MAX));
        break;
    }
    case PIE_MOV_QACC: case PIE_LDQA: {
        const q_t in = entry->op == PIE_LDQA ? load128(cpu, as) : s;
        for (unsigned i = 0; i < lanes; i++)
            qacc_set(cpu, i, lane_bits(lane) == 16,
                     (uint64_t)lane_get(&in, lane, i));
        break;
    }
    case PIE_LD_ACCX: pie->accx = load64(cpu, as) & MASK40; break;
    case PIE_ST_ACCX: store64(cpu, as, pie->accx); break;
    case PIE_LD_QACC_H_H_32: case PIE_LD_QACC_L_H_32: {
        uint32_t word = mem_read32(cpu->mem, as & ~3u);
        memcpy(pie->qacc + (entry->op == PIE_LD_QACC_H_H_32 ? 36 : 16),
               &word, 4);
        break;
    }
    case PIE_LD_QACC_H_L_128: case PIE_LD_QACC_L_L_128:
        out = load128(cpu, as);
        memcpy(pie->qacc + (entry->op == PIE_LD_QACC_H_L_128 ? 20 : 0),
               &out, 16);
        break;
    case PIE_ST_QACC_H_H_32: case PIE_ST_QACC_L_H_32: {
        uint32_t word;
        memcpy(&word, pie->qacc + (entry->op == PIE_ST_QACC_H_H_32 ? 36 : 16),
               4);
        mem_write32(cpu->mem, as & ~3u, word);
        break;
    }
    case PIE_ST_QACC_H_L_128: case PIE_ST_QACC_L_L_128:
        memcpy(&out, pie->qacc + (entry->op == PIE_ST_QACC_H_L_128 ? 20 : 0),
               16);
        store128(cpu, as, &out);
        break;
    case PIE_LD_UA_STATE: pie->ua_state = load128(cpu, as); break;
    case PIE_ST_UA_STATE: store128(cpu, as, &pie->ua_state); break;

    /* --- Q register loads and stores --- */
    case PIE_VLD_128: q[F(QU)] = load128(cpu, as); break;
    case PIE_VST_128: store128(cpu, as, &v); break;
    case PIE_LD_QR:
        q[F(QU)] = load_unaligned(cpu, as + (uint32_t)d->imm);
        break;
    case PIE_ST_QR: store_unaligned(cpu, as + (uint32_t)d->imm, &v); break;
    case PIE_VLD_H_64: q[F(QU)].u64[1] = load64(cpu, as); break;
    case PIE_VLD_L_64: q[F(QU)].u64[0] = load64(cpu, as); break;
    case PIE_VST_H_64: store64(cpu, as, v.u64[1]); break;
    case PIE_VST_L_64: store64(cpu, as, v.u64[0]); break;
    case PIE_LD_128_USAR:
        q[F(QU)] = load128(cpu, as);
        pie->sar_byte = as & 15u;
        break;
    case PIE_VLDBC_8:
        memset(&q[F(QU)], mem_read8(cpu->mem, as), sizeof(q_t));
        break;
    case PIE_VLDBC_16: {
        uint16_t half = mem_read16(cpu->mem, as & ~1u);
        for (unsigned i = 0; i < 8u; i++) q[F(QU)].u16[i] = half;
        break;
    }
    case PIE_VLDBC_32: {
        uint32_t word = mem_read32(cpu->mem, as & ~3u);
        for (unsigned i = 0; i < 4u; i++) q[F(QU)].u32[i] = word;
        break;
    }
    case PIE_VLDHBC_16:
        loaded = load128(cpu, as);
        for (unsigned i = 0; i < 8u; i++) {
            q[F(QU)].u16[i] = loaded.u16[i / 2u];
            q[F(QU1)].u16[i] = loaded.u16[4u + i / 2u];
        }
        break;
    case PIE_LDXQ_32: case PIE_STXQ_32: {
        uint32_t addr = (as + (uint32_t)s.u16[F(SEL8)] * 4u) & ~3u;
        if (entry->op == PIE_LDXQ_32)
            q[F(QU)].u32[F(SEL4)] = mem_read32(cpu->mem, addr);
        else
            mem_write32(cpu->mem, addr, v.u32[F(SEL4)]);
        break;
    }
    case PIE_LDF_128: case PIE_LDF_64: {
        const unsigned reg[4] = {F(FU0), F(FU1), F(FU2), F(FU3)};
        unsigned count = entry->op == PIE_LDF_128 ? 4u : 2u;
        if (count == 4u) loaded = load128(cpu, as);
        else loaded.u64[0] = load64(cpu, as);
        for (unsigned i = 0; i < count; i++)
            memcpy(&cpu->fr[reg[i]], &loaded.u32[i], 4);
        break;
    }
    case PIE_STF_128: case PIE_STF_64: {
        const unsigned reg[4] = {F(FV0), F(FV1), F(FV2), F(FV3)};
        for (unsigned i = 0; i < 4u; i++)
            memcpy(&out.u32[i], &cpu->fr[reg[i]], 4);
        if (entry->op == PIE_STF_128) store128(cpu, as, &out);
        else store64(cpu, as, out.u64[0]);
        break;
    }

    /* --- Shifts and permutation --- */
    case PIE_VSL_32: /* shifts of 32 and more saturate (measured) */
        for (unsigned i = 0; i < 4u; i++)
            q[F(QA)].u32[i] = sar < 32u ? s.u32[i] << sar :
                              s.s32[i] < 0 ? 0x80000000u : 0x7FFFFFFFu;
        break;
    case PIE_VSR_32:
        for (unsigned i = 0; i < 4u; i++)
            q[F(QA)].s32[i] = (int32_t)shift_right(s.s32[i], sar, 32);
        break;
    case PIE_SRC_Q: /* the .LD forms write QS0 */
        out = align_right(&s0, &s1, pie->sar_byte);
        q[entry->mem == PIE_M_LD ? F(QS0) : F(QA)] = out;
        break;
    case PIE_SRC_Q_QUP:
        out = align_right(&s0, &s1, pie->sar_byte);
        q[F(QS0)] = s1;
        q[F(QA)] = out;
        break;
    case PIE_SRCQ_128:
        out = align_right(&s0, &s1, pie->sar_byte);
        store128(cpu, as, &out);
        break;
    case PIE_SRCI_2Q: case PIE_SRCXXP_2Q:
    case PIE_SLCI_2Q: case PIE_SLCXXP_2Q: {
        bool by_register = entry->op == PIE_SRCXXP_2Q ||
                           entry->op == PIE_SLCXXP_2Q;
        bool right = entry->op == PIE_SRCI_2Q || entry->op == PIE_SRCXXP_2Q;
        unsigned bytes = (by_register ? as & 15u : F(SAR16)) + 1u;
        uint8_t in[32], moved[32] = {0};
        memcpy(in, &s0, 16);
        memcpy(in + 16, &s1, 16);
        if (right) memcpy(moved, in + bytes, 32u - bytes);
        else memcpy(moved + bytes, in, 32u - bytes);
        memcpy(&q[F(QS0)], moved, 16);
        memcpy(&q[F(QS1)], moved + 16, 16);
        if (by_register) next_as = as + ar_read(cpu, F(AD));
        break;
    }
    case PIE_VZIP_8: case PIE_VZIP_16: case PIE_VZIP_32:
    case PIE_VUNZIP_8: case PIE_VUNZIP_16: case PIE_VUNZIP_32: {
        bool zip = entry->op == PIE_VZIP_8 || entry->op == PIE_VZIP_16 ||
                   entry->op == PIE_VZIP_32;
        unsigned size = entry->op == PIE_VZIP_8 || entry->op == PIE_VUNZIP_8
                            ? 1u :
                        entry->op == PIE_VZIP_16 || entry->op == PIE_VUNZIP_16
                            ? 2u : 4u;
        unsigned count = 16u / size;
        uint8_t in[32], moved[32];
        memcpy(in, &s0, 16);
        memcpy(in + 16, &s1, 16);
        for (unsigned i = 0; i < count; i++) {
            /* Element i of QS0 and QS1 <-> elements 2i and 2i+1 of the pair */
            unsigned pair = 2u * i * size;
            if (zip) {
                memcpy(moved + pair, in + i * size, size);
                memcpy(moved + pair + size, in + 16u + i * size, size);
            } else {
                memcpy(moved + i * size, in + pair, size);
                memcpy(moved + 16u + i * size, in + pair + size, size);
            }
        }
        memcpy(&q[F(QS0)], moved, 16);
        memcpy(&q[F(QS1)], moved + 16, 16);
        break;
    }

    /* --- FFT --- */
    case PIE_BITREV: {
        /* FFT_BIT_WIDTH selects 3 to 10 bits by its low three bits; 3-bit
         * indices fill only six lanes (measured). */
        unsigned bits = pie->fft_bit_width & 7u;
        if (bits < 3u) bits += 8u;
        for (unsigned i = 0; i < 8u; i++) {
            uint32_t t = (as + i) & ((1u << bits) - 1u);
            uint16_t r = reverse_bits(t, bits);
            out.u16[i] = bits == 3u && i >= 6u ? 0u : r > t ? r : (uint16_t)t;
        }
        q[F(QA)] = out;
        next_as = as + 8u;
        break;
    }
    case PIE_FFT_R2BF:
        if (entry->mem == PIE_M_ST) {
            for (unsigned i = 0; i < 8u; i++) {
                out.s16[i] = (int16_t)((int16_t)(x.s16[i] + y.s16[i]) >>
                                       F(SAR4));
                q[F(QA0)].s16[i] = (int16_t)(x.s16[i] - y.s16[i]);
            }
            store128(cpu, as, &out);
        } else {
            q_t a, b;
            if (!F(SEL2)) {
                a.u64[0] = x.u64[0]; a.u64[1] = y.u64[0];
                b.u64[0] = x.u64[1]; b.u64[1] = y.u64[1];
            } else {
                for (unsigned i = 0; i < 2u; i++) {
                    a.u32[i] = x.u32[2u * i]; a.u32[2u + i] = y.u32[2u * i];
                    b.u32[i] = x.u32[2u * i + 1u];
                    b.u32[2u + i] = y.u32[2u * i + 1u];
                }
            }
            for (unsigned i = 0; i < 4u; i++) {
                q[F(QA0)].s16[i] = (int16_t)(a.s16[i] + b.s16[i]);
                q[F(QA0)].s16[4u + i] = (int16_t)(a.s16[i] - b.s16[i]);
                q[F(QA1)].s16[i] = (int16_t)(a.s16[4u + i] + b.s16[4u + i]);
                q[F(QA1)].s16[4u + i] =
                    (int16_t)(a.s16[4u + i] - b.s16[4u + i]);
            }
        }
        break;
    case PIE_FFT_VST_R32:
        for (unsigned i = 0; i < 4u; i++)
            for (unsigned j = 0; j < 2u; j++)
                out.s16[2u * i + j] =
                    (int16_t)(v.s16[2u * (3u - i) + j] >> F(SAR2));
        store128(cpu, as, &out);
        break;
    case PIE_FFT_CMUL: {
        /* sel8[2:1] picks the complex lane; an even sel8 multiplies by the
         * conjugate of QY. */
        unsigned k = F(SEL8) >> 1;
        int16_t re, im;
        complex_multiply(&x, &y, k, !(F(SEL8) & 1u), false, sar, &re, &im);
        if (entry->mem != PIE_M_ST) {
            q[F(QZ)].s16[2 * k] = re;
            q[F(QZ)].s16[2 * k + 1] = im;
            break;
        }
        q_t scaled;
        for (unsigned i = 0; i < 8u; i++)
            scaled.s16[i] = (int16_t)(x.s16[i] >> F(SAR4));
        /* The product replaces the top lane of what is stored. */
        out = v;
        if (F(UPD4) == 1u) {
            out.u64[0] = scaled.u64[0];
        } else if (F(UPD4) == 2u) {
            out.u32[0] = scaled.u32[0];
            out.u32[1] = v.u32[2];
            out.u32[2] = scaled.u32[1];
        }
        out.s16[6] = re;
        out.s16[7] = im;
        if (F(UPD4) == 3u) memset(&out, 0, sizeof(out)); /* measured */
        store128(cpu, as, &out);
        break;
    }
    case PIE_FFT_AMS: {
        const q_t m = q[F(QM)];
        unsigned k = entry->mem == PIE_M_LD ? 1u :
                     entry->mem == PIE_M_LD_UA ? 0u :
                     entry->mem == PIE_M_LD_R32 ? 2u : 3u;
        int16_t sum[2], difference[2];
        fft_ams(&x, &y, &m, k, F(SEL2), sar, sum, difference);
        if (entry->mem == PIE_M_ST) {
            uint32_t at = ar_read(cpu, F(AT));
            out.u32[0] = at;
            memcpy(&out.u32[1], &v, 12);
            if (!F(SEL2))
                for (unsigned i = 0; i < 8u; i++)
                    out.s16[i] = (int16_t)(out.s16[i] >> 1);
            store128(cpu, as, &out);
            ar_write(cpu, F(AT), (uint16_t)sum[0] |
                                 (uint32_t)(uint16_t)sum[1] << 16);
        } else {
            memcpy(&q[F(QZ)].s16[2 * k], sum, 4);
        }
        memcpy(&q[F(QZ1)].s16[2 * k], difference, 4);
        break;
    }

    /* --- CPU GPIO port --- */
    case PIE_SET_BIT_GPIO_OUT:
        pie_gpio_write(cpu, pie->gpio_out | F(IMM256));
        break;
    case PIE_CLR_BIT_GPIO_OUT:
        pie_gpio_write(cpu, pie->gpio_out & ~(uint32_t)F(IMM256));
        break;
    case PIE_WR_MASK_GPIO_OUT: {
        uint32_t mask = ar_read(cpu, F(AX));
        pie_gpio_write(cpu, (pie->gpio_out & ~mask) | (as & mask));
        break;
    }
    case PIE_GET_GPIO_IN:
        ar_write(cpu, F(AU), cpu->cpu_gpio_in
                                 ? cpu->cpu_gpio_in(cpu->cpu_gpio_ctx) : 0u);
        break;
    default:
        return false;
    }

    /* The access made beside the operation. */
    switch (entry->mem) {
    case PIE_M_LD_QUP: case PIE_M_LDBC_QUP:
        q[F(QU)] = loaded;
        q[F(QS0)] = align_right(&s0, &s1, pie->sar_byte);
        break;
    case PIE_M_LD: case PIE_M_LDBC:
        q[F(QU)] = loaded;
        break;
    case PIE_M_LD_UA:
        q[F(QU)] = align_right(&pie->ua_state, &loaded, pie->sar_byte);
        pie->ua_state = loaded;
        break;
    case PIE_M_LD_R32:
        for (unsigned i = 0; i < 4u; i++)
            q[F(QU)].u32[i] = loaded.u32[3u - i];
        break;
    case PIE_M_ST:
        if (entry->op != PIE_SRCQ_128 && entry->op != PIE_FFT_R2BF &&
            entry->op != PIE_FFT_CMUL && entry->op != PIE_FFT_AMS)
            store128(cpu, as, &v);
        break;
    default:
        break;
    }
    if (next_as != as) ar_write(cpu, F(AS), next_as);
    return true;
#undef F
}
