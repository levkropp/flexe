/* ESP32-S3 processor instruction extensions (PIE): the EE.* vector and DSP
 * instructions on eight 128-bit Q registers, plus LD.QR, ST.QR and MV.QR.
 * They are 24-bit instructions with op0 = 4 (two forms use op0 = 0) and
 * 32-bit instructions with op0 = 14 or 15. */
#ifndef FLEXE_PIE_H
#define FLEXE_PIE_H

#include "xtensa.h"

/* User registers 0..XT_UR_PIE_LAST hold PIE state (RUR/WUR). */
#define XT_UR_PIE_GPIO_OUT 12 /* needs no coprocessor */
#define XT_UR_PIE_LAST     18

/* Execute one instruction. cpu->pc already points past it. Returns false,
 * changing nothing, when the encoding is not a PIE instruction. */
bool xtensa_pie_exec(xtensa_cpu_t *cpu, uint32_t insn, int ilen);

/* Highest adjacent register window reached by the AR operands. */
unsigned xtensa_pie_window_need(uint32_t insn, int ilen);

uint32_t xtensa_pie_rur(const xtensa_cpu_t *cpu, int ur);
void     xtensa_pie_wur(xtensa_cpu_t *cpu, int ur, uint32_t value);

/* Format an instruction in GNU syntax; false when it is not a PIE one. */
bool xtensa_pie_disasm(uint32_t insn, int ilen, char *buf, int bufsize);

#endif /* FLEXE_PIE_H */
