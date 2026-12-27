#!/usr/bin/env python3
"""Generate src/pie_table.h, the decode table for the ESP32-S3's processor
instruction extensions (PIE: EE.*, LD.QR, ST.QR and MV.QR).

LISTING holds one instruction per line: mnemonic | operands | encoding, most
significant bit first, in the notation of the ESP32-S3 Technical Reference
Manual, section 1.8. The manual omits bits of the three .QR encodings; those
come from GNU as, which every line was checked against.

usage: tools/gen_pie_table.py > src/pie_table.h
"""
import re

LISTING = """
ee.andq | qa, qx, qy | 11 qa[2:1] 1101 qa[0] 011 qy[2:1] 00 qx[2:1] qy[0] qx[0] 0100
ee.bitrev | qa, as | 11 qa[2:1] 1101 qa[0] 1111011 as[3:0] 0100
ee.clr_bit_gpio_out | imm256 | 011101100100 imm256[7:0] 0100
ee.cmul.s16 | qz, qx, qy, sel4 | 10 qz[2:1] 1110 qz[0] qy[2] 0 qy[1:0] qx[2:0] 00 sel4[1:0] 0100
ee.cmul.s16.ld.incp | qu, as, qz, qx, qy, sel4 | 111000 qu[2:1] qy[0] 000 qu[0] qz[2:0] qx[1:0] qy[2:1] 11 sel4[1:0] as[3:0] 111 qx[2]
ee.cmul.s16.st.incp | qv, as, qz, qx, qy, sel4 | 11100100 qy[0] qv[2:0] 0 qz[2:0] qx[1:0] qy[2:1] 00 sel4[1:0] as[3:0] 111 qx[2]
ee.fft.ams.s16.ld.incp | qu, as, qz, qz1, qx, qy, qm, sel2 | 110100 sel2[0] qz1[2] qz[0] qy[2:0] qz1[1] qm[2:0] qx[1:0] qz[2:1] qz1[0] qu[2:0] as[3:0] 111 qx[2]
ee.fft.ams.s16.ld.incp.uaup | qu, as, qz, qz1, qx, qy, qm, sel2 | 110101 sel2[0] qz1[2] qz[0] qy[2:0] qz1[1] qm[2:0] qx[1:0] qz[2:1] qz1[0] qu[2:0] as[3:0] 111 qx[2]
ee.fft.ams.s16.ld.r32.decp | qu, as, qz, qz1, qx, qy, qm, sel2 | 110110 sel2[0] qz1[2] qz[0] qy[2:0] qz1[1] qm[2:0] qx[1:0] qz[2:1] qz1[0] qu[2:0] as[3:0] 111 qx[2]
ee.fft.ams.s16.st.incp | qv, qz1, at, as, qx, qy, qm, sel2 | 10100 sel2[0] qz1[2:1] qm[0] qv[2:0] qz1[0] qx[2:0] qy[1:0] qm[2:1] as[3:0] at[3:0] 111 qy[2]
ee.fft.cmul.s16.ld.xp | qu, as, ad, qz, qx, qy, sel8 | 110111 sel8[2:1] qu[0] qy[2:0] sel8[0] qz[2:0] qx[1:0] qu[2:1] ad[3:0] as[3:0] 111 qx[2]
ee.fft.cmul.s16.st.xp | qx, qy, qv, as, ad, sel8, upd4, sar4 | 10101 sar4[1:0] upd4[1] sel8[0] qy[2:0] upd4[0] qv[2:0] qx[1:0] sel8[2:1] ad[3:0] as[3:0] 111 qx[2]
ee.fft.r2bf.s16 | qa0, qa1, qx, qy, sel2 | 11 qa0[2:1] 1100 qa0[0] qa1[2:0] qy[2:1] 0 sel2[0] qx[2:1] qy[0] qx[0] 0100
ee.fft.r2bf.s16.st.incp | qa0, qx, qy, as, sar4 | 11101000 sar4[0] qy[2:0] 1 qa0[2:0] qx[1:0] 0 sar4[1] 0100 as[3:0] 111 qx[2]
ee.fft.vst.r32.decp | qv, as, sar2 | 11 qv[2:1] 1101 qv[0] 0110 sar2[0] 11 as[3:0] 0100
ee.get_gpio_in | au | 0110010100001000 au[3:0] 0100
ee.ld.128.usar.ip | qu, as, imm16 | 1 imm16[7] qu[2:1] 0001 qu[0] imm16[6:0] as[3:0] 0100
ee.ld.128.usar.xp | qu, as, ad | 10 qu[2:1] 1101 qu[0] 000 ad[3:0] as[3:0] 0100
ee.ld.accx.ip | as, imm8 | 0 imm8[7] 0011100 imm8[6:0] as[3:0] 0100
ee.ld.qacc_h.h.32.ip | as, imm4 | 0 imm4[7] 0111100 imm4[6:0] as[3:0] 0100
ee.ld.qacc_h.l.128.ip | as, imm16 | 0 imm16[7] 0001100 imm16[6:0] as[3:0] 0100
ee.ld.qacc_l.h.32.ip | as, imm4 | 0 imm4[7] 0101100 imm4[6:0] as[3:0] 0100
ee.ld.qacc_l.l.128.ip | as, imm16 | 0 imm16[7] 0000000 imm16[6:0] as[3:0] 0100
ee.ld.ua_state.ip | as, imm16 | 0 imm16[7] 0100000 imm16[6:0] as[3:0] 0100
ee.ldf.128.ip | fu3, fu2, fu1, fu0, as, imm16 | 10000 fu3[3:1] fu0[3:0] fu3[0] fu2[3:1] fu1[3:0] imm16[3:0] as[3:0] 111 fu2[0]
ee.ldf.128.xp | fu3, fu2, fu1, fu0, as, ad | 10001 fu3[3:1] fu0[3:0] fu3[0] fu2[3:1] fu1[3:0] ad[3:0] as[3:0] 111 fu2[0]
ee.ldf.64.ip | fu1, fu0, as, imm8 | 111000 imm8[7:6] fu0[3:0] imm8[5:2] fu1[3:0] 010 imm8[0] as[3:0] 111 imm8[1]
ee.ldf.64.xp | fu1, fu0, as, ad | fu0[3:0] 0110 fu1[3:0] ad[3:0] as[3:0] 0000
ee.ldqa.s16.128.ip | as, imm16 | 0 imm16[7] 0000010 imm16[6:0] as[3:0] 0100
ee.ldqa.s16.128.xp | as, ad | 011111100100 ad[3:0] as[3:0] 0100
ee.ldqa.s8.128.ip | as, imm16 | 0 imm16[7] 0100010 imm16[6:0] as[3:0] 0100
ee.ldqa.s8.128.xp | as, ad | 011100010100 ad[3:0] as[3:0] 0100
ee.ldqa.u16.128.ip | as, imm16 | 0 imm16[7] 0001010 imm16[6:0] as[3:0] 0100
ee.ldqa.u16.128.xp | as, ad | 011110100100 ad[3:0] as[3:0] 0100
ee.ldqa.u8.128.ip | as, imm16 | 0 imm16[7] 0101010 imm16[6:0] as[3:0] 0100
ee.ldqa.u8.128.xp | as, ad | 011100000100 ad[3:0] as[3:0] 0100
ee.ldxq.32 | qu, qs, as, sel4, sel8 | 1110000 sel4[1] sel8[0] 111 sel4[0] qu[2:0] qs[1:0] sel8[2:1] 1101 as[3:0] 111 qs[2]
ee.mov.s16.qacc | qs | 11 qs[2:1] 1101 qs[0] 111111100100100
ee.mov.s8.qacc | qs | 11 qs[2:1] 1101 qs[0] 111111100110100
ee.mov.u16.qacc | qs | 11 qs[2:1] 1101 qs[0] 111111101100100
ee.mov.u8.qacc | qs | 11 qs[2:1] 1101 qs[0] 111111101110100
ee.movi.32.a | qs, au, sel4 | 11 qs[2:1] 1101 qs[0] 111 sel4[1:0] 01 au[3:0] 0100
ee.movi.32.q | qu, as, sel4 | 11 qu[2:1] 1101 qu[0] 011 sel4[1:0] 10 as[3:0] 0100
ee.notq | qa, qx | 11 qa[2:1] 1101 qa[0] 1111111 qx[2:1] 0 qx[0] 0100
ee.orq | qa, qx, qy | 11 qa[2:1] 1101 qa[0] 111 qy[2:1] 00 qx[2:1] qy[0] qx[0] 0100
ee.set_bit_gpio_out | imm256 | 011101010100 imm256[7:0] 0100
ee.slci.2q | qs1, qs0, sar16 | 11 qs1[2:1] 1100 qs1[0] qs0[2:0] 0110 sar16[3:0] 0100
ee.slcxxp.2q | qs1, qs0, as, ad | 10 qs1[2:1] 0110 qs1[0] qs0[2:0] ad[3:0] as[3:0] 0100
ee.src.q | qa, qs0, qs1 | 11 qs1[2:1] 1100 qs1[0] qs0[2:0] 00110 qa[2:0] 0100
ee.src.q.ld.ip | qu, as, imm16, qs0, qs1 | 111000 imm16[7:6] imm16[2] qs1[2:0] imm16[5] qu[2:0] qs0[1:0] imm16[4:3] 00 imm16[1:0] as[3:0] 111 qs0[2]
ee.src.q.ld.xp | qu, as, ad, qs0, qs1 | 111010000 qs1[2:0] 0 qu[2:0] qs0[1:0] 00 ad[3:0] as[3:0] 111 qs0[2]
ee.src.q.qup | qa, qs0, qs1 | 11 qs1[2:1] 1100 qs1[0] qs0[2:0] 01110 qa[2:0] 0100
ee.srci.2q | qs1, qs0, sar16 | 11 qs1[2:1] 1100 qs1[0] qs0[2:0] 1010 sar16[3:0] 0100
ee.srcmb.s16.qacc | qu, as, sel2 | 11 qu[2:1] 1101 qu[0] 1110 sel2[0] 10 as[3:0] 0100
ee.srcmb.s8.qacc | qu, as, sel2 | 11 qu[2:1] 1101 qu[0] 1111 sel2[0] 10 as[3:0] 0100
ee.srcq.128.st.incp | qs0, qs1, as | 11 qs1[2:1] 1100 qs1[0] qs0[2:0] 1110 as[3:0] 0100
ee.srcxxp.2q | qs1, qs0, as, ad | 11 qs1[2:1] 0110 qs1[0] qs0[2:0] ad[3:0] as[3:0] 0100
ee.srs.accx | au, as, sel2 | 011111100 sel2[0] 01 au[3:0] as[3:0] 0100
ee.st.accx.ip | as, imm8 | 0 imm8[7] 0000100 imm8[6:0] as[3:0] 0100
ee.st.qacc_h.h.32.ip | as, imm4 | 0 imm4[7] 0100100 imm4[6:0] as[3:0] 0100
ee.st.qacc_h.l.128.ip | as, imm16 | 0 imm16[7] 0011010 imm16[6:0] as[3:0] 0100
ee.st.qacc_l.h.32.ip | as, imm4 | 0 imm4[7] 0111010 imm4[6:0] as[3:0] 0100
ee.st.qacc_l.l.128.ip | as, imm16 | 0 imm16[7] 0011000 imm16[6:0] as[3:0] 0100
ee.st.ua_state.ip | as, imm16 | 0 imm16[7] 0111000 imm16[6:0] as[3:0] 0100
ee.stf.128.ip | fv3, fv2, fv1, fv0, as, imm16 | 10010 fv3[3:1] fv0[3:0] fv3[0] fv2[3:1] fv1[3:0] imm16[3:0] as[3:0] 111 fv2[0]
ee.stf.128.xp | fv3, fv2, fv1, fv0, as, ad | 10011 fv3[3:1] fv0[3:0] fv3[0] fv2[3:1] fv1[3:0] ad[3:0] as[3:0] 111 fv2[0]
ee.stf.64.ip | fv1, fv0, as, imm8 | 111000 imm8[7:6] fv0[3:0] imm8[5:2] fv1[3:0] 011 imm8[0] as[3:0] 111 imm8[1]
ee.stf.64.xp | fv1, fv0, as, ad | fv0[3:0] 0111 fv1[3:0] ad[3:0] as[3:0] 0000
ee.stxq.32 | qv, qs, as, sel4, sel8 | 1110011 sel4[1] sel8[0] qv[2:0] sel4[0] 000 qs[1:0] sel8[2:1] 0000 as[3:0] 111 qs[2]
ee.vadds.s16 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 0 qy[1:0] qx[2:0] 01100100
ee.vadds.s16.ld.incp | qu, as, qa, qx, qy | 111000 qu[2:1] qy[0] 010 qu[0] qa[2:0] qx[1:0] qy[2:1] 1101 as[3:0] 111 qx[2]
ee.vadds.s16.st.incp | qv, as, qa, qx, qy | 11100100 qy[0] qv[2:0] 1 qa[2:0] qx[1:0] qy[2:1] 0000 as[3:0] 111 qx[2]
ee.vadds.s32 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 0 qy[1:0] qx[2:0] 01110100
ee.vadds.s32.ld.incp | qu, as, qa, qx, qy | 111000 qu[2:1] qy[0] 011 qu[0] qa[2:0] qx[1:0] qy[2:1] 1101 as[3:0] 111 qx[2]
ee.vadds.s32.st.incp | qv, as, qa, qx, qy | 11100100 qy[0] qv[2:0] 1 qa[2:0] qx[1:0] qy[2:1] 0001 as[3:0] 111 qx[2]
ee.vadds.s8 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 0 qy[1:0] qx[2:0] 10000100
ee.vadds.s8.ld.incp | qu, as, qa, qx, qy | 111000 qu[2:1] qy[0] 001 qu[0] qa[2:0] qx[1:0] qy[2:1] 1100 as[3:0] 111 qx[2]
ee.vadds.s8.st.incp | qv, as, qa, qx, qy | 11100100 qy[0] qv[2:0] 1 qa[2:0] qx[1:0] qy[2:1] 0010 as[3:0] 111 qx[2]
ee.vcmp.eq.s16 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 0 qy[1:0] qx[2:0] 10010100
ee.vcmp.eq.s32 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 0 qy[1:0] qx[2:0] 10100100
ee.vcmp.eq.s8 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 0 qy[1:0] qx[2:0] 10110100
ee.vcmp.gt.s16 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 0 qy[1:0] qx[2:0] 11000100
ee.vcmp.gt.s32 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 0 qy[1:0] qx[2:0] 11010100
ee.vcmp.gt.s8 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 0 qy[1:0] qx[2:0] 11100100
ee.vcmp.lt.s16 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 0 qy[1:0] qx[2:0] 11110100
ee.vcmp.lt.s32 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 1 qy[1:0] qx[2:0] 00000100
ee.vcmp.lt.s8 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 1 qy[1:0] qx[2:0] 00010100
ee.vld.128.ip | qu, as, imm16 | 1 imm16[7] qu[2:1] 0011 qu[0] imm16[6:0] as[3:0] 0100
ee.vld.128.xp | qu, as, ad | 10 qu[2:1] 1101 qu[0] 010 ad[3:0] as[3:0] 0100
ee.vld.h.64.ip | qu, as, imm8 | 1 imm8[7] qu[2:1] 1000 qu[0] imm8[6:0] as[3:0] 0100
ee.vld.h.64.xp | qu, as, ad | 10 qu[2:1] 1101 qu[0] 110 ad[3:0] as[3:0] 0100
ee.vld.l.64.ip | qu, as, imm8 | 1 imm8[7] qu[2:1] 1001 qu[0] imm8[6:0] as[3:0] 0100
ee.vld.l.64.xp | qu, as, ad | 10 qu[2:1] 1101 qu[0] 011 ad[3:0] as[3:0] 0100
ee.vldbc.16 | qu, as | 11 qu[2:1] 1101 qu[0] 1110011 as[3:0] 0100
ee.vldbc.16.ip | qu, as, imm2 | 10 qu[2:1] 0101 qu[0] imm2[6:0] as[3:0] 0100
ee.vldbc.16.xp | qu, as, ad | 10 qu[2:1] 1101 qu[0] 100 ad[3:0] as[3:0] 0100
ee.vldbc.32 | qu, as | 11 qu[2:1] 1101 qu[0] 1110111 as[3:0] 0100
ee.vldbc.32.ip | qu, as, imm4 | 1 imm4[7] qu[2:1] 0010 qu[0] imm4[6:0] as[3:0] 0100
ee.vldbc.32.xp | qu, as, ad | 10 qu[2:1] 1101 qu[0] 001 ad[3:0] as[3:0] 0100
ee.vldbc.8 | qu, as | 11 qu[2:1] 1101 qu[0] 0111011 as[3:0] 0100
ee.vldbc.8.ip | qu, as, imm1 | 11 qu[2:1] 0101 qu[0] imm1[6:0] as[3:0] 0100
ee.vldbc.8.xp | qu, as, ad | 10 qu[2:1] 1101 qu[0] 101 ad[3:0] as[3:0] 0100
ee.vldhbc.16.incp | qu, qu1, as | 11 qu[2:1] 1100 qu[0] qu1[2:0] 0010 as[3:0] 0100
ee.vmax.s16 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 1 qy[1:0] qx[2:0] 00100100
ee.vmax.s16.ld.incp | qu, as, qa, qx, qy | 111000 qu[2:1] qy[0] 001 qu[0] qa[2:0] qx[1:0] qy[2:1] 1101 as[3:0] 111 qx[2]
ee.vmax.s16.st.incp | qv, as, qa, qx, qy | 11100100 qy[0] qv[2:0] 1 qa[2:0] qx[1:0] qy[2:1] 0011 as[3:0] 111 qx[2]
ee.vmax.s32 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 1 qy[1:0] qx[2:0] 00110100
ee.vmax.s32.ld.incp | qu, as, qa, qx, qy | 111000 qu[2:1] qy[0] 001 qu[0] qa[2:0] qx[1:0] qy[2:1] 1110 as[3:0] 111 qx[2]
ee.vmax.s32.st.incp | qv, as, qa, qx, qy | 11100101 qy[0] qv[2:0] 0 qa[2:0] qx[1:0] qy[2:1] 0000 as[3:0] 111 qx[2]
ee.vmax.s8 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 1 qy[1:0] qx[2:0] 01000100
ee.vmax.s8.ld.incp | qu, as, qa, qx, qy | 111000 qu[2:1] qy[0] 001 qu[0] qa[2:0] qx[1:0] qy[2:1] 1111 as[3:0] 111 qx[2]
ee.vmax.s8.st.incp | qv, as, qa, qx, qy | 11100101 qy[0] qv[2:0] 1 qa[2:0] qx[1:0] qy[2:1] 0000 as[3:0] 111 qx[2]
ee.vmin.s16 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 1 qy[1:0] qx[2:0] 01010100
ee.vmin.s16.ld.incp | qu, as, qa, qx, qy | 111000 qu[2:1] qy[0] 010 qu[0] qa[2:0] qx[1:0] qy[2:1] 1110 as[3:0] 111 qx[2]
ee.vmin.s16.st.incp | qv, as, qa, qx, qy | 11100101 qy[0] qv[2:0] 0 qa[2:0] qx[1:0] qy[2:1] 0001 as[3:0] 111 qx[2]
ee.vmin.s32 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 1 qy[1:0] qx[2:0] 01100100
ee.vmin.s32.ld.incp | qu, as, qa, qx, qy | 111000 qu[2:1] qy[0] 011 qu[0] qa[2:0] qx[1:0] qy[2:1] 1110 as[3:0] 111 qx[2]
ee.vmin.s32.st.incp | qv, as, qa, qx, qy | 11100101 qy[0] qv[2:0] 1 qa[2:0] qx[1:0] qy[2:1] 0001 as[3:0] 111 qx[2]
ee.vmin.s8 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 1 qy[1:0] qx[2:0] 01110100
ee.vmin.s8.ld.incp | qu, as, qa, qx, qy | 111000 qu[2:1] qy[0] 010 qu[0] qa[2:0] qx[1:0] qy[2:1] 1111 as[3:0] 111 qx[2]
ee.vmin.s8.st.incp | qv, as, qa, qx, qy | 11100101 qy[0] qv[2:0] 0 qa[2:0] qx[1:0] qy[2:1] 0010 as[3:0] 111 qx[2]
ee.vmul.s16 | qz, qx, qy | 10 qz[2:1] 1110 qz[0] qy[2] 1 qy[1:0] qx[2:0] 10000100
ee.vmul.s16.ld.incp | qu, as, qz, qx, qy | 111000 qu[2:1] qy[0] 011 qu[0] qz[2:0] qx[1:0] qy[2:1] 1111 as[3:0] 111 qx[2]
ee.vmul.s16.st.incp | qv, as, qz, qx, qy | 11100101 qy[0] qv[2:0] 1 qz[2:0] qx[1:0] qy[2:1] 0010 as[3:0] 111 qx[2]
ee.vmul.s8 | qz, qx, qy | 10 qz[2:1] 1110 qz[0] qy[2] 1 qy[1:0] qx[2:0] 10010100
ee.vmul.s8.ld.incp | qu, as, qz, qx, qy | 111000 qu[2:1] qy[0] 100 qu[0] qz[2:0] qx[1:0] qy[2:1] 1100 as[3:0] 111 qx[2]
ee.vmul.s8.st.incp | qv, as, qz, qx, qy | 11100101 qy[0] qv[2:0] 0 qz[2:0] qx[1:0] qy[2:1] 0011 as[3:0] 111 qx[2]
ee.vmul.u16 | qz, qx, qy | 10 qz[2:1] 1110 qz[0] qy[2] 1 qy[1:0] qx[2:0] 10100100
ee.vmul.u16.ld.incp | qu, as, qz, qx, qy | 111000 qu[2:1] qy[0] 101 qu[0] qz[2:0] qx[1:0] qy[2:1] 1100 as[3:0] 111 qx[2]
ee.vmul.u16.st.incp | qv, as, qz, qx, qy | 11100101 qy[0] qv[2:0] 1 qz[2:0] qx[1:0] qy[2:1] 0011 as[3:0] 111 qx[2]
ee.vmul.u8 | qz, qx, qy | 10 qz[2:1] 1110 qz[0] qy[2] 1 qy[1:0] qx[2:0] 10110100
ee.vmul.u8.ld.incp | qu, as, qz, qx, qy | 111000 qu[2:1] qy[0] 110 qu[0] qz[2:0] qx[1:0] qy[2:1] 1100 as[3:0] 111 qx[2]
ee.vmul.u8.st.incp | qv, as, qz, qx, qy | 11101000 qy[0] qv[2:0] 1 qz[2:0] qx[1:0] qy[2:1] 0000 as[3:0] 111 qx[2]
ee.vmulas.s16.accx | qx, qy | 000110100 qy[2] 0 qy[1:0] qx[2:0] 10000100
ee.vmulas.s16.accx.ld.ip | qu, as, imm16, qx, qy | 1111 imm16[5:4] qu[2:1] qy[0] 000 qu[0] 000 qx[1:0] qy[2:1] imm16[3:0] as[3:0] 111 qx[2]
ee.vmulas.s16.accx.ld.ip.qup | qu, as, imm16, qx, qy, qs0, qs1 | 0000 imm16[5:4] qu[2:1] qy[0] qs0[2:0] qu[0] qs1[2:0] qx[1:0] qy[2:1] imm16[3:0] as[3:0] 111 qx[2]
ee.vmulas.s16.accx.ld.xp | qu, as, ad, qx, qy | 111100 qu[2:1] qy[0] 001 qu[0] 000 qx[1:0] qy[2:1] ad[3:0] as[3:0] 111 qx[2]
ee.vmulas.s16.accx.ld.xp.qup | qu, as, ad, qx, qy, qs0, qs1 | 101100 qu[2:1] qy[0] qs0[2:0] qu[0] qs1[2:0] qx[1:0] qy[2:1] ad[3:0] as[3:0] 111 qx[2]
ee.vmulas.s16.qacc | qx, qy | 000110100 qy[2] 1 qy[1:0] qx[2:0] 10000100
ee.vmulas.s16.qacc.ld.ip | qu, as, imm16, qx, qy | 1111 imm16[5:4] qu[2:1] qy[0] 000 qu[0] 001 qx[1:0] qy[2:1] imm16[3:0] as[3:0] 111 qx[2]
ee.vmulas.s16.qacc.ld.ip.qup | qu, as, imm16, qx, qy, qs0, qs1 | 0001 imm16[5:4] qu[2:1] qy[0] qs0[2:0] qu[0] qs1[2:0] qx[1:0] qy[2:1] imm16[3:0] as[3:0] 111 qx[2]
ee.vmulas.s16.qacc.ld.xp | qu, as, ad, qx, qy | 111100 qu[2:1] qy[0] 001 qu[0] 001 qx[1:0] qy[2:1] ad[3:0] as[3:0] 111 qx[2]
ee.vmulas.s16.qacc.ld.xp.qup | qu, as, ad, qx, qy, qs0, qs1 | 101101 qu[2:1] qy[0] qs0[2:0] qu[0] qs1[2:0] qx[1:0] qy[2:1] ad[3:0] as[3:0] 111 qx[2]
ee.vmulas.s16.qacc.ldbc.incp | qu, as, qx, qy | 100 qu[2] 0111 qu[1] qy[2] qu[0] qy[1:0] qx[2:0] as[3:0] 0100
ee.vmulas.s16.qacc.ldbc.incp.qup | qu, as, qx, qy, qs0, qs1 | 111000 qu[2:1] qy[0] qs0[2:0] qu[0] qs1[2:0] qx[1:0] qy[2:1] 1000 as[3:0] 111 qx[2]
ee.vmulas.s8.accx | qx, qy | 000110100 qy[2] 0 qy[1:0] qx[2:0] 11000100
ee.vmulas.s8.accx.ld.ip | qu, as, imm16, qx, qy | 1111 imm16[5:4] qu[2:1] qy[0] 000 qu[0] 010 qx[1:0] qy[2:1] imm16[3:0] as[3:0] 111 qx[2]
ee.vmulas.s8.accx.ld.ip.qup | qu, as, imm16, qx, qy, qs0, qs1 | 0010 imm16[5:4] qu[2:1] qy[0] qs0[2:0] qu[0] qs1[2:0] qx[1:0] qy[2:1] imm16[3:0] as[3:0] 111 qx[2]
ee.vmulas.s8.accx.ld.xp | qu, as, ad, qx, qy | 111100 qu[2:1] qy[0] 001 qu[0] 010 qx[1:0] qy[2:1] ad[3:0] as[3:0] 111 qx[2]
ee.vmulas.s8.accx.ld.xp.qup | qu, as, ad, qx, qy, qs0, qs1 | 101110 qu[2:1] qy[0] qs0[2:0] qu[0] qs1[2:0] qx[1:0] qy[2:1] ad[3:0] as[3:0] 111 qx[2]
ee.vmulas.s8.qacc | qx, qy | 000110100 qy[2] 1 qy[1:0] qx[2:0] 11000100
ee.vmulas.s8.qacc.ld.ip | qu, as, imm16, qx, qy | 1111 imm16[5:4] qu[2:1] qy[0] 000 qu[0] 011 qx[1:0] qy[2:1] imm16[3:0] as[3:0] 111 qx[2]
ee.vmulas.s8.qacc.ld.ip.qup | qu, as, imm16, qx, qy, qs0, qs1 | 0011 imm16[5:4] qu[2:1] qy[0] qs0[2:0] qu[0] qs1[2:0] qx[1:0] qy[2:1] imm16[3:0] as[3:0] 111 qx[2]
ee.vmulas.s8.qacc.ld.xp | qu, as, ad, qx, qy | 111100 qu[2:1] qy[0] 001 qu[0] 011 qx[1:0] qy[2:1] ad[3:0] as[3:0] 111 qx[2]
ee.vmulas.s8.qacc.ld.xp.qup | qu, as, ad, qx, qy, qs0, qs1 | 101111 qu[2:1] qy[0] qs0[2:0] qu[0] qs1[2:0] qx[1:0] qy[2:1] ad[3:0] as[3:0] 111 qx[2]
ee.vmulas.s8.qacc.ldbc.incp | qu, as, qx, qy | 101 qu[2] 0111 qu[1] qy[2] qu[0] qy[1:0] qx[2:0] as[3:0] 0100
ee.vmulas.s8.qacc.ldbc.incp.qup | qu, as, qx, qy, qs0, qs1 | 111000 qu[2:1] qy[0] qs0[2:0] qu[0] qs1[2:0] qx[1:0] qy[2:1] 1001 as[3:0] 111 qx[2]
ee.vmulas.u16.accx | qx, qy | 000010100 qy[2] 0 qy[1:0] qx[2:0] 10000100
ee.vmulas.u16.accx.ld.ip | qu, as, imm16, qx, qy | 1111 imm16[5:4] qu[2:1] qy[0] 000 qu[0] 100 qx[1:0] qy[2:1] imm16[3:0] as[3:0] 111 qx[2]
ee.vmulas.u16.accx.ld.ip.qup | qu, as, imm16, qx, qy, qs0, qs1 | 0100 imm16[5:4] qu[2:1] qy[0] qs0[2:0] qu[0] qs1[2:0] qx[1:0] qy[2:1] imm16[3:0] as[3:0] 111 qx[2]
ee.vmulas.u16.accx.ld.xp | qu, as, ad, qx, qy | 111100 qu[2:1] qy[0] 001 qu[0] 100 qx[1:0] qy[2:1] ad[3:0] as[3:0] 111 qx[2]
ee.vmulas.u16.accx.ld.xp.qup | qu, as, ad, qx, qy, qs0, qs1 | 110000 qu[2:1] qy[0] qs0[2:0] qu[0] qs1[2:0] qx[1:0] qy[2:1] ad[3:0] as[3:0] 111 qx[2]
ee.vmulas.u16.qacc | qx, qy | 000010100 qy[2] 1 qy[1:0] qx[2:0] 10000100
ee.vmulas.u16.qacc.ld.ip | qu, as, imm16, qx, qy | 1111 imm16[5:4] qu[2:1] qy[0] 000 qu[0] 101 qx[1:0] qy[2:1] imm16[3:0] as[3:0] 111 qx[2]
ee.vmulas.u16.qacc.ld.ip.qup | qu, as, imm16, qx, qy, qs0, qs1 | 0101 imm16[5:4] qu[2:1] qy[0] qs0[2:0] qu[0] qs1[2:0] qx[1:0] qy[2:1] imm16[3:0] as[3:0] 111 qx[2]
ee.vmulas.u16.qacc.ld.xp | qu, as, ad, qx, qy | 111100 qu[2:1] qy[0] 001 qu[0] 101 qx[1:0] qy[2:1] ad[3:0] as[3:0] 111 qx[2]
ee.vmulas.u16.qacc.ld.xp.qup | qu, as, ad, qx, qy, qs0, qs1 | 110001 qu[2:1] qy[0] qs0[2:0] qu[0] qs1[2:0] qx[1:0] qy[2:1] ad[3:0] as[3:0] 111 qx[2]
ee.vmulas.u16.qacc.ldbc.incp | qu, as, qx, qy | 110 qu[2] 0111 qu[1] qy[2] qu[0] qy[1:0] qx[2:0] as[3:0] 0100
ee.vmulas.u16.qacc.ldbc.incp.qup | qu, as, qx, qy, qs0, qs1 | 111000 qu[2:1] qy[0] qs0[2:0] qu[0] qs1[2:0] qx[1:0] qy[2:1] 1010 as[3:0] 111 qx[2]
ee.vmulas.u8.accx | qx, qy | 000010100 qy[2] 0 qy[1:0] qx[2:0] 11000100
ee.vmulas.u8.accx.ld.ip | qu, as, imm16, qx, qy | 1111 imm16[5:4] qu[2:1] qy[0] 000 qu[0] 110 qx[1:0] qy[2:1] imm16[3:0] as[3:0] 111 qx[2]
ee.vmulas.u8.accx.ld.ip.qup | qu, as, imm16, qx, qy, qs0, qs1 | 0110 imm16[5:4] qu[2:1] qy[0] qs0[2:0] qu[0] qs1[2:0] qx[1:0] qy[2:1] imm16[3:0] as[3:0] 111 qx[2]
ee.vmulas.u8.accx.ld.xp | qu, as, ad, qx, qy | 111100 qu[2:1] qy[0] 001 qu[0] 110 qx[1:0] qy[2:1] ad[3:0] as[3:0] 111 qx[2]
ee.vmulas.u8.accx.ld.xp.qup | qu, as, ad, qx, qy, qs0, qs1 | 110010 qu[2:1] qy[0] qs0[2:0] qu[0] qs1[2:0] qx[1:0] qy[2:1] ad[3:0] as[3:0] 111 qx[2]
ee.vmulas.u8.qacc | qx, qy | 000010100 qy[2] 1 qy[1:0] qx[2:0] 11000100
ee.vmulas.u8.qacc.ld.ip | qu, as, imm16, qx, qy | 1111 imm16[5:4] qu[2:1] qy[0] 000 qu[0] 111 qx[1:0] qy[2:1] imm16[3:0] as[3:0] 111 qx[2]
ee.vmulas.u8.qacc.ld.ip.qup | qu, as, imm16, qx, qy, qs0, qs1 | 0111 imm16[5:4] qu[2:1] qy[0] qs0[2:0] qu[0] qs1[2:0] qx[1:0] qy[2:1] imm16[3:0] as[3:0] 111 qx[2]
ee.vmulas.u8.qacc.ld.xp | qu, as, ad, qx, qy | 111100 qu[2:1] qy[0] 001 qu[0] 111 qx[1:0] qy[2:1] ad[3:0] as[3:0] 111 qx[2]
ee.vmulas.u8.qacc.ld.xp.qup | qu, as, ad, qx, qy, qs0, qs1 | 110011 qu[2:1] qy[0] qs0[2:0] qu[0] qs1[2:0] qx[1:0] qy[2:1] ad[3:0] as[3:0] 111 qx[2]
ee.vmulas.u8.qacc.ldbc.incp | qu, as, qx, qy | 111 qu[2] 0111 qu[1] qy[2] qu[0] qy[1:0] qx[2:0] as[3:0] 0100
ee.vmulas.u8.qacc.ldbc.incp.qup | qu, as, qx, qy, qs0, qs1 | 111000 qu[2:1] qy[0] qs0[2:0] qu[0] qs1[2:0] qx[1:0] qy[2:1] 1011 as[3:0] 111 qx[2]
ee.vprelu.s16 | qz, qx, qy, ay | 10 qz[2:1] 1100 qz[0] qy[2] 0 qy[1:0] qx[2:0] ay[3:0] 0100
ee.vprelu.s8 | qz, qx, qy, ay | 10 qz[2:1] 1100 qz[0] qy[2] 1 qy[1:0] qx[2:0] ay[3:0] 0100
ee.vrelu.s16 | qs, ax, ay | 11 qs[2:1] 1101 qs[0] 001 ax[3:0] ay[3:0] 0100
ee.vrelu.s8 | qs, ax, ay | 11 qs[2:1] 1101 qs[0] 101 ax[3:0] ay[3:0] 0100
ee.vsl.32 | qa, qs | 11 qs[2:1] 1101 qs[0] 01111110 qa[2:0] 0100
ee.vsmulas.s16.qacc | qx, qy, sel8 | 10 sel8[2:1] 1110 sel8[0] qy[2] 1 qy[1:0] qx[2:0] 11000100
ee.vsmulas.s16.qacc.ld.incp | qu, as, qx, qy, sel8 | 111000 qu[2:1] qy[0] 111 qu[0] sel8[2:0] qx[1:0] qy[2:1] 1100 as[3:0] 111 qx[2]
ee.vsmulas.s8.qacc | qx, qy, sel16 | 10 sel16[3:2] 1110 sel16[1] qy[2] 0 qy[1:0] qx[2:0] 010 sel16[0] 0100
ee.vsmulas.s8.qacc.ld.incp | qu, as, qx, qy, sel16 | 111000 qu[2:1] qy[0] 01 sel16[0] qu[0] sel16[3:1] qx[1:0] qy[2:1] 1100 as[3:0] 111 qx[2]
ee.vsr.32 | qa, qs | 11 qs[2:1] 1101 qs[0] 01111111 qa[2:0] 0100
ee.vst.128.ip | qv, as, imm16 | 1 imm16[7] qv[2:1] 1010 qv[0] imm16[6:0] as[3:0] 0100
ee.vst.128.xp | qv, as, ad | 10 qv[2:1] 1101 qv[0] 111 ad[3:0] as[3:0] 0100
ee.vst.h.64.ip | qv, as, imm8 | 1 imm8[7] qv[2:1] 1011 qv[0] imm8[6:0] as[3:0] 0100
ee.vst.h.64.xp | qv, as, ad | 11 qv[2:1] 1101 qv[0] 000 ad[3:0] as[3:0] 0100
ee.vst.l.64.ip | qv, as, imm8 | 1 imm8[7] qv[2:1] 0100 qv[0] imm8[6:0] as[3:0] 0100
ee.vst.l.64.xp | qv, as, ad | 11 qv[2:1] 1101 qv[0] 100 ad[3:0] as[3:0] 0100
ee.vsubs.s16 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 1 qy[1:0] qx[2:0] 11010100
ee.vsubs.s16.ld.incp | qu, as, qa, qx, qy | 111000 qu[2:1] qy[0] 100 qu[0] qa[2:0] qx[1:0] qy[2:1] 1101 as[3:0] 111 qx[2]
ee.vsubs.s16.st.incp | qv, as, qa, qx, qy | 11101000 qy[0] qv[2:0] 1 qa[2:0] qx[1:0] qy[2:1] 0001 as[3:0] 111 qx[2]
ee.vsubs.s32 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 1 qy[1:0] qx[2:0] 11100100
ee.vsubs.s32.ld.incp | qu, as, qa, qx, qy | 111000 qu[2:1] qy[0] 101 qu[0] qa[2:0] qx[1:0] qy[2:1] 1101 as[3:0] 111 qx[2]
ee.vsubs.s32.st.incp | qv, as, qa, qx, qy | 11101000 qy[0] qv[2:0] 1 qa[2:0] qx[1:0] qy[2:1] 0010 as[3:0] 111 qx[2]
ee.vsubs.s8 | qa, qx, qy | 10 qa[2:1] 1110 qa[0] qy[2] 1 qy[1:0] qx[2:0] 11110100
ee.vsubs.s8.ld.incp | qu, as, qa, qx, qy | 111000 qu[2:1] qy[0] 110 qu[0] qa[2:0] qx[1:0] qy[2:1] 1101 as[3:0] 111 qx[2]
ee.vsubs.s8.st.incp | qv, as, qa, qx, qy | 11101000 qy[0] qv[2:0] 1 qa[2:0] qx[1:0] qy[2:1] 0011 as[3:0] 111 qx[2]
ee.vunzip.16 | qs0, qs1 | 11 qs1[2:1] 1100 qs1[0] qs0[2:0] 001110000100
ee.vunzip.32 | qs0, qs1 | 11 qs1[2:1] 1100 qs1[0] qs0[2:0] 001110010100
ee.vunzip.8 | qs0, qs1 | 11 qs1[2:1] 1100 qs1[0] qs0[2:0] 001110100100
ee.vzip.16 | qs0, qs1 | 11 qs1[2:1] 1100 qs1[0] qs0[2:0] 001110110100
ee.vzip.32 | qs0, qs1 | 11 qs1[2:1] 1100 qs1[0] qs0[2:0] 001111000100
ee.vzip.8 | qs0, qs1 | 11 qs1[2:1] 1100 qs1[0] qs0[2:0] 001111010100
ee.wr_mask_gpio_out | as, ax | 011100100100 ax[3:0] as[3:0] 0100
ee.xorq | qa, qx, qy | 11 qa[2:1] 1101 qa[0] 011 qy[2:1] 01 qx[2:1] qy[0] qx[0] 0100
ee.zero.accx |  | 001001010000100000000100
ee.zero.q | qa | 11 qa[2:1] 1101 qa[0] 111111110100100
ee.zero.qacc |  | 001001010000100001000100
ld.qr | qu, as, imm16 | 11 qu[2:1] 1101 qu[0] 010 imm16[3:0] as[3:0] 0100
st.qr | qv, as, imm16 | 11 qv[2:1] 1101 qv[0] 110 imm16[3:0] as[3:0] 0100
mv.qr | qa, qx | 10 qa[2:1] 1111 qa[0] 000 qx[2:1] 0000 qx[0] 00100
"""

# Field name -> (enum suffix, printed prefix). Immediates print by scale.
REG_FIELDS = ("qa qa0 qa1 qm qs qs0 qs1 qu qu1 qv qx qy qz qz1 "
              "ad as at au ax ay fu0 fu1 fu2 fu3 fv0 fv1 fv2 fv3").split()
IMM_FIELDS = ("imm1 imm16 imm2 imm256 imm4 imm8 sar16 sar2 sar4 "
              "sel16 sel2 sel4 sel8 upd4").split()

# Suffix -> (memory access made beside the operation, address update).
SUFFIXES = [
    (".ld.incp.uaup", "LD_UA", "16"), (".ld.r32.decp", "LD_R32", "M16"),
    (".ld.ip.qup", "LD_QUP", "IMM"), (".ld.xp.qup", "LD_QUP", "REG"),
    (".ldbc.incp.qup", "LDBC_QUP", "LANE"), (".ldbc.incp", "LDBC", "LANE"),
    (".ld.incp", "LD", "16"), (".st.incp", "ST", "16"),
    (".ld.ip", "LD", "IMM"), (".ld.xp", "LD", "REG"), (".st.xp", "ST", "REG"),
    (".incp", "NONE", "16"), (".decp", "NONE", "M16"),
    (".ip", "NONE", "IMM"), (".xp", "NONE", "REG"),
]


def classify(name):
    """Split a mnemonic into operation, lane type, memory access and step."""
    base = name[3:] if name.startswith("ee.") else name
    mem, step = "NONE", "NONE"
    for suffix, m, s in SUFFIXES:
        if base.endswith(suffix):
            base, mem, step = base[:-len(suffix)], m, s
            break
    if name in ("ld.qr", "st.qr"):
        return name.replace(".", "_").upper(), "NONE", "NONE", "NONE"
    lane = "NONE"
    parts = base.split(".")
    for i, part in enumerate(parts):
        if re.fullmatch(r"[su](8|16|32)", part):
            lane = part.upper()
            del parts[i]
            break
    if base.startswith("ldqa."):
        parts = ["ldqa"]
    return "_".join(parts).upper(), lane, mem, step


def parse():
    rows = []
    for line in LISTING.strip().splitlines():
        name, operands, word = (part.strip() for part in line.split("|"))
        operands = [o.strip() for o in operands.split(",") if o.strip()]
        tokens = word.split()
        size = sum(len(t) if t[0] in "01" else
                   int(re.search(r"\[(\d+)", t)[1]) + 1 -
                   int(re.search(r"(\d+)\]", t)[1]) for t in tokens)
        assert size in (24, 32), (name, size)
        mask = match = 0
        pos, segments = size, []
        for token in tokens:
            if token[0] in "01":
                pos -= len(token)
                mask |= ((1 << len(token)) - 1) << pos
                match |= int(token, 2) << pos
            else:
                field, hi, lo = re.fullmatch(
                    r"(\w+)\[(\d+)(?::(\d+))?\]", token).groups()
                lo = hi if lo is None else lo
                width = int(hi) - int(lo) + 1
                pos -= width
                segments.append((field, pos, width, int(lo)))
        assert {s[0] for s in segments} == set(operands) - {"0"}, name
        rows.append((name, operands, size // 8, mask, match, segments))
    for i, a in enumerate(rows):
        for b in rows[i + 1:]:
            if a[2] == b[2]:
                assert (a[4] ^ b[4]) & a[3] & b[3], (a[0], b[0])
    return rows


def main():
    rows = parse()
    ops = sorted({classify(r[0])[0] for r in rows})
    print("/* Generated by tools/gen_pie_table.py; do not edit. */")
    print("#ifndef FLEXE_PIE_TABLE_H\n#define FLEXE_PIE_TABLE_H\n")
    print("enum {\n    PIE_F_NONE,")
    for field in REG_FIELDS + IMM_FIELDS:
        print("    PIE_F_%s," % field.upper())
    print("    PIE_F_COUNT\n};\n")
    print("static const char *const pie_field_name[PIE_F_COUNT] = {\n    \"0\",")
    for field in REG_FIELDS + IMM_FIELDS:
        print('    "%s",' % field)
    print("};\n\nenum {")
    for op in ops:
        print("    PIE_%s," % op)
    print("};\n\nstatic const pie_entry_t pie_entry[] = {")
    for name, operands, length, mask, match, segments in rows:
        op, lane, mem, step = classify(name)
        listed = ", ".join("PIE_F_NONE" if o == "0" else "PIE_F_" + o.upper()
                           for o in operands)
        segs = ", ".join("{PIE_F_%s, %d, %d, %d}" % (f.upper(), p, w, lo)
                         for f, p, w, lo in segments)
        print('    {"%s", 0x%08Xu, 0x%08Xu, PIE_%s, PIE_T_%s, PIE_M_%s,\n'
              "     PIE_STEP_%s, %d, %d, %d, {%s},\n     {%s}}," %
              (name, mask, match, op, lane, mem, step, length, len(operands),
               len(segments), listed or "0", segs or "{0, 0, 0, 0}"))
    print("};\n")
    # Candidates by the top byte of the instruction, which is mostly opcode.
    for length in (3, 4):
        shift = length * 8 - 8
        start, items = [0], []
        for key in range(256):
            items += [i for i, r in enumerate(rows) if r[2] == length and
                      ((key << shift) ^ r[4]) & r[3] & (0xFF << shift) == 0]
            start.append(len(items))
        for kind, label, values in (("uint16_t", "start", start),
                                    ("uint8_t", "item", items)):
            print("static const %s pie_%s%d[] = {" % (kind, label, length))
            for i in range(0, len(values), 14):
                print("    " + " ".join("%d," % v for v in values[i:i + 14]))
            print("};\n")
    print("#endif /* FLEXE_PIE_TABLE_H */")


if __name__ == "__main__":
    main()
