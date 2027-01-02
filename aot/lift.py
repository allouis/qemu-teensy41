#!/usr/bin/env python3
# Ahead-of-time translator: Thumb-2 (ARMv7-M + FPv5) machine code to C.
#
# Usage: lift.py -o outdir [--ro file@addr ...]
#   Each --ro segment is a snapshot of memory that holds code. Code is found
#   by recursive descent from every pointer-like word and every call target.
# The generated C runs inside the emulator (see aot_rt.h): one C function per
# guest function, enterable at every basic block, with guest registers held
# in locals. Anything not understood is left to the emulator's own translator
# by leaving the function at that instruction.
import sys, struct, collections, zlib, argparse, os, re
from capstone import *
from capstone.arm import *

md = Cs(CS_ARCH_ARM, CS_MODE_THUMB | CS_MODE_MCLASS)
md.detail = True

class Image:
    def __init__(self, segs): self.segs = segs
    def seg(self, a):
        for b, d in self.segs:
            if b <= a < b + len(d): return b, d
        return None
    def get(self, a, n):
        s = self.seg(a)
        if not s: return None
        b, d = s
        x = d[a - b:a - b + n]
        return x if len(x) == n else None
    def u32(self, a):
        x = self.get(a, 4)
        return struct.unpack('<I', x)[0] if x else None

CC = {ARM_CC_EQ: 'fz == 0', ARM_CC_NE: 'fz != 0', ARM_CC_HS: 'fc', ARM_CC_LO: '!fc',
      ARM_CC_MI: '(int32_t)fn < 0', ARM_CC_PL: '(int32_t)fn >= 0',
      ARM_CC_VS: '(int32_t)fv < 0', ARM_CC_VC: '(int32_t)fv >= 0',
      ARM_CC_HI: '(fc && fz != 0)', ARM_CC_LS: '(!fc || fz == 0)',
      ARM_CC_GE: '(int32_t)(fn ^ fv) >= 0', ARM_CC_LT: '(int32_t)(fn ^ fv) < 0',
      ARM_CC_GT: '(fz != 0 && (int32_t)(fn ^ fv) >= 0)',
      ARM_CC_LE: '(fz == 0 || (int32_t)(fn ^ fv) < 0)'}

CCS = 'eq ne hs lo mi pl vs vc hi ls ge lt gt le cs cc'.split()
COND_B = {'b' + c for c in CCS}
def base_mn(i):
    m = i.mnemonic
    if m.endswith('.w') or m.endswith('.n'): m = m[:-2]
    if i.cc not in (ARM_CC_AL, ARM_CC_INVALID) and m not in COND_B:
        head, dot, tail = m.partition('.')
        if head[-2:] in CCS and len(head) > 2: m = head[:-2] + dot + tail
    return m

def is_it(m): return m.startswith('it') and len(m) <= 5 and set(m) <= set('ite')

class Decoder:
    def __init__(self, img): self.img = img; self.cache = {}
    def at(self, a):
        i = self.cache.get(a)
        if i is not None: return i
        raw = self.img.get(a, 4) or self.img.get(a, 2)
        if not raw: return None
        for i in md.disasm(raw, a, 1):
            if is_it(base_mn(i)):
                # decode the whole IT block in one go so conditions are known
                n = len(base_mn(i)) - 1
                raw = self.img.get(a, 2 + 4 * n) or self.img.get(a, 2 + 2 * n)
                if not raw: return None
                seq = list(md.disasm(raw, a, n + 1))
                if len(seq) != n + 1: return None
                st = seq[0].bytes[0]
                for k, j in enumerate(seq):
                    self.cache[j.address] = j
                    j.in_it = k > 0; j.itstate = 0
                    if k > 0:
                        j.itstate = st
                        st = 0 if (st & 7) == 0 else (st & 0xe0) | ((st << 1) & 0x1f)
                return seq[0]
            i.in_it = False; i.itstate = 0
            self.cache[a] = i
            return i
        return None


class Func:
    def __init__(self, entry): self.entry = entry; self.blocks = {}; self.calls = set()

def explore(img, dec, entry, limit=40000, stops=frozenset()):
    f = Func(entry); work = [entry]; leaders = {entry}; n = 0; cmpin = {}
    while work:
        a = work.pop()
        if a in f.blocks: continue
        blk = []; f.blocks[a] = blk; pc = a; last_cmp = cmpin.get(a); its = 0
        while True:
            if pc != a and (pc in leaders or pc in stops):
                blk.append(('goto', pc)); break
            i = dec.at(pc)
            if i is None or i.id == 0:
                blk.append(('tcg', pc)); break
            n += 1
            if n > limit: return None
            m = base_mn(i); ops = i.operands; nxt = pc + i.size
            cond = i.cc not in (ARM_CC_AL, ARM_CC_INVALID)
            if is_it(m): pc = nxt; its = 1; continue
            blk.append(i); i.its = its; its = 0
            term = None
            if m == 'b' or m in COND_B:
                t = ops[0].imm & 0xffffffff
                term = [t, nxt] if cond else [t]
            elif m in ('cbz', 'cbnz'):
                term = [ops[1].imm & 0xffffffff, nxt]
            elif m == 'bl':
                f.calls.add(ops[0].imm & 0xffffffff); term = [nxt]
            elif m in ('blx', 'blxns'):
                term = [nxt]
            elif m in ('bx', 'bxns'):
                term = [nxt] if cond else []
            elif m in ('tbb', 'tbh'):
                sz = 1 if m == 'tbb' else 2; term = []
                if last_cmp is not None and ops[0].mem.base == ARM_REG_PC and last_cmp[0] == ops[0].mem.index:
                    tab = []
                    for k in range(last_cmp[1] + 1):
                        raw = img.get(nxt + k * sz, sz)
                        if raw is None: tab = None; break
                        tab.append(nxt + 2 * int.from_bytes(raw, 'little'))
                    if tab and all(img.seg(t) for t in tab):
                        i.table = tab; term = list(tab)
            elif m in ('pop', 'ldm') and any(o.type == ARM_OP_REG and o.reg == ARM_REG_PC for o in ops[(1 if m == 'ldm' else 0):]):
                term = [nxt] if cond else []
            elif m in ('udf', 'bkpt'):
                term = []
            elif ops and ops[0].type == ARM_OP_REG and ops[0].reg == ARM_REG_PC and \
                    m not in ('cmp', 'cmn', 'tst', 'teq', 'push', 'str', 'strb', 'strh', 'strd', 'vpush'):
                term = [nxt] if cond else []
            if m == 'cmp' and len(ops) == 2 and ops[1].type == ARM_OP_IMM and not cond:
                last_cmp = (ops[0].reg, ops[1].imm) if 0 <= ops[1].imm < 4096 else None
            elif m not in COND_B and m != 'it':
                if any(o.type == ARM_OP_REG for o in ops[:1]) and m not in ('cmp', 'tst', 'str', 'strb', 'strh', 'push'):
                    pass
            if term is not None:
                term = [t for t in term if img.seg(t)] if m not in ('tbb', 'tbh') else term
                i.succ = term
                for t in term:
                    if t in stops and t != entry: continue      # another function: leave to it
                    leaders.add(t); work.append(t)
                if m in ('bhi', 'bhs') and last_cmp: cmpin[nxt] = last_cmp
                break
            pc = nxt
    # split blocks at leaders discovered later
    for a in sorted(f.blocks):
        blk = f.blocks[a]
        for k, i in enumerate(blk):
            if k and not isinstance(i, tuple) and i.address in f.blocks:
                f.blocks[a] = blk[:k] + [('goto', i.address)]
                break
    return f

# ---------------------------------------------------------------- lifting

class Unsupported(Exception): pass

def rn(reg):
    if ARM_REG_R0 <= reg <= ARM_REG_R12: return 'r%d' % (reg - ARM_REG_R0)
    if reg == ARM_REG_SP: return 'AOT_SP'
    if reg == ARM_REG_LR: return 'r14'
    raise Unsupported('reg %d' % reg)

def sreg(reg):
    if ARM_REG_S0 <= reg <= ARM_REG_S31: return reg - ARM_REG_S0
    return None
def dreg(reg):
    if ARM_REG_D0 <= reg <= ARM_REG_D15: return reg - ARM_REG_D0
    return None

class Lifter:
    def __init__(self, img):
        self.img = img; self.ranges = []; self.uses_fp = False; self.dec = Decoder(img); self.stops = frozenset()

    def R(self, i, reg):
        if reg == ARM_REG_PC: return '0x%xu' % ((i.address + 4) & 0xffffffff)
        return rn(reg)

    def shifted(self, i, o):
        """(value expr, carry expr or None) of a register operand with its shift"""
        b = self.R(i, o.reg); t = o.shift.type; v = o.shift.value
        if t == ARM_SFT_INVALID or (t == ARM_SFT_LSL and v == 0): return b, None
        if t == ARM_SFT_LSL: return '(%s << %d)' % (b, v), '((%s >> %d) & 1)' % (b, 32 - v)
        if t == ARM_SFT_LSR:
            if v == 32 or v == 0: return '0u', '(%s >> 31)' % b
            return '(%s >> %d)' % (b, v), '((%s >> %d) & 1)' % (b, v - 1)
        if t == ARM_SFT_ASR:
            if v == 32 or v == 0: return '(uint32_t)((int32_t)%s >> 31)' % b, '(%s >> 31)' % b
            return '(uint32_t)((int32_t)%s >> %d)' % (b, v), '((%s >> %d) & 1)' % (b, v - 1)
        if t == ARM_SFT_ROR: return 'aot_ror(%s, %d)' % (b, v), '((%s >> %d) & 1)' % (b, v - 1)
        if t == ARM_SFT_RRX: return '((fc << 31) | (%s >> 1))' % b, '(%s & 1)' % b
        raise Unsupported('shift type %d' % t)

    def imm_carry(self, i):
        """carry out of a Thumb modified immediate, or None when unchanged"""
        if i.size != 4: return None
        hw1, hw2 = struct.unpack('<HH', i.bytes)
        if (hw1 & 0xfa00) != 0xf000 or (hw2 & 0x8000): return None
        imm12 = ((hw1 >> 10) & 1) << 11 | ((hw2 >> 12) & 7) << 8 | (hw2 & 0xff)
        if imm12 >> 10 == 0: return None
        return 'imm31'

    def src(self, i, o):
        if o.type == ARM_OP_IMM: return '0x%xu' % (o.imm & 0xffffffff), None
        if o.type == ARM_OP_REG: return self.shifted(i, o)
        raise Unsupported('operand type')

    def addr(self, i, o, extra=None):
        """(address expr, writeback statement or '')"""
        m = o.mem
        if m.base == ARM_REG_PC:
            base = '0x%xu' % ((i.address + 4) & ~3)
        else:
            base = rn(m.base)
        if m.index != 0:
            idx = rn(m.index)
            sh = m.lshift if m.lshift else (o.shift.value if o.shift.type == ARM_SFT_LSL else 0)
            if o.shift.type not in (ARM_SFT_INVALID, ARM_SFT_LSL): raise Unsupported('index shift')
            off = '(%s << %d)' % (idx, sh) if sh else idx
            ea = '(%s %s %s)' % (base, '-' if o.subtracted else '+', off)
            if i.writeback: raise Unsupported('reg writeback')
            return ea, ''
        d = m.disp
        if extra is not None:                    # post-indexed
            if m.base == ARM_REG_PC: raise Unsupported('pc post')
            return base, '%s = %s + 0x%xu;' % (base, base, extra & 0xffffffff)
        ea = '(%s + 0x%xu)' % (base, d & 0xffffffff) if d else base
        if i.writeback:
            if m.base == ARM_REG_PC: raise Unsupported('pc wb')
            return ea, '%s = ea;' % base
        return ea, ''

    def const_at(self, a, n):
        raw = self.img.get(a, n)
        if raw is None: raise Unsupported('literal outside image')
        self.ranges.append((a, n))
        return int.from_bytes(raw, 'little')

    # -- one instruction to C statements (without the condition wrapper)
    def insn(self, i):
        m = base_mn(i); ops = list(i.operands); out = []
        S = m in ('movs','mvns','ands','orrs','eors','bics','orns','adds','subs','rsbs','adcs','sbcs','negs','lsls','lsrs','asrs','rors','rrxs','muls')
        A = out.append
        def dst(o):
            if o.type != ARM_OP_REG or o.reg == ARM_REG_PC: raise Unsupported('dest')
            return rn(o.reg)
        def nz(v='res'): A('fn = fz = %s;' % v)
        if m in ('nop', 'dsb', 'isb', 'dmb', 'pld', 'pli', 'hint', 'yield'):
            return out
        if m[0] == 'v': return self.fp(i, m, ops)
        # ---- moves and logic
        if m in ('mov', 'movs', 'mvn', 'mvns', 'movw'):
            d = dst(ops[0]); v, c = self.src(i, ops[1])
            if ops[1].type == ARM_OP_IMM and self.imm_carry(i): c = '(%s >> 31)' % v
            if m.startswith('mvn'): v = '~%s' % v
            A('const uint32_t res = %s;' % v)
            if S or m in ('movs', 'mvns'):
                if c: A('fc = %s;' % c)
                nz()
            A('%s = res;' % d); return out
        if m == 'movt':
            d = dst(ops[0]); A('%s = (%s & 0xffffu) | 0x%xu;' % (d, d, (ops[1].imm & 0xffff) << 16)); return out
        if m == 'adr':
            d = dst(ops[0]); A('%s = 0x%xu;' % (d, (((i.address + 4) & ~3) + ops[1].imm) & 0xffffffff)); return out
        LOGIC = {'and': '&', 'orr': '|', 'eor': '^', 'bic': '& ~', 'orn': '| ~'}
        mm = m[:-1] if m.endswith('s') and m[:-1] in LOGIC else m
        if mm in LOGIC or m in ('tst', 'teq'):
            if m in ('tst', 'teq'):
                a = self.R(i, ops[0].reg); b, c = self.src(i, ops[1]); op = '&' if m == 'tst' else '^'; d = None; S = True
                io = ops[1]
            else:
                if len(ops) == 2: ops = [ops[0], ops[0], ops[1]]
                d = dst(ops[0]); a = self.R(i, ops[1].reg); b, c = self.src(i, ops[2]); op = LOGIC[mm]; io = ops[2]
            if io.type == ARM_OP_IMM and self.imm_carry(i): c = '(%s >> 31)' % b
            A('const uint32_t res = %s %s(%s);' % (a, op, b))
            if S:
                if c: A('fc = %s;' % c)
                nz()
            if d: A('%s = res;' % d)
            return out
        # ---- arithmetic
        ARITH = ('add', 'adds', 'sub', 'subs', 'rsb', 'rsbs', 'adc', 'adcs', 'sbc', 'sbcs', 'addw', 'subw', 'cmp', 'cmn', 'neg', 'negs')
        if m in ARITH:
            if m in ('cmp', 'cmn'):
                a = self.R(i, ops[0].reg); b, _ = self.src(i, ops[1]); d = None; S = True
                kind = 'sub' if m == 'cmp' else 'add'
            else:
                if len(ops) == 2: ops = [ops[0], ops[0], ops[1]]
                if ops[0].type == ARM_OP_REG and ops[0].reg == ARM_REG_PC: raise Unsupported('pc dest')
                d = dst(ops[0]); a = self.R(i, ops[1].reg)
                if ops[1].reg == ARM_REG_PC: a = '0x%xu' % ((i.address + 4) & ~3)
                b, _ = self.src(i, ops[2]); kind = m.rstrip('s') if m not in ('subs', 'adds', 'rsbs', 'adcs', 'sbcs') else m[:-1]
                if kind in ('addw',): kind = 'add'
                if kind in ('subw',): kind = 'sub'
                if kind == 'neg': kind = 'rsb'
                if m in ('adds', 'subs', 'rsbs', 'adcs', 'sbcs', 'negs'): S = True
            A('const uint32_t a = %s, b = %s;' % (a, b))
            if kind == 'add':
                A('const uint32_t res = a + b;')
                if S: A('fc = res < a; fv = (a ^ res) & (b ^ res);')
            elif kind == 'sub':
                A('const uint32_t res = a - b;')
                if S: A('fc = a >= b; fv = (a ^ b) & (a ^ res);')
            elif kind == 'rsb':
                A('const uint32_t res = b - a;')
                if S: A('fc = b >= a; fv = (b ^ a) & (b ^ res);')
            elif kind == 'adc':
                A('const uint64_t t = (uint64_t)a + b + fc; const uint32_t res = (uint32_t)t;')
                if S: A('fc = (uint32_t)(t >> 32); fv = (a ^ res) & (b ^ res);')
            elif kind == 'sbc':
                A('const uint32_t nb = ~b; const uint64_t t = (uint64_t)a + nb + fc; const uint32_t res = (uint32_t)t;')
                if S: A('fc = (uint32_t)(t >> 32); fv = (a ^ res) & (nb ^ res);')
            else: raise Unsupported(m)
            if S: nz()
            if d: A('%s = res;' % d)
            return out
        SH = {'lsl': 'aot_lsl', 'lsr': 'aot_lsr', 'asr': 'aot_asr', 'ror': 'aot_ror_r'}
        mm = m[:-1] if m.endswith('s') and m[:-1] in SH else m
        if mm in SH:
            if len(ops) == 2: ops = [ops[0], ops[0], ops[1]]
            d = dst(ops[0]); a = self.R(i, ops[1].reg)
            if ops[2].type == ARM_OP_IMM:
                o = type('o', (), {})(); o.reg = ops[1].reg
                o.shift = type('s', (), {})(); o.shift.value = ops[2].imm
                o.shift.type = {'lsl': ARM_SFT_LSL, 'lsr': ARM_SFT_LSR, 'asr': ARM_SFT_ASR, 'ror': ARM_SFT_ROR}[mm]
                v, c = self.shifted(i, o)
                A('const uint32_t res = %s;' % v)
                if S and c: A('fc = %s;' % c)
            else:
                A('uint32_t c = fc; const uint32_t res = %s(%s, %s & 0xff, &c);' % (SH[mm], a, rn(ops[2].reg)))
                if S: A('fc = c;')
            if S: nz()
            A('%s = res;' % d); return out
        if m in ('rrx', 'rrxs'):
            d = dst(ops[0]); a = self.R(i, ops[1].reg)
            A('const uint32_t a = %s; const uint32_t res = (fc << 31) | (a >> 1);' % a)
            if S: A('fc = a & 1;'); nz()
            A('%s = res;' % d); return out
        if m in ('mul', 'muls'):
            if len(ops) == 2: ops = [ops[0], ops[0], ops[1]]
            d = dst(ops[0]); A('const uint32_t res = %s * %s;' % (rn(ops[1].reg), rn(ops[2].reg)))
            if S: nz()
            A('%s = res;' % d); return out
        if m in ('mla', 'mls'):
            d = dst(ops[0]); A('%s = %s %s %s * %s;' % (d, rn(ops[3].reg), '+' if m == 'mla' else '-', rn(ops[1].reg), rn(ops[2].reg))); return out
        if m in ('umull', 'smull', 'umlal', 'smlal'):
            lo, hi = dst(ops[0]), dst(ops[1]); a, b = rn(ops[2].reg), rn(ops[3].reg)
            t = '(uint64_t)%s * %s' % (a, b) if m[0] == 'u' else '(uint64_t)((int64_t)(int32_t)%s * (int32_t)%s)' % (a, b)
            if m.endswith('lal'): t += ' + (((uint64_t)%s << 32) | %s)' % (hi, lo)
            A('const uint64_t t = %s; %s = (uint32_t)t; %s = (uint32_t)(t >> 32);' % (t, lo, hi)); return out
        if m in ('udiv', 'sdiv'):
            if len(ops) == 2: ops = [ops[0], ops[0], ops[1]]
            d = dst(ops[0]); a, b = rn(ops[1].reg), rn(ops[2].reg)
            if m == 'udiv': A('%s = %s ? %s / %s : 0;' % (d, b, a, b))
            else: A('%s = aot_sdiv(%s, %s);' % (d, a, b))
            return out
        if m in ('smulbb', 'smulbt', 'smultb', 'smultt'):
            d = dst(ops[0]); x = lambda r, h: '(int32_t)(int16_t)(%s%s)' % (rn(r), ' >> 16' if h == 't' else '')
            A('%s = (uint32_t)(%s * %s);' % (d, x(ops[1].reg, m[4]), x(ops[2].reg, m[5]))); return out
        if m == 'smlabb':
            d = dst(ops[0]); A('%s = %s + (uint32_t)((int32_t)(int16_t)%s * (int32_t)(int16_t)%s);' % (d, rn(ops[3].reg), rn(ops[1].reg), rn(ops[2].reg))); return out
        if m in ('uxtb', 'uxth', 'sxtb', 'sxth'):
            d = dst(ops[0]); v, _ = self.shifted(i, ops[1])
            cast = {'uxtb': '(uint8_t)', 'uxth': '(uint16_t)', 'sxtb': '(uint32_t)(int32_t)(int8_t)', 'sxth': '(uint32_t)(int32_t)(int16_t)'}[m]
            A('%s = %s(%s);' % (d, cast, v)); return out
        if m in ('uxtab', 'uxtah', 'sxtab', 'sxtah'):
            d = dst(ops[0]); v, _ = self.shifted(i, ops[2])
            cast = {'uxtab': '(uint8_t)', 'uxtah': '(uint16_t)', 'sxtab': '(uint32_t)(int32_t)(int8_t)', 'sxtah': '(uint32_t)(int32_t)(int16_t)'}[m]
            A('%s = %s + %s(%s);' % (d, rn(ops[1].reg), cast, v)); return out
        if m in ('ubfx', 'sbfx'):
            d = dst(ops[0]); lsb, w = ops[2].imm, ops[3].imm
            if m == 'ubfx': A('%s = (%s >> %d) & 0x%xu;' % (d, rn(ops[1].reg), lsb, (1 << w) - 1))
            else: A('%s = (uint32_t)((int32_t)(%s << %d) >> %d);' % (d, rn(ops[1].reg), 32 - lsb - w, 32 - w))
            return out
        if m == 'bfi':
            d = dst(ops[0]); lsb, w = ops[2].imm, ops[3].imm; mask = ((1 << w) - 1) << lsb
            A('%s = (%s & ~0x%xu) | ((%s << %d) & 0x%xu);' % (d, d, mask, rn(ops[1].reg), lsb, mask)); return out
        if m == 'bfc':
            d = dst(ops[0]); lsb, w = ops[1].imm, ops[2].imm
            A('%s &= ~0x%xu;' % (d, ((1 << w) - 1) << lsb)); return out
        if m == 'clz':
            A('%s = %s ? (uint32_t)__builtin_clz(%s) : 32;' % (dst(ops[0]), rn(ops[1].reg), rn(ops[1].reg))); return out
        if m == 'rbit': A('%s = aot_rbit(%s);' % (dst(ops[0]), rn(ops[1].reg))); return out
        if m == 'rev': A('%s = __builtin_bswap32(%s);' % (dst(ops[0]), rn(ops[1].reg))); return out
        if m in ('cpsid', 'cpsie'):
            if i.op_str.strip() not in ('i', 'f'): raise Unsupported('cps')
            A('AOT_SYS(0x%xu, aot_cps(env, %d, %d));' % (i.address, m == 'cpsid', i.op_str.strip() == 'f')); return out
        if m in ('mrs', 'msr'):
            SYSM = {'apsr': 0, 'ipsr': 5, 'msp': 8, 'psp': 9, 'primask': 16, 'basepri': 17, 'basepri_max': 18, 'faultmask': 19, 'control': 20}
            a, b = [x.strip() for x in i.op_str.split(',')]
            name = (b if m == 'mrs' else a).lower()
            if name not in SYSM or name == 'apsr': raise Unsupported('sysreg ' + name)
            if m == 'mrs': A('AOT_SYS(0x%xu, %s = aot_mrs(env, %d));' % (i.address, dst(ops[0]), SYSM[name]))
            else: A('AOT_SYS(0x%xu, aot_msr(env, %d, %s));' % (i.address, SYSM[name], rn(ops[-1].reg)))
            return out
        if m == 'wfi':
            A('AOT_SYS(0x%xu, aot_wfi(env));' % i.address); return out
        if m in ('usat', 'ssat'):
            d = dst(ops[0]); n = ops[1].imm; v, _ = self.shifted(i, ops[2])
            if m == 'usat': A('const int32_t x = (int32_t)(%s); const int32_t hi = (int32_t)0x%xu; uint32_t res = (uint32_t)x; if (x < 0) { res = 0; env->QF = 1; } else if (x > hi) { res = (uint32_t)hi; env->QF = 1; } %s = res;' % (v, (1 << n) - 1 if n < 32 else 0x7fffffff, d))
            else: A('const int32_t x = (int32_t)(%s); const int32_t hi = (int32_t)0x%xu; uint32_t res = (uint32_t)x; if (x < -hi - 1) { res = (uint32_t)(-hi - 1); env->QF = 1; } else if (x > hi) { res = (uint32_t)hi; env->QF = 1; } %s = res;' % (v, (1 << (n - 1)) - 1, d))
            return out
        if m == 'uadd8':
            d = dst(ops[0]); A('const uint32_t a = %s, b = %s; uint32_t res = 0, ge = 0; for (int k = 0; k < 4; k++) { const uint32_t t = ((a >> (8 * k)) & 0xff) + ((b >> (8 * k)) & 0xff); res |= (t & 0xff) << (8 * k); ge |= (t >> 8) << k; } env->GE = ge; %s = res;' % (rn(ops[1].reg), rn(ops[2].reg), d)); return out
        if m == 'sel':
            d = dst(ops[0]); A('const uint32_t a = %s, b = %s; uint32_t mask = 0; for (int k = 0; k < 4; k++) { if (env->GE & (1u << k)) mask |= 0xffu << (8 * k); } %s = (a & mask) | (b & ~mask);' % (rn(ops[1].reg), rn(ops[2].reg), d)); return out
        # ---- loads and stores
        LD = {'ldr': ('aot_ld32', ''), 'ldrb': ('aot_ld8', ''), 'ldrh': ('aot_ld16', ''),
              'ldrsb': ('aot_ld8', '(uint32_t)(int32_t)(int8_t)'), 'ldrsh': ('aot_ld16', '(uint32_t)(int32_t)(int16_t)')}
        ST = {'str': 'aot_st32', 'strb': 'aot_st8', 'strh': 'aot_st16'}
        if m in LD:
            if ops[0].reg == ARM_REG_PC: raise Unsupported('ldr pc')
            d = dst(ops[0]); fn, cast = LD[m]
            mo = ops[1]
            if mo.type != ARM_OP_MEM: raise Unsupported('ldr form')
            if mo.mem.base == ARM_REG_PC and mo.mem.index == 0 and len(ops) == 2 and not i.writeback:
                a = (((i.address + 4) & ~3) + mo.mem.disp) & 0xffffffff
                n = {'aot_ld32': 4, 'aot_ld16': 2, 'aot_ld8': 1}[fn]
                v = self.const_at(a, n)
                A('%s = %s0x%xu;' % (d, cast + '(' + {4: 'uint32_t', 2: 'uint16_t', 1: 'uint8_t'}[n] + ')' if cast else '', v)); return out
            ea, wb = self.addr(i, mo, ops[2].imm if len(ops) == 3 and ops[2].type == ARM_OP_IMM else None)
            if len(ops) == 3 and ops[2].type != ARM_OP_IMM: raise Unsupported('ldr post reg')
            A('const uint32_t ea = %s; const uint32_t v = %s%s(env, ea);' % (ea, cast, fn))
            if wb: A(wb)
            A('%s = v;' % d); return out
        if m in ST:
            if ops[0].reg == ARM_REG_PC: raise Unsupported('str pc')
            s = rn(ops[0].reg); mo = ops[1]
            if len(ops) == 3 and ops[2].type != ARM_OP_IMM: raise Unsupported('str post reg')
            ea, wb = self.addr(i, mo, ops[2].imm if len(ops) == 3 else None)
            A('const uint32_t ea = %s; const uint32_t v = %s;' % (ea, s))
            if wb: A(wb)
            A('%s(env, ea, v);' % ST[m]); return out
        if m == 'ldrex':
            ea, _ = self.addr(i, ops[1])
            A('const uint32_t ea = %s; const uint32_t v = aot_ld32(env, ea); env->exclusive_addr = ea; env->exclusive_val = v; %s = v;' % (ea, dst(ops[0]))); return out
        if m == 'strex':
            ea, _ = self.addr(i, ops[2])
            A('const uint32_t ea = %s; uint32_t fail = 1; if (env->exclusive_addr == ea) { aot_st32(env, ea, %s); fail = 0; } env->exclusive_addr = -1; %s = fail;' % (ea, rn(ops[1].reg), dst(ops[0]))); return out
        if m in ('ldrd', 'strd'):
            a, b = rn(ops[0].reg), rn(ops[1].reg)
            ea, wb = self.addr(i, ops[2], ops[3].imm if len(ops) == 4 else None)
            if m == 'ldrd':
                A('const uint32_t ea = %s; const uint32_t v0 = aot_ld32(env, ea), v1 = aot_ld32(env, ea + 4);' % ea)
                if wb: A(wb)
                A('%s = v0; %s = v1;' % (a, b))
            else:
                A('const uint32_t ea = %s; const uint32_t v0 = %s, v1 = %s;' % (ea, a, b))
                if wb: A(wb)
                A('aot_st32(env, ea, v0); aot_st32(env, ea + 4, v1);')
            return out
        if m in ('push', 'stmdb', 'stm', 'stmia'):
            if m == 'push': base = 'AOT_SP'; regs = ops; wb = True
            else: base = rn(ops[0].reg); regs = ops[1:]; wb = i.writeback
            names = [rn(o.reg) for o in regs]; n = len(names)
            dec = m in ('push', 'stmdb')
            A('const uint32_t ea = %s%s;' % (base, ' - %d' % (4 * n) if dec else ''))
            for k, r in enumerate(names): A('aot_st32(env, ea + %d, %s);' % (4 * k, r))
            if wb: A('%s = ea%s;' % (base, '' if dec else ' + %d' % (4 * n)))
            return out
        if m in ('pop', 'ldm', 'ldmia'):
            if m == 'pop': base = 'AOT_SP'; regs = ops; wb = True
            else: base = rn(ops[0].reg); regs = ops[1:]; wb = i.writeback
            n = len(regs); A('const uint32_t ea = %s;' % base)
            haspc = regs[-1].reg == ARM_REG_PC
            if haspc:
                A('const uint32_t t = aot_ld32(env, ea + %d);' % (4 * (n - 1)))
                A('AOT_TARGET(t, 0x%xu);' % i.address)
            loads = []
            for k, o in enumerate(regs):
                if o.reg == ARM_REG_PC: continue
                A('const uint32_t v%d = aot_ld32(env, ea + %d);' % (k, 4 * k)); loads.append((rn(o.reg), 'v%d' % k))
            if wb and base not in [l[0] for l in loads]: A('%s = ea + %d;' % (base, 4 * n))
            for r, v in loads: A('%s = %s;' % (r, v))
            if haspc: A('AOT_LEAVE(t & ~1u);')
            return out
        raise Unsupported(m)

    # -- floating point
    def fp(self, i, m, ops):
        out = []; A = out.append; self.uses_fp = True
        if '.' in m: op, ty = m.split('.', 1)
        else: op, ty = m, ''
        def S(o):
            k = sreg(o.reg) if o.type == ARM_OP_REG else None
            if k is None: raise Unsupported('sreg')
            return k
        def D(o):
            k = dreg(o.reg) if o.type == ARM_OP_REG else None
            if k is None: raise Unsupported('dreg')
            return k
        def getf(o): return 'aot_f(s%d)' % S(o)
        def setf(o, e): A('s%d = aot_u(%s);' % (S(o), e))
        def getd(o): k = D(o); return 'aot_d(s%d, s%d)' % (2 * k, 2 * k + 1)
        def setd(o, e): k = D(o); A('{ const uint64_t q = aot_ud(%s); s%d = (uint32_t)q; s%d = (uint32_t)(q >> 32); }' % (e, 2 * k, 2 * k + 1))
        dbl = ty == 'f64'
        get, put = (getd, setd) if dbl else (getf, setf)
        F = 'double' if dbl else 'float'
        if op in ('vadd', 'vsub', 'vmul', 'vdiv', 'vnmul') and ty in ('f32', 'f64'):
            if len(ops) == 2: ops = [ops[0], ops[0], ops[1]]
            c = {'vadd': '+', 'vsub': '-', 'vmul': '*', 'vdiv': '/', 'vnmul': '*'}[op]
            e = '%s %s %s' % (get(ops[1]), c, get(ops[2]))
            put(ops[0], '-(%s)' % e if op == 'vnmul' else e); return out
        if op in ('vfma', 'vfms', 'vfnma', 'vfnms', 'vmla', 'vmls', 'vnmla', 'vnmls') and ty in ('f32', 'f64'):
            d, n, mm_ = get(ops[0]), get(ops[1]), get(ops[2])
            fused = op in ('vfma', 'vfms', 'vfnma', 'vfnms')
            p = 'aot_fma%s' % ('d' if dbl else 'f') if fused else 'aot_mla%s' % ('d' if dbl else 'f')
            e = {'vfma': '%s(%s, %s, %s)' % (p, n, mm_, d), 'vfms': '%s(-%s, %s, %s)' % (p, n, mm_, d),
                 'vfnms': '%s(%s, %s, -%s)' % (p, n, mm_, d), 'vfnma': '%s(-%s, %s, -%s)' % (p, n, mm_, d),
                 'vmla': '%s(%s, %s, %s)' % (p, n, mm_, d), 'vmls': '%s(-%s, %s, %s)' % (p, n, mm_, d),
                 'vnmls': '%s(%s, %s, -%s)' % (p, n, mm_, d), 'vnmla': '%s(-%s, %s, -%s)' % (p, n, mm_, d)}[op]
            put(ops[0], e); return out
        if op in ('vneg', 'vabs', 'vsqrt') and ty in ('f32', 'f64'):
            src = ops[-1]
            if op == 'vsqrt': put(ops[0], '%s(%s)' % ('sqrt' if dbl else 'sqrtf', get(src))); return out
            if dbl:
                k, j = D(ops[0]), D(src)
                A('{ const uint32_t lo = s%d, hi = s%d; s%d = lo; s%d = %s; }' % (2 * j, 2 * j + 1, 2 * k, 2 * k + 1, 'hi ^ 0x80000000u' if op == 'vneg' else 'hi & 0x7fffffffu'))
            else:
                A('s%d = s%d %s;' % (S(ops[0]), S(src), '^ 0x80000000u' if op == 'vneg' else '& 0x7fffffffu'))
            return out
        if op in ('vmaxnm', 'vminnm') and ty in ('f32', 'f64'):
            put(ops[0], 'aot_%s%s(%s, %s)' % (op[1:4], 'd' if dbl else 'f', get(ops[1]), get(ops[2]))); return out
        if op.startswith('vsel') and ty in ('f32', 'f64'):
            cc = {'eq': ARM_CC_EQ, 'ge': ARM_CC_GE, 'gt': ARM_CC_GT, 'vs': ARM_CC_VS}[op[4:]]
            if dbl:
                a, b, k = D(ops[1]), D(ops[2]), D(ops[0])
                A('{ const int c = %s; const uint32_t lo = c ? s%d : s%d, hi = c ? s%d : s%d; s%d = lo; s%d = hi; }' % (CC[cc], 2 * a, 2 * b, 2 * a + 1, 2 * b + 1, 2 * k, 2 * k + 1))
            else:
                A('s%d = (%s) ? s%d : s%d;' % (S(ops[0]), CC[cc], S(ops[1]), S(ops[2])))
            return out
        if op in ('vcmp', 'vcmpe') and ty in ('f32', 'f64'):
            a = get(ops[0])
            b = ('0.0' if dbl else '0.0f') if ops[1].type != ARM_OP_REG else get(ops[1])
            A('fpnzcv = aot_fcmp%s(%s, %s);' % ('d' if dbl else 'f', a, b)); return out
        if op in ('vmrs', 'vmsr') and 'fpscr' in i.op_str.lower() and 'apsr' not in i.op_str.lower():
            r = rn([o for o in ops if o.type == ARM_OP_REG and (ARM_REG_R0 <= o.reg <= ARM_REG_R12)][0].reg)
            if op == 'vmrs': A('AOT_SYS(0x%xu, %s = aot_vmrs(env, fpnzcv));' % (i.address, r))
            else: A('AOT_SYS(0x%xu, fpnzcv = aot_vmsr(env, %s));' % (i.address, r))
            return out
        if op == 'vmrs':
            if 'apsr_nzcv' not in i.op_str.lower(): raise Unsupported('vmrs')
            A('fn = (fpnzcv & 8) << 28; fz = !(fpnzcv & 4); fc = (fpnzcv >> 1) & 1; fv = (fpnzcv & 1) << 31;'); return out
        if op == 'vmov':
            a, b = ops[0], ops[1]
            if len(ops) == 3:
                if dreg(ops[0].reg) is not None:
                    k = D(ops[0]); A('{ const uint32_t lo = %s, hi = %s; s%d = lo; s%d = hi; }' % (rn(ops[1].reg), rn(ops[2].reg), 2 * k, 2 * k + 1))
                elif dreg(ops[2].reg) is not None:
                    k = D(ops[2]); A('{ const uint32_t lo = s%d, hi = s%d; %s = lo; %s = hi; }' % (2 * k, 2 * k + 1, rn(ops[0].reg), rn(ops[1].reg)))
                else: raise Unsupported('vmov3')
                return out
            if ty in ('f32', 'f64'):
                if b.type == ARM_OP_FP:
                    if dbl: setd(a, repr(float(b.fp)))
                    else: A('s%d = 0x%xu;' % (S(a), struct.unpack('<I', struct.pack('<f', b.fp))[0]))
                elif dbl:
                    k, j = D(a), D(b); A('{ const uint32_t lo = s%d, hi = s%d; s%d = lo; s%d = hi; }' % (2 * j, 2 * j + 1, 2 * k, 2 * k + 1))
                else: A('s%d = s%d;' % (S(a), S(b)))
                return out
            if a.type == ARM_OP_REG and b.type == ARM_OP_REG:
                if sreg(a.reg) is not None and sreg(b.reg) is None and dreg(b.reg) is None: A('s%d = %s;' % (S(a), rn(b.reg))); return out
                if sreg(b.reg) is not None and sreg(a.reg) is None and dreg(a.reg) is None: A('%s = s%d;' % (rn(a.reg), S(b))); return out
                if sreg(a.reg) is not None and sreg(b.reg) is not None: A('s%d = s%d;' % (S(a), S(b))); return out
            raise Unsupported('vmov form')
        if op == 'vcvt' and len(ops) == 3 and ops[2].type == ARM_OP_IMM and ty in ('f32.s32', 'f32.u32', 's32.f32', 'u32.f32'):
            a, b, n = S(ops[0]), S(ops[1]), ops[2].imm
            if not 1 <= n <= 32: raise Unsupported('fbits')
            if ty == 'f32.s32': A('s%d = aot_u((float)((double)(int32_t)s%d * %r));' % (a, b, 2.0 ** -n))
            elif ty == 'f32.u32': A('s%d = aot_u((float)((double)s%d * %r));' % (a, b, 2.0 ** -n))
            elif ty == 's32.f32': A('s%d = (uint32_t)aot_d2s((double)aot_f(s%d) * %r);' % (a, b, 2.0 ** n))
            else: A('s%d = aot_d2u((double)aot_f(s%d) * %r);' % (a, b, 2.0 ** n))
            return out
        if op == 'vcvt' and len(ops) == 2:
            a, b = ops
            conv = {'f32.s32': ('f', 's%d = aot_u((float)(int32_t)s%d);'), 'f32.u32': ('f', 's%d = aot_u((float)s%d);'),
                    's32.f32': ('f', 's%d = (uint32_t)aot_f2s(aot_f(s%d));'), 'u32.f32': ('f', 's%d = aot_f2u(aot_f(s%d));')}
            if ty in conv: A(conv[ty][1] % (S(a), S(b))); return out
            if ty == 'f64.f32': setd(a, '(double)%s' % getf(b)); return out
            if ty == 'f32.f64': setf(a, '(float)%s' % getd(b)); return out
            if ty == 'f64.s32': setd(a, '(double)(int32_t)s%d' % S(b)); return out
            if ty == 'f64.u32': setd(a, '(double)s%d' % S(b)); return out
            if ty == 's32.f64': A('s%d = (uint32_t)aot_d2s(%s);' % (S(a), getd(b))); return out
            if ty == 'u32.f64': A('s%d = aot_d2u(%s);' % (S(a), getd(b))); return out
            raise Unsupported('vcvt ' + ty)
        if op in ('vrinta', 'vrintm', 'vrintp', 'vrintz') and ty == 'f32':
            f = {'vrinta': 'roundf', 'vrintm': 'floorf', 'vrintp': 'ceilf', 'vrintz': 'truncf'}[op]
            setf(ops[0], '%s(%s)' % (f, getf(ops[1]))); return out
        if op in ('vldr', 'vstr'):
            r = ops[0]; mo = ops[1]; isd = dreg(r.reg) is not None
            if mo.mem.base == ARM_REG_PC:
                if op == 'vstr': raise Unsupported('vstr pc')
                a = (((i.address + 4) & ~3) + mo.mem.disp) & 0xffffffff
                if isd:
                    k = D(r); A('s%d = 0x%xu; s%d = 0x%xu;' % (2 * k, self.const_at(a, 4), 2 * k + 1, self.const_at(a + 4, 4)))
                else: A('s%d = 0x%xu;' % (S(r), self.const_at(a, 4)))
                return out
            ea = '(%s + 0x%xu)' % (rn(mo.mem.base), mo.mem.disp & 0xffffffff)
            if op == 'vldr':
                if isd: k = D(r); A('{ const uint32_t ea = %s; s%d = aot_ld32(env, ea); s%d = aot_ld32(env, ea + 4); }' % (ea, 2 * k, 2 * k + 1))
                else: A('s%d = aot_ld32(env, %s);' % (S(r), ea))
            else:
                if isd: k = D(r); A('{ const uint32_t ea = %s; aot_st32(env, ea, s%d); aot_st32(env, ea + 4, s%d); }' % (ea, 2 * k, 2 * k + 1))
                else: A('aot_st32(env, %s, s%d);' % (ea, S(r)))
            return out
        if op in ('vpush', 'vpop', 'vldmia', 'vstmia', 'vldmdb', 'vstmdb'):
            if op in ('vpush', 'vpop'): base = 'AOT_SP'; regs = ops; wb = True
            else: base = rn(ops[0].reg); regs = ops[1:]; wb = i.writeback
            idx = []
            for o in regs:
                if dreg(o.reg) is not None: idx += [2 * D(o), 2 * D(o) + 1]
                else: idx.append(S(o))
            n = len(idx); dec = op in ('vpush', 'vldmdb', 'vstmdb'); load = op in ('vpop', 'vldmia', 'vldmdb')
            A('const uint32_t ea = %s%s;' % (base, ' - %d' % (4 * n) if dec else ''))
            for k, s in enumerate(idx):
                A('s%d = aot_ld32(env, ea + %d);' % (s, 4 * k) if load else 'aot_st32(env, ea + %d, s%d);' % (4 * k, s))
            if wb: A('%s = ea%s;' % (base, '' if dec else ' + %d' % (4 * n)))
            return out
        raise Unsupported(m)

    # -- a whole function
    def resolve(self, t):
        """follow long-branch veneers to the real target"""
        for _ in range(3):
            i = self.dec.at(t)
            if i is None or base_mn(i) != 'ldr' or len(i.operands) != 2: break
            o = i.operands
            if o[0].type != ARM_OP_REG or o[0].reg != ARM_REG_PC or o[1].mem.base != ARM_REG_PC or o[1].mem.index: break
            a = (((i.address + 4) & ~3) + o[1].mem.disp) & 0xffffffff
            v = self.img.u32(a)
            if v is None or not v & 1: break
            self.ranges.append((i.address, 4)); self.ranges.append((a, 4))
            t = v & ~1
        return t

    def function(self, f):
        self.ranges = []; self.uses_fp = False
        body = []; stats = collections.Counter(); labels = sorted(f.blocks)
        L = lambda a: 'L_%08x' % a
        def jump(frm, to):
            if to not in f.blocks:
                to = self.resolve(to)
                return 'AOT_TAIL(@F%08x@, 0x%xu);' % (to, to)
            if to <= frm: return 'AOT_BACK(0x%xu, %s);' % (to, L(to))
            return 'AOT_JUMP(0x%xu, %s);' % (to, L(to))
        for a in labels:
            blk = f.blocks[a]; lines = []; fp_checked = False; done = False
            for i in blk:
                if isinstance(i, tuple):
                    lines.append(jump(a, i[1]) if i[0] == 'goto' else 'AOT_TCG(0x%xu);' % i[1]); done = True; break
                m = base_mn(i); ops = i.operands; nxt = i.address + i.size
                cond = i.cc not in (ARM_CC_AL, ARM_CC_INVALID)
                self.ranges.append((i.address, i.size))
                if i.its: self.ranges.append((i.address - 2, 2))
                mark = len(lines)
                lines.append('AOT_I(%d);' % (1 + i.its))
                try:
                    if m in ('b', 'cbz', 'cbnz', 'bl', 'bx', 'blx') or m in COND_B: stats['ok'] += 1
                    if m == 'b' or m in COND_B:
                        t = ops[0].imm & 0xffffffff
                        if cond: lines.append('if (%s) { %s }' % (CC[i.cc], jump(i.address, t))); lines.append(jump(i.address, nxt) if nxt in f.blocks else 'AOT_LEAVE(0x%xu);' % nxt)
                        else: lines.append(jump(i.address, t))
                        done = True; break
                    if m in ('cbz', 'cbnz'):
                        t = ops[1].imm & 0xffffffff
                        lines.append('if (%s %s 0) { %s }' % (rn(ops[0].reg), '==' if m == 'cbz' else '!=', jump(i.address, t)))
                        lines.append(jump(i.address, nxt)); done = True; break
                    if m == 'bl':
                        t = self.resolve(ops[0].imm & 0xffffffff)
                        s = 'r14 = 0x%xu; AOT_CALL(@F%08x@, 0x%xu, 0x%xu); %s' % (nxt | 1, t, t, nxt, jump(i.address, nxt) if nxt in f.blocks else 'AOT_LEAVE(0x%xu);' % nxt)
                        lines.append('if (%s) { %s }' % (CC[i.cc], s) if cond else s)
                        if cond: lines.append(jump(i.address, nxt))
                        
                        done = True; break
                    if m in ('bx', 'blx'):
                        if ops[0].type != ARM_OP_REG: raise Unsupported('blx imm')
                        t = self.R(i, ops[0].reg)
                        if m == 'blx':
                            s = '{ const uint32_t t = %s; AOT_TARGET(t, 0x%xu); r14 = 0x%xu; AOT_CALLR(t & ~1u, 0x%xu); }' % (t, i.address, nxt | 1, nxt)
                            lines.append('if (%s) %s' % (CC[i.cc], s) if cond else s)
                            lines.append(jump(i.address, nxt) if nxt in f.blocks else 'AOT_LEAVE(0x%xu);' % nxt)
                        else:
                            s = '{ const uint32_t t = %s; AOT_TARGET(t, 0x%xu); AOT_LEAVE(t & ~1u); }' % (t, i.address)
                            lines.append('if (%s) %s' % (CC[i.cc], s) if cond else s)
                            if cond: lines.append(jump(i.address, nxt))
                        done = True; break
                    if m == 'ldr' and ops[0].type == ARM_OP_REG and ops[0].reg == ARM_REG_PC and (len(ops) == 2 and not i.writeback or len(ops) == 3 and ops[2].type == ARM_OP_IMM):
                        mo = ops[1]
                        if len(ops) == 3:
                            b = rn(mo.mem.base)
                            code = '{ const uint32_t t = aot_ld32(env, %s); AOT_TARGET(t, 0x%xu); %s += 0x%xu; AOT_LEAVE(t & ~1u); }' % (b, i.address, b, ops[2].imm & 0xffffffff)
                        elif mo.mem.base == ARM_REG_PC and mo.mem.index == 0:      # long-branch veneer
                            t = self.const_at((((i.address + 4) & ~3) + mo.mem.disp) & 0xffffffff, 4)
                            if not t & 1: raise Unsupported('arm target')
                            code = 'AOT_LEAVE(0x%xu);' % (t & ~1)
                        else:
                            ea, _ = self.addr(i, mo)
                            code = '{ const uint32_t t = aot_ld32(env, %s); AOT_TARGET(t, 0x%xu); AOT_LEAVE(t & ~1u); }' % (ea, i.address)
                        lines.append('if (%s) %s' % (CC[i.cc], code) if cond else code)
                        if cond: lines.append(jump(i.address, nxt))
                        stats['ok'] += 1; done = True; break
                    if m in ('tbb', 'tbh'):
                        tab = getattr(i, 'table', None)
                        if not tab: raise Unsupported('tbb bound')
                        self.ranges.append((nxt, len(tab) * (1 if m == 'tbb' else 2)))
                        idx = rn(ops[0].mem.index)
                        s = 'switch (%s) {' % idx
                        for k, t in enumerate(tab): s += ' case %d: %s' % (k, jump(i.address, t))
                        s += ' default: AOT_TCG_SELF(0x%xu); }' % i.address
                        lines.append(s); done = True; break
                    if getattr(i, 'in_it', False) and (m == 'pop' or m == 'ldm'):
                        pass
                    st = self.insn(i)
                    if m[0] == 'v' and not fp_checked:
                        lines.insert(mark, 'AOT_FP_ACCESS(0x%xu, 0x%x);' % (i.address - 2 * i.its, 0 if i.its else i.itstate)); fp_checked = True
                    code = ' '.join(st)
                    lines.append(('if (%s) { %s }' % (CC[i.cc], code) if cond else '{ %s }' % code) + ' /* %x %s %s */' % (i.address, i.mnemonic, i.op_str))
                    stats['ok'] += 1
                    if 'AOT_SYS(' in code and not i.in_it and not i.its and not hasattr(i, 'succ') and nxt not in f.blocks and nxt not in self.stops:
                        # own block, so execution can resume right after it
                        lines.append('AOT_JUMP(0x%xu, L_%08x);' % (nxt, nxt))
                        body.append((a, lines)); a = nxt; lines = []; fp_checked = False
                        continue
                    if hasattr(i, 'succ'):        # pop {pc} and the like
                        if cond: lines.append(jump(i.address, nxt))
                        done = True; break
                except (Unsupported, KeyError, IndexError, AttributeError) as e:
                    stats['tcg:' + m] += 1
                    del lines[mark:]
                    lines.append('AOT_TCG_IT(0x%xu, 0x%x); /* %s %s: %s */' % (i.address - 2 * i.its, 0 if i.its else i.itstate, i.mnemonic, i.op_str, e))
                    if hasattr(i, 'succ') or i.in_it or nxt in f.blocks or nxt in self.stops: done = True; break
                    # resume translated code right after the instruction the emulator runs
                    body.append((a, lines)); a = nxt; lines = []; fp_checked = False
            if not done: lines.append('AOT_TCG(0x%xu);' % (blk[-1].address + blk[-1].size))
            body.append((a, lines))
        return body, stats

def merge(ranges):
    out = []
    for a, n in sorted(set(ranges)):
        if out and a <= out[-1][0] + out[-1][1]:
            out[-1] = (out[-1][0], max(out[-1][1], a + n - out[-1][0]))
        else: out.append((a, n))
    return out

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-o', required=True); ap.add_argument('--ro', action='append', default=[])
    ap.add_argument('--files', type=int, default=8)
    ap.add_argument('--only', help='address range lo-hi of function entries to translate')
    ap.add_argument('--idle-point', action='append', default=[], type=lambda x: int(x, 0),
                    help='address the guest passes once per turn of its main loop; the standalone runtime may sleep there')
    a = ap.parse_args()
    idle_points = set(a.idle_point)
    segs = []
    for s in a.ro:
        f, b = s.split('@'); segs.append((int(b, 0), open(f, 'rb').read()))
    img = Image(segs); dec = Decoder(img)
    cand = set()
    for b, d in segs:
        for o in range(0, len(d) - 3, 4):
            v = struct.unpack_from('<I', d, o)[0]
            if v & 1 and v > 0x20 and img.seg(v - 1): cand.add(v - 1)
    work = sorted(cand); seen = set(); funcs = {}
    while work:
        e = work.pop()
        if e in seen: continue
        seen.add(e)
        f = explore(img, dec, e)
        if f is None: continue
        funcs[e] = f
        work += [c for c in f.calls if c not in seen and img.seg(c)]
    # second pass: every function stops at the entry of any other one, so no code is duplicated
    stops = frozenset(funcs)
    funcs = {e: explore(img, dec, e, stops=stops) for e in funcs}
    if a.only:
        lo, hi = [int(x, 16) for x in a.only.split('-')]
        funcs = {e: f for e, f in funcs.items() if lo <= e < hi}
    os.makedirs(a.o, exist_ok=True)
    lf = Lifter(img); total = collections.Counter(); owner = {}; table = []
    import io
    outs = [io.StringIO() for k in range(a.files)]
    for o in outs: o.write('/* Generated by lift.py. Do not edit. */\n#include "aot_rt.h"\n#include "aot_decl.h"\n\n')
    size = [0] * a.files; order = sorted(funcs); per = len(order) // a.files + 1
    lifted = {}; lf.stops = stops
    for e in sorted(funcs):
        body, stats = lf.function(funcs[e]); total.update(stats)
        if stats['ok']: lifted[e] = (body, list(lf.ranges))
    index = {e: k for k, e in enumerate(sorted(lifted))}
    pos = {e: k for k, e in enumerate(order)}
    def link(m):
        t = int(m.group(2), 16)
        if t in index: return '%s(aot_%08x, %d, 0x%xu' % (m.group(1), t, index[t], t)
        return 'AOT_NO%s(0, 0, 0x%xu' % (m.group(1)[4:], t)
    for e in sorted(lifted):
        body, lf.ranges = lifted[e]
        body = [(ba, [re.sub(r'(AOT_CALL|AOT_TAIL)\(@F([0-9a-f]{8})@, 0x[0-9a-f]+u', link, l) for l in ls]) for ba, ls in body]
        k = pos[e] // per; o = outs[k]; idx = len(table)
        name = 'aot_%08x' % e
        rg = merge(lf.ranges); crc = 0
        for ra, n in rg: crc = zlib.crc32(img.get(ra, n), crc)
        o.write('static const AotRange %s_rg[] = {%s};\n' % (name, ', '.join('{0x%xu, %d}' % r for r in rg)))
        text = '\n'.join(l for _, ls in body for l in ls)
        toks = set(re.findall(r'\b(?:r\d+|s\d+|fn|fz|fc|fv|fpnzcv)\b', text))
        gr = sorted(int(t[1:]) for t in toks if t[0] == 'r'); sr = sorted(int(t[1:]) for t in toks if t[0] == 's' and int(t[1:]) < 32)   # 's32' is a type in comments, not a register
        fl = [t for t in ('fn', 'fz', 'fc', 'fv') if t in toks]; FL = {'fn': 'NF', 'fz': 'ZF', 'fc': 'CF', 'fv': 'VF'}
        ent = ['uint32_t r%d = env->regs[%d];' % (k, k) for k in gr] + ['uint32_t s%d = AOT_S(env, %d);' % (k, k) for k in sr] + \
              ['uint32_t %s = env->%s;' % (t, FL[t]) for t in fl] + (['uint32_t fpnzcv = AOT_FPNZCV_GET(env);'] if 'fpnzcv' in toks else [])
        ext = ['env->regs[%d] = r%d;' % (k, k) for k in gr] + ['AOT_S(env, %d) = s%d;' % (k, k) for k in sr] + \
              ['env->%s = %s;' % (FL[t], t) for t in fl] + (['AOT_FPNZCV_SET(env, fpnzcv);'] if 'fpnzcv' in toks else [])
        o.write('#define AOT_SAVE() do { %s } while (0)\n#define AOT_LOAD() do { %s } while (0)\n' % (' '.join(ext), ' '.join(e_[9:] if e_.startswith('uint32_t ') else e_ for e_ in ent)))
        o.write('int %s(CPUARMState *env)\n{\n    const uint32_t pc = env->regs[15]; uint32_t npc = pc; int st = AOT_ST_OK;\n    %s\n    switch (pc) {\n' % (name, ' '.join(ent)))
        for ba, _ in body: o.write('    case 0x%xu: goto L_%08x;\n' % (ba, ba))
        o.write('    default: return AOT_ST_MISS;\n    }\n')
        for ba, lines in body:
            o.write('L_%08x: AOT_BLOCK();%s\n' % (ba, ' AOT_IDLE_POINT();' if ba in idle_points else ''))
            for l in lines: o.write('    ' + l + '\n')
            size[k] += len(lines)
            owner.setdefault(ba, idx)
        owner[e] = idx                 # a function's own entry always maps to it
        o.write('out:\n    AOT_SAVE();\n    env->regs[15] = npc;\n    return st;\n}\n#undef AOT_SAVE\n#undef AOT_LOAD\n')
        o.write('const AotFunc %s_desc = { %s, %s_rg, %d, 0x%xu, 0x%xu };\n\n' % (name, name, name, len(rg), crc, e))
        table.append(name)
    changed = 0
    for k, o in enumerate(outs):
        p = os.path.join(a.o, 'aot_gen_%d.c' % k); t = o.getvalue()
        if not os.path.exists(p) or open(p).read() != t: open(p, 'w').write(t); changed += 1
    print('files rewritten: %d of %d' % (changed, a.files))
    p = os.path.join(a.o, 'aot_decl.h'); t = ''.join('int %s(CPUARMState *env);\n' % n for n in table)
    if not os.path.exists(p) or open(p).read() != t: open(p, 'w').write(t)
    with open(os.path.join(a.o, 'aot_table.c'), 'w') as o:
        o.write('/* Generated by lift.py. Do not edit. */\n#include "aot_rt.h"\n\n')
        for n in table: o.write('extern const AotFunc %s_desc;\n' % n)
        o.write('\nconst AotFunc *const aot_funcs[] = {\n' + ''.join('    &%s_desc,\n' % n for n in table) + '};\nconst unsigned aot_nfuncs = %d;\n\n' % len(table))
        # block address -> function index + 1, one map per segment
        o.write('const AotMap aot_maps[] = {\n')
        maps = []
        for si, (b, d) in enumerate(segs):
            ent = sorted((ba, fi) for ba, fi in owner.items() if b <= ba < b + len(d))
            hi = (ent[-1][0] - b) // 2 + 1 if ent else 0
            arr = [0] * hi
            for ba, fi in ent: arr[(ba - b) // 2] = fi + 1
            maps.append(arr)
            o.write('    { 0x%xu, %d, aot_map_%d },\n' % (b, hi, si))
        o.write('};\nconst unsigned aot_nmaps = %d;\n' % len(segs))
        pre = ''
        for si, arr in enumerate(maps):
            pre += 'static const uint16_t aot_map_%d[] = {%s};\n' % (si, ','.join(map(str, arr)))
        o.seek(0); txt = o.read() if False else None
    # maps must be defined before use: rewrite the table file
    p = os.path.join(a.o, 'aot_table.c'); s = open(p).read()
    s = s.replace('const AotMap aot_maps[] = {', pre + '\nconst AotMap aot_maps[] = {')
    open(p, 'w').write(s)
    ok = total['ok']; bad = sum(v for k, v in total.items() if k != 'ok')
    print('functions %d, blocks %d, instructions translated %d, left to the emulator %d' % (len(table), len(owner), ok, bad))
    print('not translated:', ' '.join('%s:%d' % (k[4:], v) for k, v in total.most_common(40) if k != 'ok'))
    assert len(table) < 65535

if __name__ == '__main__': main()
