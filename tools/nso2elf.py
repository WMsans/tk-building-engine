"""NSO -> ELF64 AArch64 (ET_EXEC, base 0x7100000000, RELATIVE relocs applied) for IDA."""
import struct, sys

BASE = 0x7100000000

def lz4_block(src, size):
    dst = bytearray(); i = 0; n = len(src)
    while i < n:
        tok = src[i]; i += 1
        lit = tok >> 4
        if lit == 15:
            while True:
                b = src[i]; i += 1; lit += b
                if b != 255: break
        dst += src[i:i + lit]; i += lit
        if i >= n: break
        off = src[i] | src[i + 1] << 8; i += 2
        ml = tok & 15
        if ml == 15:
            while True:
                b = src[i]; i += 1; ml += b
                if b != 255: break
        ml += 4
        s = len(dst) - off
        if off >= ml: dst += dst[s:s + ml]
        else:
            for k in range(ml): dst.append(dst[s + k])
    assert len(dst) == size, (len(dst), size)
    return bytes(dst)

raw = open(sys.argv[1], 'rb').read()
assert raw[:4] == b'NSO0'
flags = struct.unpack_from('<I', raw, 0xC)[0]
segs = []
for i in range(3):
    fo, mo, ds = struct.unpack_from('<III', raw, 0x10 + i * 0x10)
    cs = struct.unpack_from('<I', raw, 0x60 + i * 4)[0]
    d = raw[fo:fo + cs]
    if flags & (1 << i): d = lz4_block(d, ds)
    segs.append((mo, d))
bss = struct.unpack_from('<I', raw, 0x3C)[0]
size = segs[2][0] + len(segs[2][1]) + bss
img = bytearray((size + 0xFFF) & ~0xFFF)
for o, d in segs: img[o:o + len(d)] = d

# apply RELA RELATIVE + RELR from MOD0 dynamic
u32 = lambda o: struct.unpack_from('<I', img, o)[0]
u64 = lambda o: struct.unpack_from('<Q', img, o)[0]
mod0 = u32(4); assert img[mod0:mod0 + 4] == b'MOD0'
dynoff = mod0 + struct.unpack_from('<i', img, mod0 + 4)[0]
dyn = {}; o = dynoff
while True:
    t, v = u64(o), u64(o + 8); o += 16
    if t == 0: break
    dyn.setdefault(t, v)
nrel = 0
if 7 in dyn:
    for k in range(dyn[8] // 24):
        off, info, add = struct.unpack_from('<QQq', img, dyn[7] + k * 24)
        if info & 0xFFFFFFFF == 1027:
            struct.pack_into('<Q', img, off, BASE + add); nrel += 1
if 0x24 in dyn:
    where = 0
    for k in range(dyn[0x23] // 8):
        e = u64(dyn[0x24] + k * 8)
        if not e & 1:
            struct.pack_into('<Q', img, e, BASE + u64(e)); nrel += 1; where = e + 8; continue
        for b in range(63):
            if e >> (b + 1) & 1:
                a = where + b * 8; struct.pack_into('<Q', img, a, BASE + u64(a)); nrel += 1
        where += 63 * 8

# ELF: header + 3 PT_LOAD, file image page-aligned at 0x1000
EH, PH = 64, 56
hdr = bytearray(0x1000)
struct.pack_into('<16sHHIQQQIHHHHHH', hdr, 0, b'\x7fELF\x02\x01\x01' + b'\0' * 9, 2, 183, 1,
                 BASE, EH, 0, 0, EH, PH, 3, 64, 0, 0)
perms = [5, 4, 6]
for i, (mo, d) in enumerate(segs):
    memsz = len(d) + (bss if i == 2 else 0)
    struct.pack_into('<IIQQQQQQ', hdr, EH + i * PH, 1, perms[i], 0x1000 + mo, BASE + mo, BASE + mo,
                     len(d), memsz, 0x1000)
open(sys.argv[2], 'wb').write(bytes(hdr) + bytes(img[:segs[2][0] + len(segs[2][1])]))
print('segs', [(hex(m), hex(len(d))) for m, d in segs], 'bss', hex(bss), 'relocs', nrel)
