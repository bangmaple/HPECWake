#!/usr/bin/env python3
"""Assemble SSDT-HPECWAKE.aml (see SSDT-HPECWAKE.dsl) by hand, then decode it back as a check."""
import struct, sys
def pkglen(body):                       # PkgLength covers itself + body
    n = len(body) + 1
    if n < 0x40: return bytes([n]) + body
    n = len(body) + 2
    if n < 0x1000: return bytes([0x40 | (n & 0xF), n >> 4]) + body
    n = len(body) + 3
    return bytes([0x80 | (n & 0xF), (n >> 4) & 0xFF, n >> 12]) + body
def seg(s): assert len(s) == 4; return s.encode()
def string(s): return b'\x0D' + s.encode() + b'\x00'
def byte(v): return b'\x00' if v == 0 else (b'\x01' if v == 1 else b'\x0A' + bytes([v]))
def ret(x): return b'\xA4' + x
def if_(pred, body): return b'\xA0' + pkglen(pred + body)
def method(name, nargs, body): return b'\x14' + pkglen(seg(name) + bytes([nargs]) + body)
def package(*els): return b'\x12' + pkglen(bytes([len(els)]) + b''.join(els))
osi = seg('_OSI') + string('Darwin')
sta = method('_STA', 0, if_(osi, ret(byte(0x0F))) + ret(byte(0)))
prw = method('_PRW', 0, if_(osi, ret(package(byte(0x6E), byte(3)))) + ret(package(byte(0x6E), byte(0))))
dev = b'\x5B\x82' + pkglen(seg('ECWK') + b'\x08' + seg('_HID') + string('HPEC0001') + sta + prw)
scope = b'\x10' + pkglen(b'\\' + b'\x2F\x03' + b'_SB_PC00LPCB' + dev)
hdr = bytearray(b'SSDT' + struct.pack('<I', 36 + len(scope)) + bytes([2, 0]) + b'HPQ   ' + b'ECWAKE  ' +
                struct.pack('<I', 0x1000) + b'INTL' + struct.pack('<I', 0x20200925))
aml = hdr + scope
aml[9] = (-sum(aml)) & 0xFF
assert sum(aml) & 0xFF == 0 and len(hdr) == 36
open(sys.argv[1] if len(sys.argv) > 1 else 'SSDT-HPECWAKE.aml', 'wb').write(aml)

# ---- decode check: walk the tree and print it ----
def rdlen(b, i):
    lead = b[i]; n = lead >> 6
    if n == 0: return lead & 0x3F, i + 1, i
    v = lead & 0xF
    for k in range(n): v |= b[i + 1 + k] << (4 + 8 * k)
    return v, i + 1 + n, i
def dump(b, i, end, ind):
    while i < end:
        op = b[i]
        if op == 0x10 or op == 0x14 or op == 0xA0 or op == 0x12 or (op == 0x5B and b[i+1] == 0x82):
            o = i + (2 if op == 0x5B else 1)
            ln, j, st = rdlen(b, o); e = st + ln
            if op == 0x10:
                assert b[j:j+3] == b'\\\x2f\x03'; print(ind + 'Scope(\\' + b[j+3:j+15].decode() + ')'); j += 15
            elif op == 0x5B: print(ind + 'Device(' + b[j:j+4].decode() + ')'); j += 4
            elif op == 0x14: print(ind + 'Method(%s, %d)' % (b[j:j+4].decode(), b[j+4])); j += 5
            elif op == 0xA0: print(ind + 'If'); 
            elif op == 0x12: print(ind + 'Package(%d)' % b[j]); j += 1
            dump(b, j, e, ind + '  '); i = e
        elif op == 0x08: print(ind + 'Name(' + b[i+1:i+5].decode() + ')'); i += 5
        elif op == 0x0D:
            z = b.index(0, i + 1); print(ind + '"' + b[i+1:z].decode() + '"'); i = z + 1
        elif op == 0xA4: print(ind + 'Return'); i += 1
        elif op == 0x0A: print(ind + '0x%02X' % b[i+1]); i += 2
        elif op in (0, 1): print(ind + ('Zero' if op == 0 else 'One')); i += 1
        elif chr(op) == '_' or chr(op).isupper():
            print(ind + 'Call ' + b[i:i+4].decode()); i += 4
        else: raise SystemExit('bad opcode 0x%02x at %d' % (op, i))
print('length', len(aml), 'checksum ok')
dump(aml, 36, len(aml), '')
