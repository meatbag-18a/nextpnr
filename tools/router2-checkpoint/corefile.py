"""Minimal ELF64 core-file reader: map virtual addresses to file offsets via PT_LOAD segments."""
import mmap
import struct
import bisect


class Core:
    def __init__(self, path):
        self.f = open(path, 'rb')
        self.m = mmap.mmap(self.f.fileno(), 0, access=mmap.ACCESS_READ)
        m = self.m
        assert m[:4] == b'\x7fELF' and m[4] == 2, 'not ELF64'
        e_phoff, = struct.unpack_from('<Q', m, 0x20)
        e_phentsize, e_phnum = struct.unpack_from('<HH', m, 0x36)
        segs = []
        for i in range(e_phnum):
            p_type, p_flags, p_offset, p_vaddr, p_paddr, p_filesz, p_memsz, p_align = \
                struct.unpack_from('<IIQQQQQQ', m, e_phoff + i * e_phentsize)
            if p_type == 1:  # PT_LOAD
                segs.append((p_vaddr, p_memsz, p_filesz, p_offset))
        segs.sort()
        self.segs = segs
        self.starts = [s[0] for s in segs]

    def _seg(self, addr):
        i = bisect.bisect_right(self.starts, addr) - 1
        if i < 0:
            raise KeyError(hex(addr))
        v, memsz, filesz, off = self.segs[i]
        if not (v <= addr < v + memsz):
            raise KeyError('unmapped %x' % addr)
        return v, memsz, filesz, off

    def read(self, addr, n):
        if n == 0:
            return b''
        v, memsz, filesz, off = self._seg(addr)
        if addr + n > v + filesz:
            raise KeyError('read %x+%d beyond dumped segment (%x..%x)' % (addr, n, v, v + filesz))
        o = off + (addr - v)
        return self.m[o:o + n]

    def offset(self, addr, n):
        """File offset for a contiguous range (for numpy.frombuffer on the mmap)."""
        v, memsz, filesz, off = self._seg(addr)
        if addr + n > v + filesz:
            raise KeyError('range %x+%d beyond dumped segment' % (addr, n))
        return off + (addr - v)

    def u64(self, a): return struct.unpack('<Q', self.read(a, 8))[0]
    def i32(self, a): return struct.unpack('<i', self.read(a, 4))[0]
    def f32(self, a): return struct.unpack('<f', self.read(a, 4))[0]
    def f64(self, a): return struct.unpack('<d', self.read(a, 8))[0]

    def vec(self, a):
        """libstdc++ std::vector: (begin, end, cap)."""
        b, e, c = struct.unpack('<QQQ', self.read(a, 24))
        return b, e


def notes(core):
    """Yield (type, name, desc bytes) of the core's PT_NOTE entries."""
    m = core.m
    e_phoff, = struct.unpack_from('<Q', m, 0x20)
    e_phentsize, e_phnum = struct.unpack_from('<HH', m, 0x36)
    for i in range(e_phnum):
        p_type, p_flags, p_offset, p_vaddr, p_paddr, p_filesz, p_memsz, p_align = \
            struct.unpack_from('<IIQQQQQQ', m, e_phoff + i * e_phentsize)
        if p_type != 4:  # PT_NOTE
            continue
        o, end = p_offset, p_offset + p_filesz
        while o + 12 <= end:
            namesz, descsz, ntype = struct.unpack_from('<III', m, o)
            o += 12
            name = bytes(m[o:o + namesz]).rstrip(b'\0')
            o += (namesz + 3) & ~3
            desc = bytes(m[o:o + descsz])
            o += (descsz + 3) & ~3
            yield ntype, name, desc


def process_args(core):
    """Recover argv and the environment of the dumped process from its initial stack.

    The kernel lays out [argc][argv...][0][envp...][0][auxv...] at the top of the stack; the auxv
    copy is in the NT_AUXV note, so find it in the stack and walk back. Falls back to the
    80-character NT_PRPSINFO command line (split on spaces) if that fails."""
    auxv, psargs = None, None
    for ntype, name, desc in notes(core):
        if ntype == 6 and name == b'CORE':
            auxv = desc
        elif ntype == 3 and name == b'CORE' and len(desc) >= 136:
            psargs = desc[56:136].split(b'\0')[0].decode(errors='replace')
    if auxv:
        vals = dict(struct.iter_unpack('<QQ', auxv[:len(auxv) // 16 * 16]))
        execfn = vals.get(31)  # AT_EXECFN points into the stack strings
        try:
            v, memsz, filesz, off = core._seg(execfn)
            blob = core.m[off:off + filesz]
            at = blob.find(auxv[:64])
            if at > 0 and at % 8 == 0:
                p = v + at - 8
                assert core.u64(p) == 0
                p -= 8
                envp = []
                while core.u64(p) != 0:
                    envp.append(core.u64(p))
                    p -= 8
                p -= 8
                argv = []
                while core.u64(p) != len(argv):
                    argv.append(core.u64(p))
                    p -= 8
                    if len(argv) > 100000:
                        raise ValueError('argc not found')

                def cstr(a):
                    v2, _, fs, o2 = core._seg(a)
                    rel = a - v2
                    endp = core.m.find(b'\0', o2 + rel, o2 + fs)
                    return core.m[o2 + rel:endp].decode(errors='replace')
                argv = [cstr(a) for a in reversed(argv)]
                env = {}
                for a in reversed(envp):
                    s = cstr(a)
                    if '=' in s:
                        k, val = s.split('=', 1)
                        env[k] = val
                return argv, env, 'stack'
        except (KeyError, AssertionError, ValueError, TypeError):
            pass
    if psargs:
        return psargs.split(), {}, 'psinfo (first 80 characters only)'
    return None, {}, 'none'
