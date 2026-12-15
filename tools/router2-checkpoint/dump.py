#!/usr/bin/env python3
"""Extract a router2 checkpoint (format R2CKPT02) from a core of a running nextpnr.

Usage: python3 -I dump.py <core> <layout.json> <out.r2ck>

layout.json is written by gdb_layout.py (gdb on the *old* binary + the core). Everything is keyed
by meaning, not by the old binary's internal layout: wires and pips by (tile, index), nets and
timing ports by name. A newer binary with a different layout can load it (router2_checkpoint.inc).
numpy is used if available (faster), otherwise pure Python.
"""
import json
import os
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from corefile import Core  # noqa: E402

try:
    import numpy as np
except ImportError:  # pragma: no cover
    np = None

MASK = (1 << 64) - 1
MODES = {"serial": 0, "redo": 1, "boundary": 2}


def splitmix(x):
    x = (x + 0x9E3779B97F4A7C15) & MASK
    x = ((x ^ (x >> 30)) * 0xBF58476D1CE4E5B9) & MASK
    x = ((x ^ (x >> 27)) * 0x94D049BB133111EB) & MASK
    return x ^ (x >> 31)


def wire_set_hash(tiles_idx):
    """Order-independent hash of the set of (tile, index) wires: sum of splitmix64(tile<<32|index)."""
    if np is not None:
        t, i = tiles_idx
        x = (t.astype(np.uint32).astype(np.uint64) << np.uint64(32)) | i.astype(np.uint32).astype(np.uint64)
        with np.errstate(over='ignore'):
            x = x + np.uint64(0x9E3779B97F4A7C15)
            x = (x ^ (x >> np.uint64(30))) * np.uint64(0xBF58476D1CE4E5B9)
            x = (x ^ (x >> np.uint64(27))) * np.uint64(0x94D049BB133111EB)
            x = x ^ (x >> np.uint64(31))
            return int(np.sum(x, dtype=np.uint64))
    h = 0
    for t, i in tiles_idx:
        h = (h + splitmix(((t & 0xFFFFFFFF) << 32) | (i & 0xFFFFFFFF))) & MASK
    return h


class Strings:
    def __init__(self, core, table_ptr):
        self.c = core
        b, e = core.vec(table_ptr)
        self.b, self.n = b, (e - b) // 8
        self.cache = {}

    def get(self, idx):
        s = self.cache.get(idx)
        if s is None:
            if not (0 <= idx < self.n):
                raise KeyError('IdString %d out of range' % idx)
            sp = self.c.u64(self.b + 8 * idx)
            p, n = struct.unpack('<QQ', self.c.read(sp, 16))  # libstdc++ std::string: pointer, length
            s = self.c.read(p, n).decode('utf-8', 'replace')
            self.cache[idx] = s
        return s


def main():
    core_path, layout_path, out_path = sys.argv[1:4]
    L = json.load(open(layout_path))
    t0 = time.time()
    c = Core(core_path)
    R = L['router2_this']
    ro = L['router2_off']
    S = Strings(c, L['idstring_table_ptr'])
    strtab, strid = [], {}

    def sid(s):
        k = strid.get(s)
        if k is None:
            k = strid[s] = len(strtab)
            strtab.append(s)
        return k

    # nets: pointer -> udata -> name
    nb_, ne_ = c.vec(R + ro['nets_by_udata'])
    ptrs = list(struct.unpack('<%dQ' % ((ne_ - nb_) // 8), c.read(nb_, ne_ - nb_)))
    no = L['netinfo_off']
    names = []
    ptr_to_udata = {}
    for u, p in enumerate(ptrs):
        assert c.i32(p + no['udata']) == u, 'udata mismatch'
        ptr_to_udata[p] = u
        names.append(S.get(c.i32(p + no['name'])))
    n_nets = len(ptrs)

    # wires
    fb, fe = c.vec(R + ro['flat_wires'])
    wsz, wo = L['perwire_size'], L['perwire_off']
    n_wires = (fe - fb) // wsz
    sparse = []  # (tile, index, curr_cong, hist)
    reserved = 0
    if np is not None:
        raw = np.frombuffer(c.m, dtype=np.uint8, count=n_wires * wsz, offset=c.offset(fb, n_wires * wsz))
        raw = raw.reshape(n_wires, wsz)

        def col(off, dt):
            return raw[:, off:off + 4].copy().view(dt).reshape(n_wires)
        wt, wi = col(wo['w'], '<i4'), col(wo['w'] + 4, '<i4')
        cc, hist, res = col(wo['curr_cong'], '<i4'), col(wo['hist_cong_cost'], '<f4'), col(wo['reserved_net'], '<i4')
        whash = wire_set_hash((wt, wi))
        sel = np.nonzero((cc != 0) | (hist != np.float32(1.0)))[0]
        sparse = list(zip(wt[sel].tolist(), wi[sel].tolist(), cc[sel].tolist(), hist[sel].tolist()))
        reserved = int(np.count_nonzero(res != -1))
        del raw, wt, wi, cc, hist, res
    else:
        mv = memoryview(c.m)[c.offset(fb, n_wires * wsz):c.offset(fb, n_wires * wsz) + n_wires * wsz]
        h = 0
        ow, occ, oh, orv = wo['w'], wo['curr_cong'], wo['hist_cong_cost'], wo['reserved_net']
        for k in range(n_wires):
            base = k * wsz
            t, i = struct.unpack_from('<ii', mv, base + ow)
            ccv, = struct.unpack_from('<i', mv, base + occ)
            hv, = struct.unpack_from('<f', mv, base + oh)
            rv, = struct.unpack_from('<i', mv, base + orv)
            h = (h + splitmix(((t & 0xFFFFFFFF) << 32) | (i & 0xFFFFFFFF))) & MASK
            if ccv != 0 or hv != 1.0:
                sparse.append((t, i, ccv, hv))
            if rv != -1:
                reserved += 1
        whash = h
    print('wires %d set-hash %016x, %d non-default, %d reserved' % (n_wires, whash, len(sparse), reserved))

    # nets' state
    pn, po = L['pernet_size'], L['pernet_off']
    asz, ao = L['arc_size'], L['arc_off']
    esz = L['wentry_size']
    eW, eP, eC = L['wentry_wire'], L['wentry_pip'], L['wentry_count']
    nb, ne = c.vec(R + ro['nets'])
    assert (ne - nb) // pn == n_nets
    netrecs = []
    total = 0
    for u in range(n_nets):
        a = nb + u * pn
        rec = c.read(a, pn)
        src = struct.unpack_from('<ii', rec, po['src_wire'])
        eb, ee = struct.unpack_from('<QQ', rec, po['wires'] + L['dict_entries_off'])
        eraw = c.read(eb, ee - eb)
        ents = [struct.unpack_from('<ii', eraw, k + eW) + struct.unpack_from('<ii', eraw, k + eP) +
                struct.unpack_from('<i', eraw, k + eC) for k in range(0, len(eraw), esz)]
        ab, ae = struct.unpack_from('<QQ', rec, po['arcs'])
        users = []
        if ae > ab:
            outer = c.read(ab, ae - ab)
            for k in range(0, len(outer), 24):
                b, e = struct.unpack_from('<QQ', outer, k)
                araw = c.read(b, e - b)
                arcs = []
                for j in range(0, len(araw), asz):
                    sw = struct.unpack_from('<ii', araw, j + ao['sink_wire'])
                    bb = struct.unpack_from('<4i', araw, j + ao['bb'])
                    arcs.append((sw, bb, araw[j + ao['routed']], araw[j + ao['pre_routed']]))
                users.append(arcs)
        fields = (rec[po['bb_useless']], struct.unpack_from('<4i', rec, po['bb']),
                  struct.unpack_from('<4i', rec, po['base_bb']), struct.unpack_from('<4i', rec, po['pin_bb']),
                  struct.unpack_from('<i', rec, po['cx'])[0], struct.unpack_from('<i', rec, po['cy'])[0],
                  struct.unpack_from('<i', rec, po['hpwl'])[0], struct.unpack_from('<f', rec, po['max_crit'])[0],
                  struct.unpack_from('<i', rec, po['worst_slack'])[0], struct.unpack_from('<i', rec, po['fail_count'])[0],
                  struct.unpack_from('<i', rec, po['bb_expansions'])[0])
        netrecs.append((src, fields, users, ents))
        total += len(ents)

    # queue, serial bin, position
    qb, qe = c.vec(R + ro['route_queue'])
    queue = list(struct.unpack('<%di' % ((qe - qb) // 4), c.read(qb, qe - qb)))
    mode = L['mode']
    serial, mtfail, spos, fpos = [], [], 0, 0
    serial_rng = 0
    if mode == 'serial':
        tb, te = c.vec(L['tcs_vector'])
        tsz, to = L['tc_size'], L['tc_off']
        ntc = (te - tb) // tsz

        def tc_list(k, field):
            b, e = c.vec(tb + k * tsz + to[field])
            return [ptr_to_udata[p] for p in struct.unpack('<%dQ' % ((e - b) // 8), c.read(b, e - b))]
        serial = tc_list(ntc - 1, 'route_nets')
        for k in range(ntc - 1):
            mtfail += tc_list(k, 'failed_nets')
        serial_rng = c.u64(tb + (ntc - 1) * tsz + to['rng'])
        cur = L['current']
        if cur[0] == 'ptr':
            cu = ptr_to_udata[cur[1]]
        else:
            (st, si), (dt, di) = cur[1], cur[2]
            cand = [u for u in set(serial) | set(mtfail)
                    if tuple(netrecs[u][0]) == (st, si) and any(
                        a[0] == (dt, di) for arcs in netrecs[u][2] for a in arcs)]
            if len(cand) != 1:
                print('current net ambiguous (%r): redoing the iteration instead' % cand)
                cu = None
            else:
                cu = cand[0]
        if cu is None:
            mode = 'redo'
            serial, mtfail = [], []
        elif cu in serial:
            spos, fpos = serial.index(cu), 0
        elif cu in mtfail:
            spos, fpos = len(serial), mtfail.index(cu)
        else:
            print('current net %s not in the serial bin or retry list: redoing the iteration' % names[cu])
            mode = 'redo'
            serial, mtfail = [], []
        if mode == 'serial':
            print('serial bin %d nets, resume at %d (%s); MT failures %d, resume at %d' % (
                len(serial), spos, names[cu], len(mtfail), fpos))

    # timing
    pb, pe = c.vec(R + L['tmg_ports_off'] + L['dict_entries_off'])
    psz = L['pentry_size']
    praw = c.read(pb, pe - pb)
    ports = []
    for k in range(0, len(praw), psz):
        ci, pi = struct.unpack_from('<ii', praw, k + L['pentry_key'])
        crit, = struct.unpack_from('<f', praw, k + L['pentry_crit'])
        sl, = struct.unpack_from('<i', praw, k + L['pentry_slack'])
        ports.append((sid(S.get(ci)), sid(S.get(pi)), crit, sl))

    ctx_rng = c.u64(L['ctx_rngstate_addr'])
    for nm in names:
        sid(nm)
    print('nets %d, %d routed-wire entries, queue %d, timing ports %d, mode %s, iter %s' % (
        n_nets, total, len(queue), len(ports), mode, L['iter']))

    with open(out_path + '.tmp', 'wb') as f:
        w = f.write
        w(b'R2CKPT02')
        w(struct.pack('<qqQiiiiddQQ', n_wires, n_nets, whash, int(L['iter']), MODES[mode], L['mid_x'], L['mid_y'],
                      L['curr_cong_weight'], L['hist_cong_weight'], ctx_rng, serial_rng))
        w(b'STRINGS_' + struct.pack('<i', len(strtab)))
        for s in strtab:
            bs = s.encode()
            w(struct.pack('<i', len(bs)) + bs)

        def netlist(lst):
            return struct.pack('<i', len(lst)) + b''.join(struct.pack('<i', strid[names[u]]) for u in lst)
        w(b'QUEUE___' + netlist(queue))
        w(b'SERIAL__' + netlist(serial) + struct.pack('<i', spos))
        w(b'MTFAIL__' + netlist(mtfail) + struct.pack('<i', fpos))
        w(b'WIRES___' + struct.pack('<i', len(sparse)))
        w(b''.join(struct.pack('<iiif', *x) for x in sparse))
        w(b'NETS____' + struct.pack('<i', n_nets))
        for u, (src, fl, users, ents) in enumerate(netrecs):
            bbu, bb, base_bb, pin_bb, cx, cy, hpwl, mc, ws, fc, bx = fl
            w(struct.pack('<iiii4i4i4iiiifiiii', strid[names[u]], src[0], src[1], bbu, *bb, *base_bb, *pin_bb, cx, cy,
                          hpwl, mc, ws, fc, bx, len(users)))
            for arcs in users:
                w(struct.pack('<i', len(arcs)))
                for (sw, bb, r, p) in arcs:
                    w(struct.pack('<ii4iii', sw[0], sw[1], *bb, r, p))
            w(struct.pack('<i', len(ents)))
            w(b''.join(struct.pack('<iiiii', *e) for e in ents))
        w(b'TIMING__' + struct.pack('<i', len(ports)))
        w(b''.join(struct.pack('<iifi', *p) for p in ports))
        w(b'R2CKEND2')
    os.replace(out_path + '.tmp', out_path)
    print('wrote %s (%.1f MB) in %.1fs' % (out_path, os.path.getsize(out_path) / 1e6, time.time() - t0))


if __name__ == '__main__':
    main()
