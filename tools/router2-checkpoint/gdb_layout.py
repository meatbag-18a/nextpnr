# gdb Python script: find router2's state in a core of a running nextpnr (any build with debug
# info) and write its addresses, struct layouts and resume position as JSON.
#
#   gdb -q -batch -ex 'set pagination off' -ex 'py out_path="layout.json"' -x gdb_layout.py <binary> <core>
#
# Nothing here depends on line numbers or hand-captured addresses: Router2's `this` is taken
# from any frame of any thread whose function is a Router2 member, struct offsets come from the
# debug info, and the resume position is worked out from the frames (see "mode" below).
import json

import gdb

out = {"warnings": []}


def warn(msg):
    out["warnings"].append(msg)


def strip(t):
    return t.strip_typedefs()


def offsets(t, names):
    t = strip(t)
    res = {}
    for f in t.fields():
        if f.name in names and not f.is_base_class:
            res[f.name] = f.bitpos // 8
    missing = [n for n in names if n not in res]
    if missing:
        raise RuntimeError("type %s lacks fields %s" % (t, missing))
    return res


def all_offsets(t):
    t = strip(t)
    res = {}
    for f in t.fields():
        if f.name and not f.is_base_class and hasattr(f, "bitpos"):
            res[f.name] = f.bitpos // 8
    return res


def vec_elem(t):
    return strip(strip(t).template_argument(0))


def usable(v):
    try:
        return v is not None and not v.is_optimized_out
    except gdb.error:
        return False


def try_var(frame, name):
    try:
        v = frame.read_var(name)
        return v if usable(v) else None
    except (ValueError, gdb.error, RuntimeError):
        return None


# ---- walk all threads' frames --------------------------------------------------------------
threads = []
router_this = None
for inf in gdb.inferiors():
    for th in inf.threads():
        th.switch()
        frames = []
        f = gdb.newest_frame()
        while f is not None:
            try:
                name = f.name() or ""
            except gdb.error:
                name = ""
            frames.append((f, name))
            if "Router2::" in name and router_this is None:
                v = try_var(f, "this")
                if v is not None and int(v) != 0:
                    router_this = v
            f = f.older()
        threads.append((th, frames))

if router_this is None:
    # Not routing (packing, placement, timing, writing output...): describe where it is and stop.
    where = []
    for th, frames in threads:
        names = [n for f, n in frames if n][:12]
        where.append("thread %d: %s" % (th.num, " <- ".join(names)))
    out["in_router2"] = False
    out["where"] = where
    with open(out_path, "w") as fp:
        json.dump(out, fp, indent=1)
    print("gdb_layout: no router2 state in this core (not in Router2) -> %s" % out_path)
    raise SystemExit
out["in_router2"] = True

R = router_this.dereference()
RT = strip(R.type)
out["router2_this"] = int(router_this)

# ---- struct layouts --------------------------------------------------------------------------
roff = all_offsets(RT)
need = ["nets", "nets_by_udata", "flat_wires", "route_queue", "tmg", "ctx", "cfg", "curr_cong_weight",
        "hist_cong_weight", "mid_x", "mid_y"]
for n in need:
    if n not in roff:
        raise RuntimeError("Router2 has no member %s" % n)
out["router2_off"] = {n: roff[n] for n in need}

pernet = vec_elem(RT["nets"].type)
out["pernet_size"] = pernet.sizeof
out["pernet_off"] = offsets(pernet, ["src_wire", "wires", "arcs", "bb_useless", "bb", "cx", "cy", "hpwl", "max_crit",
                                     "worst_slack", "fail_count", "base_bb", "pin_bb", "bb_expansions"])
wdict = strip(pernet["wires"].type)
out["dict_entries_off"] = offsets(wdict, ["entries"])["entries"]
wentry = vec_elem(wdict["entries"].type)
out["wentry_size"] = wentry.sizeof
eo = offsets(wentry, ["udata", "next"])
pair = strip(wentry["udata"].type)
po = offsets(pair, ["first", "second"])
inner = strip(pair["second"].type)
io = offsets(inner, ["first", "second"])
out["wentry_wire"] = eo["udata"] + po["first"]
out["wentry_pip"] = eo["udata"] + po["second"] + io["first"]
out["wentry_count"] = eo["udata"] + po["second"] + io["second"]

arcvec = vec_elem(pernet["arcs"].type)
arc = vec_elem(arcvec)
out["arc_size"] = arc.sizeof
out["arc_off"] = offsets(arc, ["sink_wire", "bb", "routed", "pre_routed"])

perwire = vec_elem(RT["flat_wires"].type)
out["perwire_size"] = perwire.sizeof
out["perwire_off"] = offsets(perwire, ["w", "curr_cong", "hist_cong_cost", "reserved_net"])

netinfo = strip(vec_elem(RT["nets_by_udata"].type).target())
out["netinfo_off"] = offsets(netinfo, ["name", "udata"])

# timing analyser ports dict<CellPortKey, PerPort>
tmgT = strip(RT["tmg"].type)
toff = all_offsets(tmgT)
if "ports" not in toff:
    raise RuntimeError("TimingAnalyser has no `ports`")
out["tmg_ports_off"] = roff["tmg"] + toff["ports"]
pdict = strip(tmgT["ports"].type)
pentry = vec_elem(pdict["entries"].type)
out["pentry_size"] = pentry.sizeof
pe = offsets(pentry, ["udata"])
ppair = strip(pentry["udata"].type)
pp = offsets(ppair, ["first", "second"])
perport = strip(ppair["second"].type)
pport = offsets(perport, ["worst_crit", "worst_setup_slack"])
out["pentry_key"] = pe["udata"] + pp["first"]
out["pentry_crit"] = pe["udata"] + pp["second"] + pport["worst_crit"]
out["pentry_slack"] = pe["udata"] + pp["second"] + pport["worst_setup_slack"]

# thread context
tcT = None
try:
    tcT = strip(gdb.lookup_type(str(RT) + "::ThreadContext"))
except gdb.error:
    for th, frames in threads:
        for f, name in frames:
            if "Router2::route_net" in name or "Router2::router_thread" in name:
                v = try_var(f, "t")
                if v is not None:
                    tcT = strip(strip(v.type).target()) if strip(v.type).code == gdb.TYPE_CODE_REF else strip(v.type)
                    break
        if tcT is not None:
            break
if tcT is not None:
    out["tc_size"] = tcT.sizeof
    out["tc_off"] = offsets(tcT, ["route_nets", "failed_nets", "rng"])
else:
    warn("ThreadContext type not found")

# ---- scalars ---------------------------------------------------------------------------------
ctx = R["ctx"]
out["ctx"] = int(ctx)
C = ctx.dereference()
out["ctx_rngstate_addr"] = int(C["rngstate"].address)
out["idstring_table_ptr"] = int(C["idstring_idx_to_str"])  # std::vector<const std::string *> *
out["curr_cong_weight"] = float(R["curr_cong_weight"])
out["hist_cong_weight"] = float(R["hist_cong_weight"])
out["mid_x"] = int(R["mid_x"])
out["mid_y"] = int(R["mid_y"])
cfg = R["cfg"]
for k in ("init_curr_cong_weight", "curr_cong_mult", "hist_cong_weight", "bb_budget", "bb_margin_x", "bb_margin_y"):
    try:
        out["cfg_" + k] = float(cfg[k])
    except gdb.error:
        pass

# ---- where is it? ----------------------------------------------------------------------------
# mode "serial":   main thread in do_route -> route_net, current net found in the serial bin
#                  or in an MT bin's failure list (the retry loop); resume exactly there.
# mode "redo":     inside do_route but the position is unknown (threaded phase, or locals optimized
#                  out): redo this iteration's queue from the current routes.
# mode "boundary": router2 is running but not in do_route: start the next iteration.
iter_val = None
do_route_frame = None
route_net_frames = []
route_arc_frames = []
router_threads = 0
for th, frames in threads:
    in_rt = False
    for f, name in frames:
        if "Router2::operator()" in name and iter_val is None:
            v = try_var(f, "iter")
            if v is not None:
                iter_val = int(v)
        if "Router2::do_route" in name and do_route_frame is None:
            do_route_frame = f
        if "Router2::router_thread" in name:
            in_rt = True
        if "Router2::route_net" in name:
            route_net_frames.append((th, f))
        if "Router2::route_arc" in name:
            route_arc_frames.append((th, f))
    if in_rt:
        router_threads += 1

if iter_val is None and "cfg_curr_cong_mult" in out and out["cfg_curr_cong_mult"] > 0:
    iter_val = int(round((out["curr_cong_weight"] - out["cfg_init_curr_cong_weight"]) / out["cfg_curr_cong_mult"])) + 1
    warn("iteration taken from curr_cong_weight: %d" % iter_val)
out["iter"] = iter_val

mode = "boundary"
if do_route_frame is not None:
    mode = "redo"
    tcs = try_var(do_route_frame, "tcs")
    if router_threads > 0:
        warn("caught in the multi-threaded phase (%d router threads): redoing the iteration" % router_threads)
    elif tcs is None or "tc_size" not in out:
        warn("do_route's thread contexts are optimized out: redoing the iteration")
    else:
        out["tcs_vector"] = int(tcs.address)
        # identify the net being routed on the main thread
        cur = None
        for th, f in route_net_frames:
            v = try_var(f, "net")
            if v is not None:
                cur = ("ptr", int(v))
                break
        if cur is None:
            for th, f in route_arc_frames:
                v = try_var(f, "net")
                if v is not None:
                    cur = ("ptr", int(v))
                    break
                s, d = try_var(f, "src_wire"), try_var(f, "dst_wire")
                if s is not None and d is not None:
                    cur = ("wires", [int(s["tile"]), int(s["index"])], [int(d["tile"]), int(d["index"])])
                    break
        if cur is None:
            if route_net_frames:
                warn("the current net is optimized out: redoing the iteration")
            else:
                warn("main thread in do_route but not routing a net (between phases): redoing the iteration")
        else:
            mode = "serial"
            out["current"] = cur
out["mode"] = mode
out["router_threads"] = router_threads

with open(out_path, "w") as fp:
    json.dump(out, fp, indent=1)
print("gdb_layout: mode=%s iter=%s this=%#x warnings=%d -> %s" % (mode, iter_val, out["router2_this"],
                                                                  len(out["warnings"]), out_path))
