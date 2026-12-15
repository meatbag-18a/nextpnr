// Resume router2 from a checkpoint of another (older) nextpnr process.  Included inside
// struct Router2 (router2.cc).  See tools/router2-checkpoint/README.md.
//
// NEXTPNR_ROUTER2_LOAD_CHECKPOINT=<file>: after setup, restore the routing state from <file>
// (written by tools/router2-checkpoint/dump.py from a core of the old process) and carry on from there.
// Unset, none of this runs.
//
// The file describes the routing problem's state by meaning, not by the old binary's layout:
// wires and pips by (tile, index), nets and timing ports by name.  So any binary that routes the
// same problem (same chipdb, same netlist and placement) can load it.  What must match is checked
// and reported: the chipdb's wire set (hash), and per net the source and sink wires.

struct CkptReader
{
    FILE *f = nullptr;
    const char *path;
    explicit CkptReader(const char *p) : path(p)
    {
        f = fopen(p, "rb");
        if (!f)
            log_error("checkpoint: cannot open %s\n", p);
    }
    ~CkptReader()
    {
        if (f)
            fclose(f);
    }
    void raw(void *d, size_t n)
    {
        if (n && fread(d, 1, n, f) != n)
            log_error("checkpoint: %s is truncated\n", path);
    }
    template <typename T> T get()
    {
        T v;
        raw(&v, sizeof(T));
        return v;
    }
    int32_t i32() { return get<int32_t>(); }
    void magic(const char *m)
    {
        char b[8];
        raw(b, 8);
        if (memcmp(b, m, 8) != 0)
            log_error("checkpoint: %s: bad section marker, expected %.8s\n", path, m);
    }
    BoundingBox bb()
    {
        BoundingBox b;
        b.x0 = i32();
        b.y0 = i32();
        b.x1 = i32();
        b.y1 = i32();
        return b;
    }
    WireId wire()
    {
        int32_t t = i32(), i = i32();
        return WireId(t, i);
    }
    PipId pip()
    {
        int32_t t = i32(), i = i32();
        return PipId(t, i);
    }
};

static uint64_t ckpt_splitmix(uint64_t x)
{
    x += 0x9E3779B97F4A7C15ULL;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ULL;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBULL;
    return x ^ (x >> 31);
}

// Order-independent hash of the routing graph's wire set (mirrored in dump.py).
uint64_t ckpt_wire_set_hash()
{
    uint64_t h = 0;
    for (auto &wd : flat_wires)
        h += ckpt_splitmix((uint64_t(uint32_t(wd.w.tile)) << 32) | uint64_t(uint32_t(wd.w.index)));
    return h;
}

// The only two places that know how this binary indexes its per-wire data.
int ckpt_wire_idx(WireId w)
{
    try {
        return wire_to_idx.at(w);
    } catch (const std::out_of_range &) {
        return -1;
    }
}
PerWireData &ckpt_wire_data(int idx) { return flat_wires.at(idx); }

enum
{
    CKPT_SERIAL = 0,   // resume the serial bin / MT-failure retry exactly where it stopped
    CKPT_REDO = 1,     // inside do_route at an unknown position: route this iteration's queue again
    CKPT_BOUNDARY = 2, // outside do_route: start the next iteration
};
bool ckpt_active = false;
int ckpt_mode = -1;
std::vector<int> ckpt_serial, ckpt_mt_failed;
int ckpt_spos = 0, ckpt_fpos = 0;
uint64_t ckpt_serial_rng = 0;

// Called once after setup and the initial timing analysis.  Returns the iteration to run next.
int ckpt_maybe_load(int iter)
{
    const char *path = getenv("NEXTPNR_ROUTER2_LOAD_CHECKPOINT");
    if (!path || !*path)
        return iter;
    auto t0 = std::chrono::steady_clock::now();
    CkptReader r(path);
    r.magic("R2CKPT02");
    int64_t n_wires = r.get<int64_t>(), n_nets_file = r.get<int64_t>();
    uint64_t whash = r.get<uint64_t>();
    int c_iter = r.i32(), mode = r.i32(), c_mid_x = r.i32(), c_mid_y = r.i32();
    double ccw = r.get<double>(), hcw = r.get<double>();
    uint64_t ctx_rng = r.get<uint64_t>();
    ckpt_serial_rng = r.get<uint64_t>();
    static const char *mode_names[] = {"serial", "redo", "boundary"};
    if (mode < 0 || mode > 2)
        log_error("checkpoint: unknown mode %d\n", mode);
    log_info("checkpoint: %s: iteration %d, mode %s, %lld nets, %lld wires\n", path, c_iter, mode_names[mode],
             (long long)n_nets_file, (long long)n_wires);

    // The routing graph must be the same: same wire set.
    uint64_t my_hash = ckpt_wire_set_hash();
    if (n_wires != int64_t(flat_wires.size()) || my_hash != whash)
        log_error("checkpoint: the routing graph differs: file has %lld wires (hash %016llx), this chipdb %d (hash "
                  "%016llx). Use the same chipdb as the run the checkpoint came from.\n",
                  (long long)n_wires, (unsigned long long)whash, int(flat_wires.size()),
                  (unsigned long long)my_hash);
    if (c_mid_x != mid_x || c_mid_y != mid_y)
        log_warning("checkpoint: partition split point differs (file %d,%d here %d,%d)\n", c_mid_x, c_mid_y, mid_x,
                    mid_y);

    r.magic("STRINGS_");
    std::vector<std::string> strs(r.i32());
    for (auto &s : strs) {
        s.resize(r.i32());
        r.raw(&s[0], s.size());
    }
    // file net -> this binary's net (udata), by name; -1 if missing
    auto net_by_name = [&](int sidx) -> int {
        auto fnd = ctx->nets.find(ctx->id(strs.at(sidx)));
        return fnd == ctx->nets.end() ? -1 : fnd->second->udata;
    };
    int missing_in_lists = 0;
    auto read_netlist = [&](std::vector<int> &out) {
        int n = r.i32();
        out.clear();
        for (int i = 0; i < n; i++) {
            int u = net_by_name(r.i32());
            if (u < 0)
                ++missing_in_lists;
            else
                out.push_back(u);
        }
    };
    r.magic("QUEUE___");
    read_netlist(route_queue);
    r.magic("SERIAL__");
    read_netlist(ckpt_serial);
    ckpt_spos = r.i32();
    r.magic("MTFAIL__");
    read_netlist(ckpt_mt_failed);
    ckpt_fpos = r.i32();

    // Wires: history cost; the dumped present congestion is kept for the consistency check.
    r.magic("WIRES___");
    for (auto &wd : flat_wires) {
        wd.curr_cong = 0;
        wd.hist_cong_cost = 1.0f;
        wd.pip_fwd = wd.pip_bwd = PipId();
        wd.cost_fwd = wd.cost_bwd = PerWireData::NOT_VISITED;
    }
    int n_w = r.i32();
    std::vector<std::pair<int, int>> dumped_cong;
    dumped_cong.reserve(n_w);
    for (int i = 0; i < n_w; i++) {
        WireId w = r.wire();
        int cc = r.i32();
        float h = r.get<float>();
        int idx = ckpt_wire_idx(w);
        if (idx < 0)
            log_error("checkpoint: wire %d/%d is not in this routing graph\n", w.tile, w.index);
        ckpt_wire_data(idx).hist_cong_cost = h;
        dumped_cong.emplace_back(idx, cc);
    }

    // Nets, by name.  A net whose source or sinks differ (a changed netlist or placement) is
    // left unrouted and queued; too many such nets means it is a different design.
    r.magic("NETS____");
    int n_nets_in = r.i32();
    std::vector<bool> restored(nets.size(), false);
    int mismatched = 0, not_here = 0;
    int64_t total_wires = 0, routed_arcs = 0, unrouted_arcs = 0;
    std::vector<std::string> mismatch_examples;
    for (int k = 0; k < n_nets_in; k++) {
        int u = net_by_name(r.i32());
        WireId src = r.wire();
        int bb_useless = r.i32();
        BoundingBox bb = r.bb(), base_bb = r.bb(), pin_bb = r.bb();
        int cx = r.i32(), cy = r.i32(), hpwl = r.i32();
        float max_crit = r.get<float>();
        int worst_slack = r.i32(), fail_count = r.i32(), bb_exp = r.i32();
        int n_users = r.i32();
        bool ok = u >= 0 && nets.at(u).src_wire == src && int(nets.at(u).arcs.size()) == n_users;
        if (u < 0)
            ++not_here;
        std::vector<std::vector<std::tuple<WireId, BoundingBox, bool, bool>>> arcs(n_users);
        for (int i = 0; i < n_users; i++) {
            int n_phys = r.i32();
            for (int j = 0; j < n_phys; j++) {
                WireId sink = r.wire();
                BoundingBox abb = r.bb();
                bool routed = r.i32() != 0, pre = r.i32() != 0;
                arcs[i].emplace_back(sink, abb, routed, pre);
            }
            if (ok && (int(nets.at(u).arcs.at(i).size()) != n_phys))
                ok = false;
            for (int j = 0; ok && j < n_phys; j++)
                if (nets.at(u).arcs.at(i).at(j).sink_wire != std::get<0>(arcs[i][j]))
                    ok = false;
        }
        int n_nw = r.i32();
        std::vector<std::tuple<WireId, PipId, int>> ents;
        ents.reserve(n_nw);
        for (int i = 0; i < n_nw; i++) {
            WireId w = r.wire();
            PipId p = r.pip();
            int cnt = r.i32();
            ents.emplace_back(w, p, cnt);
        }
        if (u < 0)
            continue;
        if (!ok) {
            if (mismatch_examples.size() < 5)
                mismatch_examples.push_back(ctx->nameOf(nets_by_udata.at(u)));
            ++mismatched;
            continue; // stays as set up (unrouted); queued below
        }
        auto &nd = nets.at(u);
        nd.bb_useless = bb_useless;
        nd.bb = bb;
        nd.base_bb = base_bb;
        nd.pin_bb = pin_bb;
        nd.cx = cx;
        nd.cy = cy;
        nd.hpwl = hpwl;
        nd.max_crit = max_crit;
        nd.worst_slack = worst_slack;
        nd.fail_count = fail_count;
        nd.bb_expansions = bb_exp;
        for (int i = 0; i < n_users; i++)
            for (size_t j = 0; j < arcs[i].size(); j++) {
                auto &ad = nd.arcs.at(i).at(j);
                ad.bb = std::get<1>(arcs[i][j]);
                ad.routed = std::get<2>(arcs[i][j]);
                ad.pre_routed = std::get<3>(arcs[i][j]);
                (ad.routed ? routed_arcs : unrouted_arcs)++;
            }
        nd.wires.clear();
        nd.resources.clear();
        for (auto &e : ents) {
            int idx = ckpt_wire_idx(std::get<0>(e));
            if (idx < 0)
                log_error("checkpoint: net %s uses a wire not in this routing graph\n",
                          ctx->nameOf(nets_by_udata.at(u)));
            nd.wires.emplace(std::get<0>(e), std::make_pair(std::get<1>(e), std::get<2>(e)));
            ++ckpt_wire_data(idx).curr_cong;
        }
        total_wires += n_nw;
        restored[u] = true;
    }
    // Nets this binary has that were not restored keep the routing setup gave them (arch-bound only).
    int not_restored = 0;
    for (size_t u = 0; u < nets.size(); u++)
        if (!restored[u]) {
            ++not_restored;
            for (auto &wp : nets[u].wires)
                ++ckpt_wire_data(ckpt_wire_idx(wp.first)).curr_cong;
        }
    if (mismatched || not_here || not_restored || missing_in_lists) {
        log_warning("checkpoint: netlist differs: %d nets with different pins, %d nets only in the file, %d nets "
                    "not restored here, %d queue entries dropped%s%s\n",
                    mismatched, not_here, not_restored, missing_in_lists, mismatch_examples.empty() ? "" : "; e.g. ",
                    mismatch_examples.empty() ? "" : mismatch_examples.front().c_str());
        const char *partial = getenv("NEXTPNR_ROUTER2_CHECKPOINT_PARTIAL");
        bool allow_partial = partial && *partial && strcmp(partial, "0") != 0;
        if (not_restored > int(nets.size()) / 100 && !allow_partial)
            log_error("checkpoint: %d of %d nets (more than 1%%) could not be restored: this is not the same design "
                      "or placement as the checkpoint. Set NEXTPNR_ROUTER2_CHECKPOINT_PARTIAL=1 (launch.py "
                      "--force-partial) to keep the nets that match and route the rest from scratch.\n",
                      not_restored, int(nets.size()));
        if (allow_partial)
            log_warning("checkpoint: partial restore: %d of %d nets keep their routes, %d are routed from scratch\n",
                        int(nets.size()) - not_restored, int(nets.size()), not_restored);
    }

    // Consistency: present congestion rebuilt from the restored routes == the old process's counters.
    int64_t nonzero_here = 0, cong_mismatch = 0, dumped_nonzero = 0;
    for (auto &wd : flat_wires)
        if (wd.curr_cong != 0)
            ++nonzero_here;
    for (auto &dc : dumped_cong) {
        if (dc.second != 0)
            ++dumped_nonzero;
        if (ckpt_wire_data(dc.first).curr_cong != dc.second)
            ++cong_mismatch;
    }
    bool cong_exact = cong_mismatch == 0 && nonzero_here == dumped_nonzero;
    if (!cong_exact) {
        if (not_restored == 0)
            log_error("checkpoint: congestion rebuilt from the routes disagrees with the dump (%lld wires differ, %lld "
                      "vs %lld used): inconsistent checkpoint\n",
                      (long long)cong_mismatch, (long long)nonzero_here, (long long)dumped_nonzero);
        log_warning("checkpoint: congestion differs from the dump on %lld wires (expected with netlist changes)\n",
                    (long long)cong_mismatch);
    }
    if (!resource_to_idx.empty())
        log_warning("checkpoint: this arch has routing resources; their counts are not restored\n");

    // Timing: every net's route delay from the restored routes, a fresh analysis, then (resuming
    // inside an iteration) the old process's criticalities, which that iteration was using.
    // Self-check: every arc marked routed must trace back from its sink to the source through the
    // restored tree.  Its delay goes to the timing analyser; unrouted arcs (ripped up by the
    // interrupted net, or failed) keep the estimate from setup.
    int64_t bad_arcs = 0, checked_arcs = 0;
    std::string first_bad;
    for (size_t u = 0; u < nets.size(); u++) {
        NetInfo *ni = nets_by_udata.at(u);
        auto &nd = nets.at(u);
        if (ni->constant_value != IdString() || nd.src_wire == WireId())
            continue;
        for (auto usr : ni->users.enumerate()) {
            delay_t arc_delay = 0;
            bool any = false;
            auto &ua = nd.arcs.at(usr.index.idx());
            for (auto &ad : ua) {
                if (!ad.routed || ad.sink_wire == WireId())
                    continue;
                ++checked_arcs;
                WireId cursor = ad.sink_wire;
                delay_t delay = 0;
                int guard = 0;
                while (guard++ < 1000000) {
                    delay += ctx->getWireDelay(cursor).maxDelay();
                    auto fnd = nd.wires.find(cursor);
                    if (fnd == nd.wires.end() || fnd->second.first == PipId())
                        break;
                    delay += ctx->getPipDelay(fnd->second.first).maxDelay();
                    cursor = ctx->getPipSrcWire(fnd->second.first);
                }
                if (cursor != nd.src_wire) {
                    if (bad_arcs++ == 0)
                        first_bad = stringf("%s (sink %s stops at %s)", ctx->nameOf(ni), ctx->nameOfWire(ad.sink_wire),
                                            ctx->nameOfWire(cursor));
                    continue;
                }
                arc_delay = std::max(arc_delay, delay);
                any = true;
            }
            if (any)
                tmg.set_route_delay(CellPortKey(usr.value), DelayPair(arc_delay));
        }
    }
    if (bad_arcs)
        log_error("checkpoint: %lld of %lld routed arcs do not trace back to their source, first: %s\n",
                  (long long)bad_arcs, (long long)checked_arcs, first_bad.c_str());
    log_info("checkpoint: all %lld routed arcs trace back to their source\n", (long long)checked_arcs);

    r.magic("TIMING__");
    if (timing_driven)
        tmg.run(false);
    int n_t = r.i32(), t_missing = 0;
    double max_dc = 0;
    for (int i = 0; i < n_t; i++) {
        int ci = r.i32(), pi = r.i32();
        float crit = r.get<float>();
        int32_t slack = r.i32();
        CellPortKey k(ctx->id(strs.at(ci)), ctx->id(strs.at(pi)));
        if (!tmg.has_port(k)) {
            ++t_missing;
            continue;
        }
        max_dc = std::max(max_dc, double(std::abs(tmg.get_criticality(k) - crit)));
        if (mode != CKPT_BOUNDARY)
            tmg.set_port_crit_slack(k, crit, slack);
    }
    r.magic("R2CKEND2");
    log_info("checkpoint: timing: %d ports in file (%d unknown here), max |recomputed - old| criticality %.4f; "
             "using the %s values\n",
             n_t, t_missing, max_dc, mode == CKPT_BOUNDARY ? "recomputed" : "old process's");

    ctx->rngstate = ctx_rng;
    hist_cong_weight = hcw;
    curr_cong_weight = ccw;
    // nets that could not be restored need routing in any mode
    std::vector<int> extra;
    for (size_t u = 0; u < nets.size(); u++)
        if (!restored[u] && std::find(route_queue.begin(), route_queue.end(), int(u)) == route_queue.end())
            extra.push_back(u);
    int next_iter = c_iter;
    ckpt_mode = mode;
    if (mode == CKPT_BOUNDARY) {
        // Between iterations: queue every net on an overused wire, like update_congestion does.
        route_queue.clear();
        for (size_t u = 0; u < nets.size(); u++) {
            bool over = false;
            for (auto &wp : nets[u].wires)
                if (ckpt_wire_data(ckpt_wire_idx(wp.first)).curr_cong > 1) {
                    over = true;
                    break;
                }
            if (over || !restored[u])
                route_queue.push_back(u);
        }
        next_iter = c_iter + 1;
        if (curr_cong_weight < 1e9)
            curr_cong_weight += cfg.curr_cong_mult;
        ckpt_active = false; // the normal loop takes it from here (shuffle, criticality order)
    } else {
        for (int u : extra) {
            if (mode == CKPT_SERIAL)
                ckpt_mt_failed.push_back(u);
            else
                route_queue.push_back(u);
        }
        ckpt_active = true;
    }
    log_info("checkpoint: restored %lld routed-wire entries, %lld used wires (%s the old process), %lld routed / %lld "
             "unrouted arcs in %.1fs\n",
             (long long)total_wires, (long long)nonzero_here, cong_exact ? "exactly as in" : "differing from",
             (long long)routed_arcs, (long long)unrouted_arcs,
             std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    if (mode == CKPT_SERIAL)
        log_info("checkpoint: resuming iteration %d in the serial bin at net %d of %d (%s), then %d of %d MT-failure "
                 "retries\n",
                 c_iter, ckpt_spos, int(ckpt_serial.size()),
                 ckpt_spos < int(ckpt_serial.size()) ? ctx->nameOf(nets_by_udata.at(ckpt_serial.at(ckpt_spos))) : "-",
                 int(ckpt_mt_failed.size()) - ckpt_fpos, int(ckpt_mt_failed.size()));
    else if (mode == CKPT_REDO)
        log_info("checkpoint: re-running iteration %d's queue of %d nets from the restored routes\n", c_iter,
                 int(route_queue.size()));
    else
        log_info("checkpoint: starting iteration %d with %d nets on overused wires\n", next_iter,
                 int(route_queue.size()));
    log_info("checkpoint: design match: %d of %d nets restored (%d with different pins, %d only in the file)\n",
             int(nets.size()) - not_restored, int(nets.size()), mismatched, not_here);
    log_info("checkpoint: state digest: %s\n", ckpt_digest().c_str());
    log_info("checkpoint: loaded OK\n");
    return next_iter;
}

// State digest that bit-identical binaries must agree on: wire use, overuse, and a hash of every
// net's routed tree (wire, driving pip, arc count), independent of container order and layout.
std::string ckpt_digest()
{
    int64_t used = 0, overused = 0, overuse = 0;
    for (auto &wd : flat_wires)
        if (wd.curr_cong > 0) {
            ++used;
            if (wd.curr_cong > 1) {
                ++overused;
                overuse += wd.curr_cong - 1;
            }
        }
    uint64_t h = 0;
    int64_t entries = 0;
    for (size_t u = 0; u < nets.size(); u++) {
        uint64_t nh = 0;
        for (auto &e : nets[u].wires) {
            uint64_t w = (uint64_t(uint32_t(e.first.tile)) << 32) | uint32_t(e.first.index);
            uint64_t p = (uint64_t(uint32_t(e.second.first.tile)) << 32) | uint32_t(e.second.first.index);
            nh += ckpt_splitmix(w ^ ckpt_splitmix(p ^ ckpt_splitmix(uint64_t(e.second.second))));
            ++entries;
        }
        h += ckpt_splitmix(nh ^ ckpt_splitmix(u));
    }
    return stringf("used_wires=%lld overused=%lld overuse=%lld entries=%lld routes=%016llx", (long long)used,
                   (long long)overused, (long long)overuse, (long long)entries, (unsigned long long)h);
}

// Runs in place of do_route() for the interrupted iteration.
void ckpt_resume_do_route()
{
    auto t0 = std::chrono::steady_clock::now();
    if (ckpt_mode == CKPT_REDO) {
        do_route();
        log_info("checkpoint: re-ran iteration's queue in %.2fs\n",
                 std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    } else {
        ThreadContext st;
        st.rng.rngstate = ckpt_serial_rng;
        st.bb = BoundingBox(0, 0, std::numeric_limits<int>::max(), std::numeric_limits<int>::max());
        for (size_t i = ckpt_spos; i < ckpt_serial.size(); i++)
            route_net(st, nets_by_udata.at(ckpt_serial[i]), false);
        auto t1 = std::chrono::steady_clock::now();
        for (size_t i = ckpt_fpos; i < ckpt_mt_failed.size(); i++)
            route_net(st, nets_by_udata.at(ckpt_mt_failed[i]), false);
        log_info("checkpoint: resumed serial bin: %d nets in %.2fs; MT-failure retries: %d nets in %.2fs\n",
                 std::max(0, int(ckpt_serial.size()) - ckpt_spos), std::chrono::duration<double>(t1 - t0).count(),
                 std::max(0, int(ckpt_mt_failed.size()) - ckpt_fpos),
                 std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count());
    }
    ckpt_active = false;
}
