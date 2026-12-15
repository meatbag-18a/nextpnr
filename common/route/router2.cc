/*
 *  nextpnr -- Next Generation Place and Route
 *
 *  Copyright (C) 2019  gatecat <gatecat@ds0.me>
 *
 *  Permission to use, copy, modify, and/or distribute this software for any
 *  purpose with or without fee is hereby granted, provided that the above
 *  copyright notice and this permission notice appear in all copies.
 *
 *  THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 *  WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 *  MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 *  ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 *  WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 *  ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 *  OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 *
 *  Core routing algorithm based on CRoute:
 *
 *     CRoute: A Fast High-quality Timing-driven Connection-based FPGA Router
 *     Dries Vercruyce, Elias Vansteenkiste and Dirk Stroobandt
 *     DOI 10.1109/FCCM.2019.00017 [PDF on SciHub]
 *
 *  Modified for the nextpnr Arch API and data structures; optimised for
 *  real-world FPGA architectures in particular ECP5 and Xilinx UltraScale+
 *
 */

#include "router2.h"

#include <algorithm>
#include <atomic>
#include <boost/container/flat_map.hpp>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <map>
#include <memory>
#include <thread>
#include <deque>
#include <fstream>
#include <limits>
#include <mutex>
#include <queue>
#include <set>

#include "log.h"
#include "nextpnr.h"
#include "nextpnr_assertions.h"
#include "router1.h"
#include "timing.h"
#include "util.h"

NEXTPNR_NAMESPACE_BEGIN

namespace {
struct Router2
{
    // std::pair<int, int> is a bit too confusing, so:
    struct NetResourceData
    {
        int value = 0;
        int count = 0;
    };

    struct PerArcData
    {
        WireId sink_wire;
        BoundingBox bb;
        bool routed = false, pre_routed = false;
    };

    // As we allow overlap at first; the nextpnr bind functions can't be used
    // as the primary relation between arcs and wires/pips
    struct PerNetData
    {
        WireId src_wire;
        dict<WireId, std::pair<PipId, int>> wires;
        std::vector<std::vector<PerArcData>> arcs;
        // an arc of this net once needed the unbounded search: the source's
        // exit lies outside the box (a BSCAN, whose pins leave the CFG_CENTER
        // tile far from where it sits), so the box only wastes the other arcs' time
        bool bb_useless = false;
        dict<GroupId, NetResourceData> resources;
        BoundingBox bb;
        // Coordinates of the center of the net, used for the weight-to-average
        int cx, cy, hpwl;
        int total_route_us = 0;
        float max_crit = 0;
        delay_t worst_slack = std::numeric_limits<delay_t>::max();
        int fail_count = 0;
        // The box as set up, and how many times it has been grown since.  See
        // the expansion in update_congestion().
        BoundingBox base_bb;
        // The pins' own box, before any margin -- what budget mode sizes from.
        BoundingBox pin_bb;
        int bb_expansions = 0;
    };

    struct WireScore
    {
        float delay;
        float cost;
        float togo_cost;
        float total() const { return cost + togo_cost; }
    };

    struct PerWireData
    {
        // nextpnr
        WireId w;
        // Historical congestion cost
        int curr_cong = 0;
        float hist_cong_cost = 1.0;
        // This wire has to be used for this net
        int reserved_net = -1;
        static constexpr int RESERVED_UNAVAILABLE = -2;
        // The notional location of the wire, to guarantee thread safety
        int16_t x = 0, y = 0;
        // Visit data (the router's own contexts, which are spatially disjoint; see VisitState)
        PipId pip_fwd, pip_bwd;
        static constexpr float NOT_VISITED = std::numeric_limits<float>::max();
        float cost_fwd = NOT_VISITED, cost_bwd = NOT_VISITED;
    };

    // Private visit data for a context that searches wires another context is searching at the same time
    // (router2/specBatch workers; ThreadContext::vs).  Per direction (0 = fwd, 1 = bwd): the lowest delay this
    // search pushed the wire at and the pip that pushed it.  A context without one (vs == nullptr) uses the
    // fields in PerWireData and shared_expanded, as always.
    struct VisitEntry
    {
        PipId pip;
        float cost = PerWireData::NOT_VISITED;
    };
    struct VisitState
    {
        std::vector<VisitEntry> v[2];
        // Lowest delay each wire's pips were walked at in this search, per direction; kept for
        // router2/staleSkip=expand (empty otherwise).
        std::vector<float> expanded[2];
        void init(size_t n, bool track_expanded)
        {
            for (int d = 0; d < 2; d++) {
                v[d].assign(n, VisitEntry());
                if (track_expanded)
                    expanded[d].assign(n, PerWireData::NOT_VISITED);
                else
                    expanded[d].clear();
            }
        }
    };

    struct PerResourceData
    {
        GroupId key;
        // Historical congestion cost
        dict<int, int> value_count;
        float hist_cong_cost = 1.0;
    };

    Context *ctx;
    Router2Cfg cfg;

    Router2(Context *ctx, const Router2Cfg &cfg) : ctx(ctx), cfg(cfg), tmg(ctx)
    {
        tmg.setup_only = false;
        tmg.with_clock_skew = true;
        tmg.setup();
    }

    // Use 'udata' for fast net lookups and indexing
    std::vector<NetInfo *> nets_by_udata;
    std::vector<PerNetData> nets;

    bool timing_driven, timing_driven_ripup;
    TimingAnalyser tmg;

    void setup_nets()
    {
        // Populate per-net and per-arc structures at start of routing
        nets.resize(ctx->nets.size());
        nets_by_udata.resize(ctx->nets.size());
        size_t i = 0;
        for (auto &net : ctx->nets) {
            NetInfo *ni = net.second.get();
            ni->udata = i;
            nets_by_udata.at(i) = ni;
            nets.at(i).arcs.resize(ni->users.capacity());

            // Start net bounding box at overall min/max
            nets.at(i).bb.x0 = std::numeric_limits<int>::max();
            nets.at(i).bb.x1 = std::numeric_limits<int>::min();
            nets.at(i).bb.y0 = std::numeric_limits<int>::max();
            nets.at(i).bb.y1 = std::numeric_limits<int>::min();
            nets.at(i).cx = 0;
            nets.at(i).cy = 0;

            if (ni->driver.cell != nullptr) {
                Loc drv_loc = ni->driver.cell->getLocation();
                nets.at(i).cx += drv_loc.x;
                nets.at(i).cy += drv_loc.y;
            }

            for (auto usr : ni->users.enumerate()) {
                WireId src_wire = ctx->getNetinfoSourceWire(ni);
                for (auto &dst_wire : ctx->getNetinfoSinkWires(ni, usr.value)) {
                    nets.at(i).src_wire = src_wire;
                    if (ni->driver.cell == nullptr)
                        src_wire = dst_wire;
                    if (ni->driver.cell == nullptr && dst_wire == WireId())
                        continue;
                    if (src_wire == WireId())
                        log_error("No wire found for port %s on source cell %s.\n", ctx->nameOf(ni->driver.port),
                                  ctx->nameOf(ni->driver.cell));
                    if (dst_wire == WireId())
                        log_error("No wire found for port %s on destination cell %s.\n", ctx->nameOf(usr.value.port),
                                  ctx->nameOf(usr.value.cell));
                    nets.at(i).arcs.at(usr.index.idx()).emplace_back();
                    auto &ad = nets.at(i).arcs.at(usr.index.idx()).back();
                    ad.sink_wire = dst_wire;
                    // Set bounding box for this arc
                    ad.bb = ctx->getRouteBoundingBox(src_wire, dst_wire);
                    // Expand net bounding box to include this arc
                    nets.at(i).bb.x0 = std::min(nets.at(i).bb.x0, ad.bb.x0);
                    nets.at(i).bb.x1 = std::max(nets.at(i).bb.x1, ad.bb.x1);
                    nets.at(i).bb.y0 = std::min(nets.at(i).bb.y0, ad.bb.y0);
                    nets.at(i).bb.y1 = std::max(nets.at(i).bb.y1, ad.bb.y1);
                }
                // Add location to centroid sum
                Loc usr_loc = usr.value.cell->getLocation();
                nets.at(i).cx += usr_loc.x;
                nets.at(i).cy += usr_loc.y;
            }
            const bool bb_was_updated = nets.at(i).bb.x0 <= nets.at(i).bb.x1 && nets.at(i).bb.y0 <= nets.at(i).bb.y1;
            if (bb_was_updated) {
                nets.at(i).hpwl = std::max(std::abs(nets.at(i).bb.y1 - nets.at(i).bb.y0) +
                                                   std::abs(nets.at(i).bb.x1 - nets.at(i).bb.x0),
                                           1);
            } else {
                // No arc updated the bounding box (INT_MAX..INT_MIN), its extent would overflow int
                nets.at(i).hpwl = 1;
            }
            nets.at(i).cx /= int(ni->users.entries() + 1);
            nets.at(i).cy /= int(ni->users.entries() + 1);
            if (ctx->debug)
                log_info("%s: bb=(%d, %d)->(%d, %d) c=(%d, %d) hpwl=%d\n", ctx->nameOf(ni), nets.at(i).bb.x0,
                         nets.at(i).bb.y0, nets.at(i).bb.x1, nets.at(i).bb.y1, nets.at(i).cx, nets.at(i).cy,
                         nets.at(i).hpwl);
            nets.at(i).pin_bb = nets.at(i).bb;
            nets.at(i).bb.x0 = std::max(nets.at(i).bb.x0 - cfg.bb_margin_x, 0);
            nets.at(i).bb.y0 = std::max(nets.at(i).bb.y0 - cfg.bb_margin_y, 0);
            nets.at(i).bb.x1 = std::min(nets.at(i).bb.x1 + cfg.bb_margin_x, ctx->getGridDimX());
            nets.at(i).bb.y1 = std::min(nets.at(i).bb.y1 + cfg.bb_margin_y, ctx->getGridDimY());
            nets.at(i).base_bb = nets.at(i).bb;
            i++;
        }
    }

    dict<WireId, int> wire_to_idx;
    std::vector<PerWireData> flat_wires;

    PerWireData &wire_data(WireId w) { return flat_wires[wire_to_idx.at(w)]; }

    void setup_wires()
    {
        // Set up per-wire structures, so that MT parts don't have to do any memory allocation
        // This is possibly quite wasteful and not cache-optimal; further consideration necessary
        for (auto wire : ctx->getWires()) {
            PerWireData pwd;
            pwd.w = wire;
            NetInfo *bound = ctx->getBoundWireNet(wire);
            if (bound != nullptr) {
                auto iter = bound->wires.find(wire);
                if (iter != bound->wires.end()) {
                    auto &nd = nets.at(bound->udata);
                    nd.wires[wire] = std::make_pair(bound->wires.at(wire).pip, 0);
                    pwd.curr_cong = 1;
                    const bool wire_is_reserved_for_this_net = bound->wires.at(wire).strength >= STRENGTH_PLACER;
                    if (wire_is_reserved_for_this_net) {
                        // Reserved for its net: no other net may enter, and the
                        // net itself may only use it through its bound pip
                        // (checked on expansion), but the net's remaining sinks
                        // can branch off it -- a locked tree (a pre-routed net,
                        // a routed clock) would otherwise be a dead end for a
                        // sink added since, whose only way out of the source is
                        // through a locked wire.
                        pwd.reserved_net = bound->udata;
                    }
                }
            }

            BoundingBox wire_loc = ctx->getRouteBoundingBox(wire, wire);
            pwd.x = (wire_loc.x0 + wire_loc.x1) / 2;
            pwd.y = (wire_loc.y0 + wire_loc.y1) / 2;

            wire_to_idx[wire] = int(flat_wires.size());
            flat_wires.push_back(pwd);
        }

        for (auto &net_pair : ctx->nets) {
            auto *net = net_pair.second.get();
            auto &nd = nets.at(net->udata);
            for (auto usr : net->users.enumerate()) {
                auto &ad = nd.arcs.at(usr.index.idx());
                for (size_t phys_pin = 0; phys_pin < ad.size(); phys_pin++) {
                    if (check_arc_routing(net, usr.index, phys_pin)) {
                        record_prerouted_net(net, usr.index, phys_pin);
                    }
                }
            }
        }
        track_expanded = cfg.stale_skip == Router2Cfg::STALE_SKIP_EXPAND;
        if (track_expanded)
            for (auto &v : shared_expanded)
                v.assign(flat_wires.size(), PerWireData::NOT_VISITED);
    }

    dict<GroupId, int> resource_to_idx;
    dict<WireId, int> wire_to_resource;
    std::vector<PerResourceData> flat_resources;

    PerResourceData &resource_data(GroupId r) { return flat_resources[resource_to_idx.at(r)]; }

    void setup_resources()
    {
        for (auto resource_key : ctx->getGroups()) {
            if (!ctx->isGroupResource(resource_key))
                continue;

            auto entry = resource_to_idx.find(resource_key);

            if (entry == resource_to_idx.end()) {
                auto data = PerResourceData{};
                data.key = resource_key;
                resource_to_idx.insert({resource_key, flat_resources.size()});
                flat_resources.push_back(data);

                entry = resource_to_idx.find(resource_key);
            }
            for (auto pip : ctx->getGroupPips(resource_key)) {
                auto dest_wire = ctx->getPipDstWire(pip);
                if (wire_to_resource.count(dest_wire) == 0)
                    wire_to_resource.insert({dest_wire, entry->second});
            }
        }
    }

    struct QueuedWire
    {

        explicit QueuedWire(int wire = -1, WireScore score = WireScore{}, int randtag = 0)
                : wire(wire), score(score), randtag(randtag) {};

        int wire;
        WireScore score;
        int randtag = 0;

        struct Greater
        {
            bool operator()(const QueuedWire &lhs, const QueuedWire &rhs) const noexcept
            {
                float lhs_score = lhs.score.cost + lhs.score.togo_cost,
                      rhs_score = rhs.score.cost + rhs.score.togo_cost;
                return lhs_score == rhs_score ? lhs.randtag > rhs.randtag : lhs_score > rhs_score;
            }
        };
    };

    bool hit_test_pip(BoundingBox &bb, Loc l) { return l.x >= bb.x0 && l.x <= bb.x1 && l.y >= bb.y0 && l.y <= bb.y1; }

    double curr_cong_weight, hist_cong_weight, estimate_weight;

    // One net of a speculative batch (router2/specBatch): the arcs it re-routes (in route_net's order) and keeps,
    // and the binds its search made to the net's own tree (nd.wires) against the batch snapshot; fresh = the wire
    // entered the tree, so committing it takes one curr_cong increment.
    struct SpecBind
    {
        int wire;
        bool fresh;
    };
    struct SpecItem
    {
        NetInfo *net = nullptr;
        std::vector<std::pair<store_index<PortRef>, size_t>> arcs, kept;
        std::vector<SpecBind> binds;
        bool ok = false;
        int64_t us = 0; // search time (counters only)
    };

    struct ThreadContext
    {
        // Nets to route
        std::vector<NetInfo *> route_nets;
        // Nets that failed routing
        std::vector<NetInfo *> failed_nets;

        std::vector<std::pair<store_index<PortRef>, size_t>> route_arcs;

        std::priority_queue<QueuedWire, std::vector<QueuedWire>, QueuedWire::Greater> fwd_queue, bwd_queue;
        // Special case where one net has multiple logical arcs to the same physical sink
        pool<WireId> processed_sinks;

        // Wires whose visit entry this context set, per direction (reset_wires clears them)
        std::vector<int> dirty_wires[2];
        // Private visit data (router2/specBatch workers); nullptr = PerWireData's visit fields
        VisitState *vs = nullptr;
        // router2/specBatch (see spec_route_list): a speculative search binds into its own net's tree only, never
        // into curr_cong, and logs the binds here; spec_fresh holds the wires it added to the tree (their
        // curr_cong does not count this net yet).
        std::vector<SpecBind> *spec_record = nullptr;
        pool<int> spec_fresh;

        // Thread bounding box
        BoundingBox bb;

        DeterministicRNG rng;

        // Used to add existing routing to the heap
        pool<WireId> in_wire_by_loc;
        dict<std::pair<int, int>, pool<WireId>> wire_by_loc;

        // Multi-threaded phases only: the shared-state updates this thread may not make itself because the wire
        // lies outside its box (another thread of the same phase owns it).  See apply_oob in do_route().
        std::vector<int> oob_unbind_wires;                      // curr_cong decrements, applied by do_route()
        std::vector<std::pair<GroupId, int>> oob_unbind_values; // resource value_count decrements, likewise
        // The thread box contains every wire location (set_thread_box): the region test cannot reject a wire.
        bool box_all = false;
    };

    BoundingBox wire_loc_span; // min/max of PerWireData::x/y over all wires (partition_nets)

    void set_thread_box(ThreadContext &t, const BoundingBox &bb)
    {
        t.bb = bb;
        t.box_all = bb.x0 <= wire_loc_span.x0 && bb.y0 <= wire_loc_span.y0 && bb.x1 >= wire_loc_span.x1 &&
                    bb.y1 >= wire_loc_span.y1;
    }

    bool thread_test_wire(ThreadContext &t, PerWireData &w)
    {
        // box_all first: a whole-device context (the serial bin) then never touches the wire's location, which can
        // lie on a different cache line than its visit data.
        return t.box_all || (w.x >= t.bb.x0 && w.x <= t.bb.x1 && w.y >= t.bb.y0 && w.y <= t.bb.y1);
    }

    enum ArcRouteResult
    {
        ARC_SUCCESS,
        ARC_RETRY_WITHOUT_BB,
        ARC_FATAL,
    };

// Define to make sure we don't print in a multithreaded context
#define ARC_LOG_ERR(...)                                                                                               \
    do {                                                                                                               \
        if (is_mt)                                                                                                     \
            return ARC_FATAL;                                                                                          \
        else                                                                                                           \
            log_error(__VA_ARGS__);                                                                                    \
    } while (0)
#define ROUTE_LOG_DBG(...)                                                                                             \
    do {                                                                                                               \
        if (!is_mt && ctx->debug)                                                                                      \
            log(__VA_ARGS__);                                                                                          \
    } while (0)

    void bind_pip_internal(PerNetData &net, store_index<PortRef> user, int wire, PipId pip)
    {
        auto &wd = flat_wires.at(wire);
        auto wire_found = net.wires.find(wd.w);
        if (wire_found == net.wires.end()) {
            // Not yet used for any arcs of this net, add to list
            net.wires.emplace(wd.w, std::make_pair(pip, 1));
            // Increase bound count of wire by 1
            ++wd.curr_cong;
        } else {
            // Already used for at least one other arc of this net
            // Don't allow two uphill PIPs for the same net and wire
            NPNR_ASSERT(wire_found->second.first == pip);
            // Increase the count of bound arcs
            ++wire_found->second.second;
        }

        if (pip == PipId())
            return;

        auto resource_key = ctx->getResourceKeyForPip(pip);
        if (resource_key == GroupId())
            return;

        auto &rd = resource_data(resource_key);
        auto resource_value = ctx->getResourceValueForPip(pip);

        auto resource_found = net.resources.find(resource_key);

        if (resource_found == net.resources.end()) {
            net.resources.emplace(resource_key, NetResourceData{resource_value, 1});
        } else {
            // net resource value must agree with arc resource value
            NPNR_ASSERT(resource_found->second.value == resource_value);

            ++resource_found->second.count;
        }

        auto resource_value_count = rd.value_count.find(resource_value);
        if (resource_value_count == rd.value_count.end()) {
            rd.value_count.insert({resource_value, 1});
        } else {
            ++resource_value_count->second;
        }
    }

    // mt: the calling thread's context in a multi-threaded phase, nullptr otherwise.  The net-local data is
    // updated at once; the shared per-wire/per-resource counts of a wire outside mt->bb are owned by another
    // thread of the phase, so their decrements are queued in mt and applied by do_route() (apply_oob).
    void unbind_pip_internal(PerNetData &net, store_index<PortRef> user, WireId wire, ThreadContext *mt = nullptr)
    {
        auto &wd = wire_data(wire);
        auto &wire_found = net.wires.at(wd.w);
        auto pip = wire_found.first;
        const bool defer = mt != nullptr && !thread_test_wire(*mt, wd);

        --wire_found.second;
        if (wire_found.second == 0) {
            // No remaining arcs of this net bound to this wire
            if (defer)
                mt->oob_unbind_wires.push_back(int(&wd - flat_wires.data()));
            else
                --wd.curr_cong;
            net.wires.erase(wd.w);
        }

        if (pip == PipId())
            return;

        auto resource_key = ctx->getResourceKeyForPip(pip);
        if (resource_key == GroupId())
            return;

        auto &rd = resource_data(resource_key);
        auto resource_value = ctx->getResourceValueForPip(pip);
        auto resource_found = net.resources.at(resource_key);

        --resource_found.count;
        if (resource_found.count == 0) {
            net.resources.erase(resource_key);
        }
        if (defer)
            mt->oob_unbind_values.emplace_back(resource_key, resource_value);
        else
            unbind_resource_value(rd, resource_value);
    }

    void unbind_resource_value(PerResourceData &rd, int resource_value)
    {
        --rd.value_count.at(resource_value);
        if (rd.value_count.at(resource_value) == 0) {
            rd.value_count.erase(resource_value);
        }
    }


    void ripup_arc(NetInfo *net, store_index<PortRef> user, size_t phys_pin, ThreadContext *mt = nullptr)
    {
        auto &nd = nets.at(net->udata);
        auto &ad = nd.arcs.at(user.idx()).at(phys_pin);
        if (!ad.routed)
            return;
        WireId src = nets.at(net->udata).src_wire;
        WireId cursor = ad.sink_wire;
        while (cursor != src &&
               (net->constant_value == IdString() || ctx->getWireConstantValue(cursor) != net->constant_value)) {
            PipId pip = nd.wires.at(cursor).first;
            unbind_pip_internal(nd, user, cursor, mt);
            cursor = ctx->getPipSrcWire(pip);
        }
        ad.routed = false;
        // Once we've ripped up the arc, the routing may no longer be the same as before...
        // (this should only happen if it was not strongly bound)
        ad.pre_routed = false;
    }

    // own_uncounted: wire is bound to this net, but curr_cong does not count that use yet (a speculative search's
    // own new bind; see ThreadContext::spec_fresh)
    float score_wire_for_arc(NetInfo *net, store_index<PortRef> user, size_t phys_pin, WireId wire, PipId pip,
                             float crit_weight, bool own_uncounted = false)
    {
        auto &wd = wire_data(wire);
        auto &nd = nets.at(net->udata);
        float base_cost = cfg.get_base_cost(ctx, wire, pip, crit_weight);
        int overuse = wd.curr_cong;
        float hist_cost = 1.0f + crit_weight * (wd.hist_cong_cost - 1.0f);
        float bias_cost = 0;
        float resource_hist_cost = 0.0f;
        float resource_present_cost = 0.0f;
        int source_uses = 0;
        if (nd.wires.count(wire)) {
            if (!own_uncounted) // curr_cong counts this net's use of the wire, except in a speculative search
                overuse -= 1;
            source_uses = nd.wires.at(wire).second;
        }
        float present_cost = 1.0f + overuse * curr_cong_weight * crit_weight;
        if (pip != PipId()) {
            Loc pl = ctx->getPipLocation(pip);
            bias_cost = cfg.bias_cost_factor * (base_cost / int(net->users.entries())) *
                        ((std::abs(pl.x - nd.cx) + std::abs(pl.y - nd.cy)) / float(nd.hpwl));
        }

        auto resource_key = wire_to_resource.find(wire);
        if (resource_key != wire_to_resource.end()) {
            auto &rd = flat_resources.at(resource_key->second);
            resource_hist_cost = 1.0f + crit_weight * (rd.hist_cong_cost - 1.0f);
            resource_present_cost = 1.0f + rd.value_count.size() * curr_cong_weight * crit_weight;
        }

        // Density: cost a wire for sitting in a crowded tile, even when that
        // tile is perfectly legal.  Everything above this line is about
        // LEGALITY -- present_cost counts nets illegally sharing a wire, and
        // goes to zero the moment routing is legal.  This term does not, so
        // it is what lets the smoothing pass redistribute traffic that the
        // router has no other reason to move.  Inactive unless the pass is
        // running, so the normal route is bit-for-bit unchanged.
        float smooth_cost = 1.0f;
        bool smoothing_prices_this_pip = smoothing_active && smooth_target > 0 && pip != PipId();
        if (smoothing_prices_this_pip) {
            Loc pl = ctx->getPipLocation(pip);
            auto it = tile_occ.find(tile_key(pl.x, pl.y));
            bool pip_tile_is_hot = it != tile_occ.end() && it->second > smooth_target;
            if (pip_tile_is_hot)
                smooth_cost = 1.0f + cfg.smooth_weight *
                                     (float(it->second - smooth_target) / float(smooth_target));
        }

        return smooth_cost * (base_cost * hist_cost * present_cost / (1 + (source_uses * crit_weight)) + bias_cost +
                              base_cost * resource_hist_cost * resource_present_cost / (1 + crit_weight));
    }

    float get_togo_cost(NetInfo *net, store_index<PortRef> user, int wire, WireId src_sink, bool bwd, float crit_weight)
    {
        auto &nd = nets.at(net->udata);
        auto &wd = flat_wires[wire];
        int source_uses = 0;
        if (nd.wires.count(wd.w)) {
            source_uses = nd.wires.at(wd.w).second;
        }
        // FIXME: timing/wirelength balance?
        delay_t est_delay = ctx->estimateDelay(bwd ? src_sink : wd.w, bwd ? wd.w : src_sink);
        return (ctx->getDelayNS(est_delay) / (1 + source_uses * crit_weight)) + cfg.ipin_cost_adder;
    }

    // mt: as for unbind_pip_internal.  The curr_cong of a wire outside mt->bb belongs to another thread of the
    // phase, so an arc whose route reaches one is reported as not legally routed (it is ripped up and rerouted
    // inside the box) rather than reading that wire.
    bool check_arc_routing(NetInfo *net, store_index<PortRef> usr, size_t phys_pin, ThreadContext *mt = nullptr)
    {
        auto &nd = nets.at(net->udata);
        auto &ad = nd.arcs.at(usr.idx()).at(phys_pin);
        WireId src_wire = nets.at(net->udata).src_wire;
        WireId cursor = ad.sink_wire;
        while (nd.wires.count(cursor)) {
            auto &wd = wire_data(cursor);
            if (mt != nullptr && !thread_test_wire(*mt, wd))
                return false;
            if (wd.curr_cong != 1)
                return false;
            auto &uh = nd.wires.at(cursor).first;
            if (uh == PipId())
                break;
            auto resource_key = ctx->getResourceKeyForPip(uh);
            if (resource_key != GroupId()) {
                auto &rd = resource_data(resource_key);
                if (rd.value_count.size() > 1)
                    break;
            }
            cursor = ctx->getPipSrcWire(uh);
        }
        return (cursor == src_wire) ||
               (net->constant_value != IdString() && ctx->getWireConstantValue(cursor) == net->constant_value);
    }

    // True when the arch binding of this arc runs from the sink back to the
    // source and some wire on it is bound at STRENGTH_LOCKED or above. Such
    // bindings are made before the router runs (hold-fix detours on xilinx,
    // route_mult on GateMate) and bind_and_check_all leaves them bound.
    // Ripping such an arc leaves its locked pips bound in the arch while the
    // sink is searched again, so the search either cannot reach the sink or
    // tries to bind a second pip into a locked wire.
    bool arc_is_locked_to_source(NetInfo *net, store_index<PortRef> usr, size_t phys_pin)
    {
        auto &nd = nets.at(net->udata);
        WireId src = nd.src_wire;
        WireId cursor = nd.arcs.at(usr.idx()).at(phys_pin).sink_wire;
        bool saw_lock = false;
        // A walk back to the source visits each bound wire at most once, so
        // more steps than bound wires means the binding is not a tree.
        const size_t max_steps = net->wires.size();
        for (size_t step = 0; step < max_steps && cursor != WireId(); ++step) {
            auto it = net->wires.find(cursor);
            const bool wire_missing = it == net->wires.end();
            if (wire_missing)
                return false;
            const bool wire_is_locked = it->second.strength >= STRENGTH_LOCKED;
            if (wire_is_locked)
                saw_lock = true;
            const bool reached_source = cursor == src;
            if (reached_source)
                return saw_lock;
            const bool no_driving_pip = it->second.pip == PipId();
            if (no_driving_pip)
                return false;
            cursor = ctx->getPipSrcWire(it->second.pip);
        }
        return false;
    }

    void record_prerouted_net(NetInfo *net, store_index<PortRef> usr, size_t phys_pin)
    {
        auto &nd = nets.at(net->udata);
        auto &ad = nd.arcs.at(usr.idx()).at(phys_pin);
        ad.routed = true;
        ad.pre_routed = true;

        WireId src = nets.at(net->udata).src_wire;
        WireId cursor = ad.sink_wire;
        while (cursor != src) {
            // Mirror check_arc_routing's termination: the routed tree can end
            // at a wire that is not src_wire -- a wire with no driving pip
            // (a route root, or a GND/VCC constant source for a constant net),
            // for which check_arc_routing still reports the arc as routed.
            // Without these guards getPipSrcWire(PipId()) indexes tile -1 and
            // asserts, which is why re-routing an already-routed design (a
            // second router2() invocation, or a loaded pre-routed design) fell
            // over here.
            if (!nd.wires.count(cursor))
                break;
            PipId pip = nd.wires.at(cursor).first;
            if (pip == PipId())
                break;
            size_t wire_idx = wire_to_idx.at(cursor);
            bind_pip_internal(nd, usr, wire_idx, pip);
            cursor = ctx->getPipSrcWire(pip);
        }
    }

    // Returns true if a wire contains no sink port
    bool is_wire_unusable(WireId wire, const NetInfo *net, const pool<WireId> &sink_wires, int iter_count = 0)
    {
        if (iter_count > 7)
            return false; // heuristic to assume we've hit general routing
        if (wire_data(wire).reserved_net != -1 && wire_data(wire).reserved_net != net->udata)
            return true; // reserved for another net
        if (sink_wires.count(wire))
            return false;
        for (auto p : ctx->getPipsDownhill(wire))
            if (ctx->checkPipAvail(p)) {
                if (!is_wire_unusable(ctx->getPipDstWire(p), net, sink_wires, iter_count + 1))
                    return false;
            }
        return true;
    }

    // Returns true if a wire contains no source ports or driving pips
    bool is_wire_undriveable(WireId wire, const NetInfo *net, int iter_count = 0)
    {
        // This is specifically designed to handle a particularly icky case that the current router struggles with in
        // the nexus device,
        // C -> C lut input only
        // C; D; or F from another lut -> D lut input
        // D or M -> M ff input
        // without careful reservation of C for C lut input and D for D lut input, there is fighting for D between FF
        // and LUT
        if (iter_count > 7)
            return false; // heuristic to assume we've hit general routing
        if (wire_data(wire).reserved_net == PerWireData::RESERVED_UNAVAILABLE)
            return true;
        if (wire_data(wire).reserved_net != -1 && wire_data(wire).reserved_net != net->udata)
            return true; // reserved for another net
        for (auto bp : ctx->getWireBelPins(wire))
            if ((net->driver.cell == nullptr || bp.bel == net->driver.cell->bel) &&
                ctx->getBelPinType(bp.bel, bp.pin) != PORT_IN)
                return false;
        for (auto p : ctx->getPipsUphill(wire))
            if (ctx->checkPipAvail(p)) {
                if (!is_wire_undriveable(ctx->getPipSrcWire(p), net, iter_count + 1))
                    return false;
            }
        return true;
    }

    // Find all the sink wires that must be used to route a given arc
    bool reserve_driver_wires_for_arc(NetInfo *net, const pool<WireId> &sink_wires)
    {
        bool did_something = false;

        WireId src = ctx->getNetinfoSourceWire(net);
        if (!sink_wires.count(src) && !sink_wires.empty()) {
            WireId cursor = src;
            bool done = false;

            if (ctx->debug) {
                log("reserving wires for net %s\n", ctx->nameOf(net));
                log("   with driver wire %s\n", ctx->nameOfWire(src));
            }

            while (!done) {
                auto &wd = wire_data(cursor);
                if (ctx->debug)
                    log("      %s (driver output)\n", ctx->nameOfWire(cursor));
                if (wd.reserved_net == PerWireData::RESERVED_UNAVAILABLE)
                    break;
                did_something |= (wd.reserved_net != net->udata);
                if (wd.reserved_net != -1 && wd.reserved_net != net->udata)
                    log_error("attempting to reserve driver output path wire '%s' for nets '%s' and '%s'\n",
                              ctx->nameOfWire(cursor), ctx->nameOf(nets_by_udata.at(wd.reserved_net)),
                              ctx->nameOf(net));
                wd.reserved_net = net->udata;
                WireId next_cursor;
                for (auto dh : ctx->getPipsDownhill(cursor)) {
                    WireId w = ctx->getPipDstWire(dh);
                    if (is_wire_unusable(w, net, sink_wires))
                        continue;
                    if (next_cursor != WireId() || sink_wires.count(w)) {
                        done = true;
                        break;
                    }
                    next_cursor = w;
                }
                if (next_cursor == WireId())
                    break;
                cursor = next_cursor;
            }
        }
        return did_something;
    }

    // Find all the sink wires that must be used to route a given arc
    bool reserve_sink_wires_for_arc(NetInfo *net, store_index<PortRef> i)
    {
        bool did_something = false;

        WireId src = ctx->getNetinfoSourceWire(net);
        auto &usr = net->users.at(i);
        auto &nd = nets.at(net->udata);
        for (auto &ad : nd.arcs.at(i.idx())) {
            if (ad.pre_routed)
                continue;
            WireId cursor = ad.sink_wire;
            bool done = false;
            if (ctx->debug) {
                log("reserving wires for arc %d (%s.%s) of net %s\n", i.idx(), ctx->nameOf(usr.cell),
                    ctx->nameOf(usr.port), ctx->nameOf(net));
                log("   with sink wire %s\n", ctx->nameOfWire(ad.sink_wire));
            }
            while (!done) {
                auto &wd = wire_data(cursor);
                if (ctx->debug)
                    log("      %s (sink input)\n", ctx->nameOfWire(cursor));
                if (wd.reserved_net == PerWireData::RESERVED_UNAVAILABLE)
                    break;
                did_something |= (wd.reserved_net != net->udata);
                if (wd.reserved_net != -1 && wd.reserved_net != net->udata)
                    log_error("attempting to reserve sink input path wire '%s' for nets '%s' and '%s'\n",
                              ctx->nameOfWire(cursor), ctx->nameOf(nets_by_udata.at(wd.reserved_net)),
                              ctx->nameOf(net));
                wd.reserved_net = net->udata;
                if (cursor == src)
                    break;
                WireId next_cursor;
                for (auto uh : ctx->getPipsUphill(cursor)) {
                    WireId w = ctx->getPipSrcWire(uh);
                    if (is_wire_undriveable(w, net))
                        continue;
                    if (next_cursor != WireId()) {
                        done = true;
                        break;
                    }
                    next_cursor = w;
                }
                if (next_cursor == WireId())
                    break;
                cursor = next_cursor;
            }
        }
        return did_something;
    }

    void find_all_reserved_wires()
    {
        // Run iteratively, as reserving wires for one net might limit choices for another
        bool did_something = false;
        do {
            did_something = false;
            for (auto net : nets_by_udata) {
                auto &nd = nets.at(net->udata);
                WireId src = ctx->getNetinfoSourceWire(net);
                if (src == WireId())
                    continue;
                pool<WireId> sink_wires;
                bool all_pre_routed = true;
                for (auto usr : net->users.enumerate()) {
                    for (auto &sink : nd.arcs.at(usr.index.idx())) {
                        if (!sink.pre_routed)
                            all_pre_routed = false;
                    }
                    for (auto sink_wire : ctx->getNetinfoSinkWires(net, usr.value))
                        sink_wires.insert(sink_wire);
                }
                if (all_pre_routed)
                    continue;
                did_something |= reserve_driver_wires_for_arc(net, sink_wires);
                for (auto usr : net->users.enumerate())
                    did_something |= reserve_sink_wires_for_arc(net, usr.index);
            }
        } while (did_something);
    }

    // Lowest delay each wire's pips were walked at in the current search, per direction (fwd, bwd), for contexts
    // without a private VisitState; only kept for router2/staleSkip=expand (track_expanded).  Reset with the visit
    // data through dirty_wires.
    bool track_expanded = false;
    std::vector<float> shared_expanded[2];

    // Visit-data accessors: the context's private VisitState if it has one, else PerWireData's fields
    float &visit_cost(ThreadContext &t, int dir, int wire)
    {
        if (t.vs != nullptr)
            return t.vs->v[dir][wire].cost;
        auto &wd = flat_wires[wire];
        return dir ? wd.cost_bwd : wd.cost_fwd;
    }
    PipId &visit_pip(ThreadContext &t, int dir, int wire)
    {
        if (t.vs != nullptr)
            return t.vs->v[dir][wire].pip;
        auto &wd = flat_wires[wire];
        return dir ? wd.pip_bwd : wd.pip_fwd;
    }
    std::vector<float> &visit_expanded(ThreadContext &t, int dir)
    {
        return t.vs != nullptr ? t.vs->expanded[dir] : shared_expanded[dir];
    }

    // Called for each popped queue entry that reaches the pip walk (dir 0 = fwd, 1 = bwd); true when the walk is
    // to be skipped (see Router2Cfg::stale_skip).
    bool skip_expansion(ThreadContext &t, int dir, int wire, float delay)
    {
        switch (cfg.stale_skip) {
        case Router2Cfg::STALE_SKIP_EXPAND: {
            float &expanded = visit_expanded(t, dir)[wire];
            if (expanded <= delay)
                return true;
            expanded = delay;
            return false;
        }
        case Router2Cfg::STALE_SKIP_POP:
            return visit_cost(t, dir, wire) < delay;
        default:
            return false;
        }
    }

    void reset_wires(ThreadContext &t)
    {
        for (int d = 0; d < 2; d++) {
            auto &exp = visit_expanded(t, d);
            for (auto w : t.dirty_wires[d]) {
                visit_pip(t, d, w) = PipId();
                visit_cost(t, d, w) = PerWireData::NOT_VISITED;
                if (track_expanded)
                    exp[w] = PerWireData::NOT_VISITED;
            }
            t.dirty_wires[d].clear();
        }
    }

    // These nets have very-high-fanout pips and special rules must be followed (only working backwards) to avoid
    // crippling perf
    bool is_dedi_const_net(const NetInfo *net) { return net->constant_value != IdString(); }

    void update_wire_by_loc(ThreadContext &t, NetInfo *net, store_index<PortRef> i, size_t phys_pin, bool is_mt)
    {
        if (is_dedi_const_net(net))
            return;
        auto &nd = nets.at(net->udata);
        auto &ad = nd.arcs.at(i.idx()).at(phys_pin);
        WireId cursor = ad.sink_wire;
        if (!nd.wires.count(cursor))
            return;
        while (cursor != nd.src_wire) {
            // In a multi-threaded phase, a wire outside the thread's box (of a kept route) must not seed the
            // search: seeding writes its visit data, which belongs to another thread of the phase.
            const bool oob = is_mt && !thread_test_wire(t, wire_data(cursor));
            if (!oob && !t.in_wire_by_loc.count(cursor)) {
                t.in_wire_by_loc.insert(cursor);
                for (auto dh : ctx->getPipsDownhill(cursor)) {
                    Loc dh_loc = ctx->getPipLocation(dh);
                    t.wire_by_loc[std::make_pair(dh_loc.x, dh_loc.y)].insert(cursor);
                }
            }
            cursor = ctx->getPipSrcWire(nd.wires.at(cursor).first);
        }
    }

    // Functions for marking wires as visited, and checking if they have already been visited
    void set_visited(ThreadContext &t, int dir, int wire, PipId pip, float cost)
    {
        float &c = visit_cost(t, dir, wire);
        if (c == PerWireData::NOT_VISITED)
            t.dirty_wires[dir].push_back(wire);
        visit_pip(t, dir, wire) = pip;
        c = cost;
    }
    void set_visited_fwd(ThreadContext &t, int wire, PipId pip, float cost) { set_visited(t, 0, wire, pip, cost); }
    void set_visited_bwd(ThreadContext &t, int wire, PipId pip, float cost) { set_visited(t, 1, wire, pip, cost); }

    bool was_visited(ThreadContext &t, int dir, int wire, float cost)
    {
        const float c = visit_cost(t, dir, wire);
        return c != PerWireData::NOT_VISITED && c <= cost;
    }
    bool was_visited_fwd(ThreadContext &t, int wire, float cost) { return was_visited(t, 0, wire, cost); }
    bool was_visited_bwd(ThreadContext &t, int wire, float cost) { return was_visited(t, 1, wire, cost); }

    float get_arc_crit(NetInfo *net, store_index<PortRef> i)
    {
        if (!timing_driven)
            return 0;
        return tmg.get_criticality(CellPortKey(net->users.at(i)));
    }

    bool arc_failed_slack(NetInfo *net, store_index<PortRef> usr_idx)
    {
        return timing_driven_ripup &&
               (tmg.get_setup_slack(CellPortKey(net->users.at(usr_idx))) < (2 * ctx->getDelayEpsilon()));
    }

    // route_arc's backtrace: bind_pip_internal, or for a speculative search (ThreadContext::spec_record) only its
    // per-net part (the net's tree; specBatch is off when the arch has resource groups), logged for the commit.
    void spec_bind(ThreadContext &t, PerNetData &nd, store_index<PortRef> i, int wire, PipId pip)
    {
        if (t.spec_record == nullptr) {
            bind_pip_internal(nd, i, wire, pip);
            return;
        }
        auto &wd = flat_wires.at(wire);
        auto found = nd.wires.find(wd.w);
        const bool fresh = found == nd.wires.end();
        if (fresh) {
            nd.wires.emplace(wd.w, std::make_pair(pip, 1));
            t.spec_fresh.insert(wire);
        } else {
            NPNR_ASSERT(found->second.first == pip);
            ++found->second.second;
        }
        t.spec_record->push_back(SpecBind{wire, fresh});
    }

    ArcRouteResult route_arc(ThreadContext &t, NetInfo *net, store_index<PortRef> i, size_t phys_pin, bool is_mt,
                             bool is_bb = true)
    {
        // Do some initial lookups and checks
        auto arc_start = std::chrono::high_resolution_clock::now();
        auto &nd = nets[net->udata];
        auto &ad = nd.arcs.at(i.idx()).at(phys_pin);
        auto &usr = net->users.at(i);
        bool const_mode = is_dedi_const_net(net);
        ROUTE_LOG_DBG("Routing arc %d of net '%s' (%d, %d) -> (%d, %d)\n", i.idx(), ctx->nameOf(net), ad.bb.x0,
                      ad.bb.y0, ad.bb.x1, ad.bb.y1);
        WireId src_wire = ctx->getNetinfoSourceWire(net), dst_wire = ctx->getNetinfoSinkWire(net, usr, phys_pin);
        if (src_wire == WireId() && !const_mode)
            ARC_LOG_ERR("No wire found for port %s on source cell %s.\n", ctx->nameOf(net->driver.port),
                        ctx->nameOf(net->driver.cell));
        if (dst_wire == WireId())
            ARC_LOG_ERR("No wire found for port %s on destination cell %s.\n", ctx->nameOf(usr.port),
                        ctx->nameOf(usr.cell));
        int src_wire_idx = const_mode ? -1 : wire_to_idx.at(src_wire);
        int dst_wire_idx = wire_to_idx.at(dst_wire);
        // Calculate a timing weight based on criticality
        float crit = get_arc_crit(net, i);
        float crit_weight = std::max<float>(0.05f, (1.0f - std::pow(crit, 2)));
        ROUTE_LOG_DBG("     crit=%.3f crit_weight=%.3f\n", crit, crit_weight);
        // Check if arc was already done _in this iteration_
        if (t.processed_sinks.count(dst_wire))
            return ARC_SUCCESS;

        // We have two modes:
        //     0. starting within a small range of existing routing
        //     1. expanding from all routing
        int mode = 0;
        if (net->users.entries() < 4 || nd.wires.empty() || (crit > 0.95))
            mode = 1;

        // This records the point where forwards and backwards routing met
        int midpoint_wire = -1;
        float best_midpoint_cost = 0;
        int explored = 1;

        for (; mode < 2; mode++) {
            // Clear out the queues
            if (!t.fwd_queue.empty()) {
                std::priority_queue<QueuedWire, std::vector<QueuedWire>, QueuedWire::Greater> new_queue;
                t.fwd_queue.swap(new_queue);
            }
            if (!t.bwd_queue.empty()) {
                std::priority_queue<QueuedWire, std::vector<QueuedWire>, QueuedWire::Greater> new_queue;
                t.bwd_queue.swap(new_queue);
            }
            // Unvisit any previously visited wires
            reset_wires(t);

            ROUTE_LOG_DBG("src_wire = %s -> dst_wire = %s\n", ctx->nameOfWire(src_wire), ctx->nameOfWire(dst_wire));

            // Add 'forward' direction startpoints to queue
            auto seed_queue_fwd = [&](WireId wire) {
                WireScore base_score;
                base_score.delay = 0;
                base_score.cost = 0;
                int wire_idx = wire_to_idx.at(wire);
                base_score.togo_cost = get_togo_cost(net, i, wire_idx, dst_wire, false, crit_weight);
                t.fwd_queue.push(QueuedWire(wire_idx, base_score));
                set_visited_fwd(t, wire_idx, PipId(), 0.0);
            };
            auto &dst_data = flat_wires.at(dst_wire_idx);
            // Look for nearby existing routing
            for (int dy = -cfg.bb_margin_y; dy <= cfg.bb_margin_y; dy++)
                for (int dx = -cfg.bb_margin_x; dx <= cfg.bb_margin_x; dx++) {
                    auto fnd = t.wire_by_loc.find(std::make_pair(dst_data.x + dx, dst_data.y + dy));
                    if (fnd == t.wire_by_loc.end())
                        continue;
                    for (WireId wire : fnd->second) {
                        ROUTE_LOG_DBG("   seeding with %s\n", ctx->nameOfWire(wire));
                        seed_queue_fwd(wire);
                    }
                }

            if (mode == 0 && t.fwd_queue.size() < 4)
                continue;
            if (!const_mode) {
                if (mode == 1) {
                    // Seed forwards with the source wire, if less than 8 existing wires added
                    seed_queue_fwd(src_wire);
                } else {
                    set_visited_fwd(t, src_wire_idx, PipId(), 0.0);
                }
            }
            auto seed_queue_bwd = [&](WireId wire) {
                WireScore base_score;
                base_score.delay = 0;
                base_score.cost = 0;
                int wire_idx = wire_to_idx.at(wire);
                base_score.togo_cost = get_togo_cost(net, i, wire_idx, src_wire, true, crit_weight);
                t.bwd_queue.push(QueuedWire(wire_idx, base_score));
                set_visited_bwd(t, wire_idx, PipId(), 0.0);
            };

            // Seed backwards with the dest wire
            seed_queue_bwd(dst_wire);

            int toexplore = 25000 * std::max(1, (ad.bb.x1 - ad.bb.x0) + (ad.bb.y1 - ad.bb.y0));
            int iter = 0;

            // Both queues must be live. The source and the sink start out visited and both
            // directions apply the same checks to the wires they add, so once one queue runs
            // empty without meeting the other search, the box has no path the searches can use.
            // Only a dedicated constant net in mode 1 searches backwards alone.
            const bool backwards_only = (mode == 1) && const_mode;
            while ((backwards_only ? !t.bwd_queue.empty() : (!t.fwd_queue.empty() && !t.bwd_queue.empty())) &&
                   ((!is_bb && midpoint_wire == -1) || iter < toexplore)) {
                ++iter;
                const bool time_to_report_progress = (iter % 5000000) == 0;
                if (time_to_report_progress)
                    log_warning("route_arc: net %s, %s -> %s: %d iterations (fwd %zu, bwd %zu, bb %d)\n", ctx->nameOf(net),
                                ctx->nameOfWire(src_wire), ctx->nameOfWire(dst_wire), iter, t.fwd_queue.size(),
                                t.bwd_queue.size(), int(is_bb));
                if (!t.fwd_queue.empty() && !const_mode) {
                    // Explore forwards
                    auto curr = t.fwd_queue.top();
                    t.fwd_queue.pop();
                    ++explored;
                    if (was_visited_bwd(t, curr.wire, std::numeric_limits<float>::max())) {
                        // Meet in the middle; done
                        midpoint_wire = curr.wire;
                        break;
                    }
                    auto &curr_data = flat_wires.at(curr.wire);
                    const bool skip_walk = skip_expansion(t, 0, curr.wire, curr.score.delay);
                    for (PipId dh : ctx->getPipsDownhill(curr_data.w)) {
                        if (skip_walk)
                            break;
                        // Skip pips outside of box in bounding-box mode
                        if (is_bb && !hit_test_pip(nd.bb, ctx->getPipLocation(dh)))
                            continue;
                        if (!ctx->checkPipAvailForNet(dh, net))
                            continue;
                        WireId next = ctx->getPipDstWire(dh);
                        int next_idx = wire_to_idx.at(next);
                        WireScore next_score;
                        next_score.delay = curr.score.delay + cfg.get_base_cost(ctx, next, dh, crit_weight);
                        next_score.cost = curr.score.cost + score_wire_for_arc(net, i, phys_pin, next, dh, crit_weight,
                                                                               !t.spec_fresh.empty() &&
                                                                                       t.spec_fresh.count(next_idx));
                        next_score.togo_cost =
                                cfg.estimate_weight * get_togo_cost(net, i, next_idx, dst_wire, false, crit_weight);
                        if (was_visited_fwd(t, next_idx, next_score.delay)) {
                            // Don't expand the same node twice.
                            continue;
                        }
                        auto &nwd = flat_wires.at(next_idx);
                        if (nwd.reserved_net == PerWireData::RESERVED_UNAVAILABLE)
                            continue;
                        // Reserved for another net
                        if (nwd.reserved_net != -1 && nwd.reserved_net != net->udata)
                            continue;
                        // Don't allow the same wire to be bound to the same net with a different driving pip
                        auto fnd_wire = nd.wires.find(next);
                        if (fnd_wire != nd.wires.end() && fnd_wire->second.first != dh)
                            continue;
                        // Don't allow the same resource to be bound to the same net with a different value
                        auto resource_key = ctx->getResourceKeyForPip(dh);
                        if (resource_key != GroupId()) {
                            auto fnd_resource = nd.resources.find(resource_key);
                            if (fnd_resource != nd.resources.end() &&
                                fnd_resource->second.value != ctx->getResourceValueForPip(dh))
                                continue;
                        }
                        if (!thread_test_wire(t, nwd))
                            continue; // thread safety issue
                        set_visited_fwd(t, next_idx, dh, next_score.delay);
                        t.fwd_queue.push(QueuedWire(next_idx, next_score, t.rng.rng()));
                    }
                }
                if (!t.bwd_queue.empty()) {
                    // Explore backwards
                    auto curr = t.bwd_queue.top();
                    t.bwd_queue.pop();
                    ++explored;
                    auto &curr_data = flat_wires.at(curr.wire);
                    if (const_mode && ctx->getWireConstantValue(curr_data.w) == net->constant_value) {
                        if (midpoint_wire == -1) {
                            midpoint_wire = curr.wire;
                            best_midpoint_cost = curr.score.cost;
                            if (curr_cong_weight >= 10) {
                                // try harder at this point to prevent infinite iterations when constants conflict
                                toexplore = iter + std::min(200, int(curr.score.cost));
                            } else {
                                break;
                            }
                        } else if (curr.score.cost < best_midpoint_cost) {
                            midpoint_wire = curr.wire;
                            best_midpoint_cost = curr.score.cost;
                        }
                    } else {
                        if (was_visited_fwd(t, curr.wire, std::numeric_limits<float>::max())) {
                            // Meet in the middle; done
                            midpoint_wire = curr.wire;
                            break;
                        }
                    }
                    // Don't allow the same wire to be bound to the same net with a different driving pip
                    PipId bound_pip;
                    auto fnd_wire = nd.wires.find(curr_data.w);
                    if (fnd_wire != nd.wires.end())
                        bound_pip = fnd_wire->second.first;

                    const bool skip_walk = skip_expansion(t, 1, curr.wire, curr.score.delay);
                    for (PipId uh : ctx->getPipsUphill(curr_data.w)) {
                        if (skip_walk)
                            break;
                        if (bound_pip != PipId() && bound_pip != uh)
                            continue;
                        if (is_bb && !hit_test_pip(nd.bb, ctx->getPipLocation(uh)))
                            continue;
                        if (!ctx->checkPipAvailForNet(uh, net))
                            continue;
                        WireId next = ctx->getPipSrcWire(uh);
                        int next_idx = wire_to_idx.at(next);
                        WireScore next_score;
                        next_score.delay = curr.score.delay + cfg.get_base_cost(ctx, next, uh, crit_weight);
                        next_score.cost = curr.score.cost + score_wire_for_arc(net, i, phys_pin, next, uh, crit_weight,
                                                                               !t.spec_fresh.empty() &&
                                                                                       t.spec_fresh.count(next_idx));
                        next_score.togo_cost = const_mode
                                                       ? 0
                                                       : cfg.estimate_weight * get_togo_cost(net, i, next_idx, src_wire,
                                                                                             true, crit_weight);
                        if (was_visited_bwd(t, next_idx, next_score.delay)) {
                            // Don't expand the same node twice.
                            continue;
                        }
                        auto &nwd = flat_wires.at(next_idx);
                        if (nwd.reserved_net == PerWireData::RESERVED_UNAVAILABLE)
                            continue;
                        // Reserved for another net
                        if (nwd.reserved_net != -1 && nwd.reserved_net != net->udata)
                            continue;
                        // Don't allow the same resource to be bound to the same net with a different value
                        auto resource_key = ctx->getResourceKeyForPip(uh);
                        if (resource_key != GroupId()) {
                            auto fnd_resource = nd.resources.find(resource_key);
                            if (fnd_resource != nd.resources.end() &&
                                fnd_resource->second.value != ctx->getResourceValueForPip(uh))
                                continue;
                        }
                        if (!thread_test_wire(t, nwd))
                            continue; // thread safety issue
                        set_visited_bwd(t, next_idx, uh, next_score.delay);
                        t.bwd_queue.push(QueuedWire(next_idx, next_score, t.rng.rng()));
                    }
                }
            }
            if (midpoint_wire != -1)
                break;
        }
        ArcRouteResult result = ARC_SUCCESS;
        if (midpoint_wire != -1) {
            ROUTE_LOG_DBG("   Routed (explored %d wires): ", explored);
            if (const_mode) {
                bind_pip_internal(nd, i, midpoint_wire, PipId());
            } else {
                int cursor_bwd = midpoint_wire;
                while (was_visited_fwd(t, cursor_bwd, std::numeric_limits<float>::max())) {
                    PipId pip = visit_pip(t, 0, cursor_bwd);
                    if (pip == PipId() && cursor_bwd != src_wire_idx)
                        break;
                    spec_bind(t, nd, i, cursor_bwd, pip);
                    if (ctx->debug && !is_mt) {
                        auto &wd = flat_wires.at(cursor_bwd);
                        ROUTE_LOG_DBG("      fwd wire: %s (curr %d hist %f share %d)\n", ctx->nameOfWire(wd.w),
                                      wd.curr_cong - 1, wd.hist_cong_cost, nd.wires.at(wd.w).second);
                    }
                    if (pip == PipId()) {
                        break;
                    }
                    auto resource_key = ctx->getResourceKeyForPip(pip);
                    if (resource_key != GroupId()) {
                        ROUTE_LOG_DBG("         fwd pip: %s (%d, %d) %s = %d\n", ctx->nameOfPip(pip),
                                      ctx->getPipLocation(pip).x, ctx->getPipLocation(pip).y,
                                      ctx->nameOfGroup(resource_key), ctx->getResourceValueForPip(pip));
                    } else {
                        ROUTE_LOG_DBG("         fwd pip: %s (%d, %d)\n", ctx->nameOfPip(pip),
                                      ctx->getPipLocation(pip).x, ctx->getPipLocation(pip).y);
                    }
                    cursor_bwd = wire_to_idx.at(ctx->getPipSrcWire(pip));
                }

                while (cursor_bwd != src_wire_idx) {
                    // Tack onto existing routing
                    WireId bwd_w = flat_wires.at(cursor_bwd).w;
                    if (!nd.wires.count(bwd_w))
                        break;
                    auto &bound = nd.wires.at(bwd_w);
                    PipId pip = bound.first;
                    if (ctx->debug && !is_mt) {
                        auto &wd = flat_wires.at(cursor_bwd);
                        ROUTE_LOG_DBG("      ext wire: %s (curr %d hist %f share %d)\n", ctx->nameOfWire(wd.w),
                                      wd.curr_cong - 1, wd.hist_cong_cost, bound.second);
                    }
                    spec_bind(t, nd, i, cursor_bwd, pip);
                    if (pip == PipId())
                        break;
                    cursor_bwd = wire_to_idx.at(ctx->getPipSrcWire(pip));
                }

                NPNR_ASSERT(cursor_bwd == src_wire_idx);
            }

            int cursor_fwd = midpoint_wire;
            while (was_visited_bwd(t, cursor_fwd, std::numeric_limits<float>::max())) {
                PipId pip = visit_pip(t, 1, cursor_fwd);
                if (pip == PipId()) {
                    break;
                }
                auto resource_key = ctx->getResourceKeyForPip(pip);
                if (resource_key != GroupId()) {
                    ROUTE_LOG_DBG("         bwd pip: %s (%d, %d) %s = %d\n", ctx->nameOfPip(pip),
                                  ctx->getPipLocation(pip).x, ctx->getPipLocation(pip).y,
                                  ctx->nameOfGroup(resource_key), ctx->getResourceValueForPip(pip));
                } else {
                    ROUTE_LOG_DBG("         bwd pip: %s (%d, %d)\n", ctx->nameOfPip(pip), ctx->getPipLocation(pip).x,
                                  ctx->getPipLocation(pip).y);
                }

                cursor_fwd = wire_to_idx.at(ctx->getPipDstWire(pip));
                spec_bind(t, nd, i, cursor_fwd, pip);
                if (ctx->debug && !is_mt) {
                    auto &wd = flat_wires.at(cursor_fwd);
                    ROUTE_LOG_DBG("      bwd wire: %s (curr %d hist %f share %d)\n", ctx->nameOfWire(wd.w),
                                  wd.curr_cong - 1, wd.hist_cong_cost, nd.wires.at(wd.w).second);
                }
            }
            NPNR_ASSERT(cursor_fwd == dst_wire_idx);

            update_wire_by_loc(t, net, i, phys_pin, is_mt);
            t.processed_sinks.insert(dst_wire);
            ad.routed = true;
            auto arc_end = std::chrono::high_resolution_clock::now();
            ROUTE_LOG_DBG("Routing arc %d of net '%s' (is_bb = %d) took %02fs\n", i.idx(), ctx->nameOf(net), is_bb,
                          std::chrono::duration<float>(arc_end - arc_start).count());
        } else {
            auto arc_end = std::chrono::high_resolution_clock::now();
            ROUTE_LOG_DBG("Failed routing arc %d of net '%s' (is_bb = %d) took %02fs\n", i.idx(), ctx->nameOf(net),
                          is_bb, std::chrono::duration<float>(arc_end - arc_start).count());
            result = ARC_RETRY_WITHOUT_BB;
        }
        reset_wires(t);
        return result;
    }
#undef ARC_ERR

    bool route_net(ThreadContext &t, NetInfo *net, bool is_mt)
    {

#ifdef ARCH_ECP5
        if (net->is_global)
            return true;
#endif

        ROUTE_LOG_DBG("Routing net '%s'...\n", ctx->nameOf(net));

        auto rstart = std::chrono::high_resolution_clock::now();

        // Nothing to do if net is undriven
        if (net->driver.cell == nullptr)
            return true;

        bool have_failures = false;
        t.processed_sinks.clear();
        t.route_arcs.clear();
        t.wire_by_loc.clear();
        t.in_wire_by_loc.clear();
        auto &nd = nets.at(net->udata);
        bool failed_slack = false;
        for (auto usr : net->users.enumerate())
            failed_slack |= arc_failed_slack(net, usr.index);
        for (auto usr : net->users.enumerate()) {
            auto &ad = nd.arcs.at(usr.index.idx());
            for (size_t j = 0; j < ad.size(); j++) {
                // Ripup failed arcs to start with, but keep a locked binding
                // that still reaches the source: it cannot be routed again.
                // Check if arc is already legally routed
                const bool locked_to_source = arc_is_locked_to_source(net, usr.index, j);
                const bool keep_existing_route =
                        locked_to_source ||
                        (!failed_slack && check_arc_routing(net, usr.index, j, is_mt ? &t : nullptr));
                if (keep_existing_route) {
                    update_wire_by_loc(t, net, usr.index, j, is_mt);
                    continue;
                }

                // Ripup arc to start with
                ripup_arc(net, usr.index, j, is_mt ? &t : nullptr);
                t.route_arcs.emplace_back(usr.index, j);
            }
        }
        // Route most critical arc first
        std::stable_sort(t.route_arcs.begin(), t.route_arcs.end(),
                         [&](std::pair<store_index<PortRef>, size_t> a, std::pair<store_index<PortRef>, size_t> b) {
                             return get_arc_crit(net, a.first) > get_arc_crit(net, b.first);
                         });
        for (auto a : t.route_arcs) {
            const bool this_net_needs_no_bounding_box = nd.bb_useless && !is_mt;
            auto res1 = this_net_needs_no_bounding_box ? ARC_RETRY_WITHOUT_BB
                                                      : route_arc(t, net, a.first, a.second, is_mt, true);
            if (res1 == ARC_FATAL)
                return false; // Arc failed irrecoverably
            else if (res1 == ARC_RETRY_WITHOUT_BB) {
                if (is_mt) {
                    // Can't break out of bounding box in multi-threaded mode, so mark this arc as a failure
                    have_failures = true;
                } else {
                    // Attempt a re-route without the bounding box constraint
                    ROUTE_LOG_DBG("Rerouting arc %d.%d of net '%s' without bounding box, possible tricky routing...\n",
                                  a.first.idx(), int(a.second), ctx->nameOf(net));
                    auto res2 = route_arc(t, net, a.first, a.second, is_mt, false);
                    const bool the_unbounded_search_was_needed = (res2 == ARC_SUCCESS);
                    if (the_unbounded_search_was_needed)
                        nd.bb_useless = true;
                    // If this also fails, no choice but to give up
                    if (res2 != ARC_SUCCESS) {
                        if (ctx->debug) {
                            log_info("Pre-bound routing: \n");
                            for (auto &wire_pair : net->wires) {
                                log("        %s", ctx->nameOfWire(wire_pair.first));
                                if (wire_pair.second.pip != PipId())
                                    log(" %s", ctx->nameOfPip(wire_pair.second.pip));
                                log("\n");
                            }
                        }
                        log_error("Failed to route arc %d.%d of net '%s', from %s to %s.\n", a.first.idx(),
                                  int(a.second), ctx->nameOf(net), ctx->nameOfWire(ctx->getNetinfoSourceWire(net)),
                                  ctx->nameOfWire(ctx->getNetinfoSinkWire(net, net->users.at(a.first), a.second)));
                    }
                }
            }
        }
        if (cfg.perf_profile) {
            auto rend = std::chrono::high_resolution_clock::now();
            nets.at(net->udata).total_route_us +=
                    (std::chrono::duration_cast<std::chrono::microseconds>(rend - rstart).count());
        }
        return !have_failures;
    }
#undef ROUTE_LOG_DBG

    int total_wire_use = 0;
    int overused_wires = 0;
    int total_wire_overuse = 0;
    int total_resource_use = 0;
    int overused_resources = 0;
    int total_resource_overuse = 0;
    std::vector<int> route_queue;
    std::set<int> failed_nets;

    // Size a net's bounding box from its timing criticality, not from how many
    // times it has failed to route.  This is the inverse of grow-on-congestion:
    // a critical net (crit -> 1) gets the TIGHTEST box, which forces its route
    // short and leaves the negotiated-congestion loop to clear the short lanes
    // for it by ripping up the slack nets in the way; a slack net (crit -> 0)
    // gets the LOOSEST box, free to detour around congestion and stay off those
    // lanes.  The box thus encodes "how short must this be", which is a timing
    // property, rather than "how stuck is this", which drove the divergence.
    //
    // bb_expansions is added on top as a back-off: a critical net that its tight
    // box leaves genuinely unroutable earns a little room per failed iteration
    // (capped), and gets it back the moment it routes clean.  So the tightness
    // is a target, not a trap.
    void apply_budget_bb(PerNetData &nd)
    {
        // crit in [0,1]; loose in [0,1] is 0 for the most critical net.
        float loose = nd.max_crit >= 1.0f ? 0.0f : (1.0f - nd.max_crit);
        int span_x = cfg.bb_margin_x + int((cfg.bb_budget_max - cfg.bb_margin_x) * loose) + nd.bb_expansions;
        int span_y = cfg.bb_margin_y + int((cfg.bb_budget_max - cfg.bb_margin_y) * loose) + nd.bb_expansions;
        nd.bb.x0 = std::max(nd.pin_bb.x0 - span_x, 0);
        nd.bb.y0 = std::max(nd.pin_bb.y0 - span_y, 0);
        nd.bb.x1 = std::min(nd.pin_bb.x1 + span_x, ctx->getGridDimX());
        nd.bb.y1 = std::min(nd.pin_bb.y1 + span_y, ctx->getGridDimY());
    }

    void update_congestion()
    {
        total_wire_overuse = 0;
        overused_wires = 0;
        total_wire_use = 0;
        total_resource_overuse = 0;
        overused_resources = 0;
        total_resource_use = 0;
        failed_nets.clear();
        pool<WireId> already_updated_wires;
        pool<GroupId> already_updated_resources;
        for (size_t i = 0; i < nets.size(); i++) {
            auto &nd = nets.at(i);
            for (const auto &w : nd.wires) {
                ++total_wire_use;
                auto &wd = wire_data(w.first);
                if (wd.curr_cong > 1) {
                    if (already_updated_wires.count(w.first)) {
                        ++total_wire_overuse;
                    } else {
                        if (curr_cong_weight > 0)
                            wd.hist_cong_cost =
                                    std::min(1e9, wd.hist_cong_cost + (wd.curr_cong - 1) * hist_cong_weight);
                        already_updated_wires.insert(w.first);
                        ++overused_wires;
                    }
                    failed_nets.insert(i);
                }
            }
            for (const auto &r : nd.resources) {
                ++total_resource_use;
                auto &rd = resource_data(r.first);
                if (rd.value_count.size() > 1) {
                    if (already_updated_resources.count(r.first)) {
                        ++total_resource_overuse;
                    } else {
                        if (curr_cong_weight > 0)
                            rd.hist_cong_cost =
                                    std::min(1e9, rd.hist_cong_cost + (rd.value_count.size() - 1) * hist_cong_weight);
                        already_updated_resources.insert(r.first);
                        ++overused_resources;
                    }
                    failed_nets.insert(i);
                }
            }
        }
        for (int n : failed_nets) {
            auto &net_data = nets.at(n);
            ++net_data.fail_count;
            bool third_consecutive_failure = (net_data.fail_count % 3) == 0;
            if (third_consecutive_failure) {
                // Every three times a net fails to route, expand the bounding box to increase the search space.
                //
                // Unbounded, this is one tile per side every third overused
                // iteration, forever: a net that stays congested for 160
                // iterations ends up with a box 53 tiles bigger on every side
                // than it started, which on this fabric is the whole device.
                // That is the regime in which large designs DIVERGE -- overuse
                // falls to a floor around iteration 30 and then climbs, with
                // total wire use climbing alongside it, because a net with a
                // device-sized box and a present-cost weight that has grown
                // without limit takes an ever-longer detour, and the detours
                // collide with each other faster than the hotspots clear.  A
                // wider box in that regime is more room to make a worse
                // choice.  So with bbExpandMax set, stop growing after that
                // many expansions.
                bool bb_expansion_allowed = cfg.bb_expand_max == 0 || net_data.bb_expansions < cfg.bb_expand_max;
                if (cfg.bb_budget) {
                    // The box is rebuilt from criticality every iteration, so
                    // growing it here would be overwritten; accumulate the
                    // back-off margin instead and let apply_budget_bb() pick it
                    // up next iteration.  Capped so a stubborn net cannot walk
                    // its box across the device the way the unbounded path did.
                    int cap = cfg.bb_expand_max > 0 ? cfg.bb_expand_max : 12;
                    if (net_data.bb_expansions < cap)
                        ++net_data.bb_expansions;
                } else if (bb_expansion_allowed) {
                    ctx->expandBoundingBox(net_data.bb);
                    ++net_data.bb_expansions;
                }
            }
        }
        // ...and let the pressure decay.  A net that routes clean this
        // iteration no longer needs the box it earned while it was congested;
        // give it back its starting box, so that when a neighbour disturbs it
        // later it searches close to home first rather than across the device.
        // Only with bbExpandMax set or in budget mode, so the default path is
        // untouched.
        bool reset_bb_after_clean_route = cfg.bb_expand_max > 0 || cfg.bb_budget;
        if (reset_bb_after_clean_route) {
            for (size_t i = 0; i < nets.size(); i++) {
                auto &nd = nets.at(i);
                bool net_did_not_just_recover = nd.fail_count == 0 || failed_nets.count(int(i));
                if (net_did_not_just_recover)
                    continue;
                nd.fail_count = 0;
                nd.bb_expansions = 0;
                if (!cfg.bb_budget)
                    nd.bb = nd.base_bb; // budget mode rebuilds bb from crit next iteration
            }
        }
    }

    bool bind_and_check(NetInfo *net, store_index<PortRef> usr_idx, int phys_pin)
    {
#ifdef ARCH_ECP5
        if (net->is_global)
            return true;
#endif
        bool success = true;
        auto &nd = nets.at(net->udata);
        auto &ad = nd.arcs.at(usr_idx.idx()).at(phys_pin);
        auto &usr = net->users.at(usr_idx);
        WireId src = ctx->getNetinfoSourceWire(net);
        // Skip routes with no source
        if (src == WireId() && net->constant_value == IdString())
            return true;
        WireId dst = ctx->getNetinfoSinkWire(net, usr, phys_pin);
        if (dst == WireId())
            return true;

        // Skip routes where there is no routing (special cases)
        if (!ad.routed) {
            if ((src == dst) && ctx->getBoundWireNet(dst) != net)
                ctx->bindWire(src, net, STRENGTH_WEAK);
            if (ctx->debug) {
                log("Net %s not routed, not binding\n", ctx->nameOf(net));
            }
            return true;
        }

        WireId cursor = dst;

        std::vector<PipId> to_bind;

        while (cursor != src) {
            if (!ctx->checkWireAvail(cursor)) {
                NetInfo *bound_net = ctx->getBoundWireNet(cursor);
                if (bound_net != net) {
                    if (ctx->verbose) {
                        if (bound_net != nullptr) {
                            log_info("Failed to bind wire %s to net %s, bound to net %s\n", ctx->nameOfWire(cursor),
                                     net->name.c_str(ctx), bound_net->name.c_str(ctx));
                        } else {
                            log_info("Failed to bind wire %s to net %s, bound net nullptr\n", ctx->nameOfWire(cursor),
                                     net->name.c_str(ctx));
                        }
                    }
                    success = false;
                    break;
                }
            }
            if (!nd.wires.count(cursor)) {
                log("Failure details:\n");
                log("    Cursor: %s\n", ctx->nameOfWire(cursor));
                log_error("Internal error; incomplete route tree for arc %d of net %s.\n", usr_idx.idx(),
                          ctx->nameOf(net));
            }
            PipId p = nd.wires.at(cursor).first;
            if (ctx->checkPipAvailForNet(p, net)) {
                NetInfo *bound_net = ctx->getBoundPipNet(p);
                if (bound_net == nullptr) {
                    to_bind.push_back(p);
                }
            } else if (!ad.pre_routed ||
                       ctx->getBoundPipNet(p) != net) { // allow pre routing to break normal validity checking rules
                if (ctx->verbose) {
                    log_info("Failed to bind pip %s to net %s\n", ctx->nameOfPip(p), net->name.c_str(ctx));
                }
                success = false;
                break;
            }
            cursor = ctx->getPipSrcWire(p);
            if (net->constant_value != IdString() && ctx->getWireConstantValue(cursor) == net->constant_value) {
                src = cursor;
                break;
            }
        }

        if (success) {
            if (ctx->getBoundWireNet(src) == nullptr)
                ctx->bindWire(src, net, STRENGTH_WEAK);
            for (auto tb : to_bind)
                ctx->bindPip(tb, net, STRENGTH_WEAK);
        } else {
            ripup_arc(net, usr_idx, phys_pin);
            failed_nets.insert(net->udata);
        }
        return success;
    }

    int arch_fail = 0;
    bool bind_and_check_all()
    {
        // Make sure arch is internally consistent before we mess with it.
        ctx->check();

        bool success = true;
        std::vector<WireId> net_wires;
        for (auto net : nets_by_udata) {
#ifdef ARCH_ECP5
            if (net->is_global)
                continue;
#endif
            // Ripup wires and pips used by the net in nextpnr's structures
            net_wires.clear();
            for (auto &w : net->wires) {
                if (w.second.strength <= STRENGTH_STRONG) {
                    net_wires.push_back(w.first);
                } else if (ctx->debug) {
                    log("Net %s didn't rip up wire %s because strength was %d\n", ctx->nameOf(net),
                        ctx->nameOfWire(w.first), w.second.strength);
                }
            }
            for (auto w : net_wires)
                ctx->unbindWire(w);

            if (ctx->debug) {
                log("Ripped up %zu wires on net %s\n", net_wires.size(), ctx->nameOf(net));
            }

            // Bind the arcs using the routes we have discovered
            for (auto usr : net->users.enumerate()) {
                for (size_t phys_pin = 0; phys_pin < nets.at(net->udata).arcs.at(usr.index.idx()).size(); phys_pin++) {
                    if (!bind_and_check(net, usr.index, phys_pin)) {
                        ++arch_fail;
                        success = false;
                    }
                }
            }
        }

        // Check that the arch is still internally consistent!
        ctx->check();

        return success;
    }

    void write_congestion_by_wiretype_heatmap(std::ostream &out)
    {
        dict<IdString, std::vector<int>> cong_by_type;
        size_t max_cong = 0;
        // Build histogram
        for (auto &wd : flat_wires) {
            size_t val = wd.curr_cong;
            IdString type = ctx->getWireType(wd.w);
            max_cong = std::max(max_cong, val);
            if (cong_by_type[type].size() <= max_cong)
                cong_by_type[type].resize(max_cong + 1);
            cong_by_type[type].at(val) += 1;
        }
        // Write csv
        out << "type,";
        for (size_t i = 0; i <= max_cong; i++)
            out << "bound=" << i << ",";
        out << std::endl;
        for (auto &ty : cong_by_type) {
            out << ctx->nameOf(ty.first) << ",";
            for (int count : ty.second)
                out << count << ",";
            out << std::endl;
        }
    }

    void write_utilisation_by_wiretype_heatmap(std::ostream &out)
    {
        dict<IdString, int> util_by_type;
        for (auto &wd : flat_wires) {
            IdString type = ctx->getWireType(wd.w);
            if (wd.curr_cong > 0)
                util_by_type[type] += wd.curr_cong;
        }
        // Write csv
        for (auto &u : util_by_type)
            out << u.first.c_str(ctx) << "," << u.second << std::endl;
    }

    void write_congestion_by_coordinate_heatmap(std::ostream &out)
    {
        auto util_by_coord =
                std::vector<std::vector<int>>(ctx->getGridDimX() + 1, std::vector<int>(ctx->getGridDimY() + 1, 0));
        for (auto &wd : flat_wires)
            if (wd.curr_cong > 1)
                util_by_coord[wd.x][wd.y] += wd.curr_cong;
        // Write csv
        for (auto &x : util_by_coord) {
            for (auto y : x)
                out << y << ",";
            out << std::endl;
        }
    }

    void write_congestion_by_net_heatmap(std::ostream &out)
    {
        dict<IdString, int> congestion_by_net;
        for (size_t i = 0; i < nets_by_udata.size(); i++) {
            IdString name = nets_by_udata.at(i)->name;
            for (const auto &wire : nets.at(i).wires) {
                const auto &wd = flat_wires.at(wire_to_idx.at(wire.first));
                if (wd.curr_cong > 1)
                    congestion_by_net[name] += (wd.curr_cong - 1);
            }
        }
        // Write csv
        for (auto &u : congestion_by_net)
            out << u.first.c_str(ctx) << "," << u.second << std::endl;
    }

    // ---- spatial partitioning for parallel routing ------------------------------------------------------------
    //
    // Nets are binned into a tree of regions computed once from placement (recursive median bisection of the
    // net centroids).  Every internal node P has a split point (mx, my) and five kinds of bin: its four child
    // quadrants (recursively), two y-halves (one side of my, crossing mx), two x-halves, and its own bin
    // (crossing both).  A bin may only enqueue wires whose notional location lies in its region, so bins whose
    // regions are disjoint can run concurrently.  Execution order is a fixed DAG: a node's y-halves wait for its
    // children, its x-halves for its y-halves, its own bin for its x-halves; the root's own bin is the serial
    // bin.  Each bin routes its nets in queue order with its own RNG, so the result does not depend on how many
    // workers run the DAG or in which order ready bins are picked.
    //
    // router2/partitionLevels=1 with router2/partitionBox=routing is exactly the historical 4/2/2 scheme (same
    // split, same bins, same predicates, same RNG seeding order).  Every other configuration bins a net by a key
    // box that also contains its source, sinks and every wire it currently holds, so that ripping up or seeding
    // from its old route never touches a wire outside its bin's region.
    int mid_x = 0, mid_y = 0;

    struct PartNode
    {
        BoundingBox reg; // inclusive; the high side reaches INT_MAX, as the historical thread boxes did
        int mx = 0, my = 0, depth = 0;
        int nnets = 0;                   // nets whose centroid lies in the node (build-time, for the summary)
        int child[4] = {-1, -1, -1, -1}; // [y side * 2 + x side], side 0 = low (<= split), 1 = high (> split)
        int bin_own = -1, bin_yh[2] = {-1, -1}, bin_xh[2] = {-1, -1};
        bool leaf() const { return child[0] < 0; }
    };
    struct PartBin
    {
        BoundingBox reg;
        int node = 0;
        int kind = 0; // 0 leaf, 1 y-half, 2 x-half, 3 own bin of an internal node (the root's is the serial bin)
        std::vector<int> waiters; // bins that wait for this one
        int ndeps = 0;
    };
    struct PartTree
    {
        int levels = 0;
        bool relaxed = false; // y-halves wait only for the two children on their side (see part_build)
        std::vector<PartNode> nodes;
        std::vector<PartBin> bins; // canonical order: RNG seeding and serial-retry order
        int root_bin = -1;
        int leaves = 0;
    };
    PartTree part_tree, part_tree_legacy;

    // Per-net partitioning state (kept outside PerNetData so that the checkpoint layout is unchanged).
    enum : uint8_t
    {
        PART_WHY_NONE = 0,
        PART_WHY_OVERUSE,
        PART_WHY_MTFAIL,
        PART_WHY_BBEXP,
        PART_WHY_DETOUR,
        PART_WHY_INHERITED, // from a checkpoint's fail_count / bb_expansions
    };
    std::vector<uint8_t> part_wide;    // S1: sticky promotion, binned by its routing box; value = reason
    // Routed this iteration in a thread bin by its pin box: 1 = its routing box fits the bin's region, 2 = the
    // region cut its routing box (S2 candidates).
    std::vector<uint8_t> part_clipped;
    std::vector<int> part_detour_new; // S2 promotions of this iteration, requeued by part_after_congestion
    bool part_endgame = false;         // S3 fired: the historical scheme from now on
    int part_best_overused = std::numeric_limits<int>::max(), part_stall = 0;

    struct PartCounters
    {
        int queued = 0, by_kind[4] = {}, root = 0, wide_queued = 0, clipped = 0, cut = 0, mt_failed = 0, uncontained = 0;
        int requeued = 0;
        // S1, per iteration: overused nets still binned by their pin box, by consecutive overused iterations
        // (fail_count 1, 2, >=3).  K=1 promotes all three groups, K=2 the last two, K=3 only the last.
        int s1_fc[3] = {};
        int promoted[6] = {};
        double mt_wall = 0, mt_busy = 0, root_wall = 0, retry_wall = 0, bin_wall_max = 0;
        int workers = 0;
        bool ran = false;
        int oob_deferred = 0;
    } part_ctr;

    bool part_legacy_now() const
    {
        return part_endgame || (cfg.partition_box == Router2Cfg::PART_BOX_ROUTING && cfg.partition_levels == 1);
    }

    static int part_median(const std::map<int, int> &hist, int halfway, int fallback)
    {
        int accum = 0, m = fallback;
        for (auto &p : hist) {
            if (accum < halfway && (accum + p.second) >= halfway)
                m = p.first;
            accum += p.second;
        }
        return m;
    }

    // relaxed: a y-half waits only for the two children on its own side of my (the only ones its region overlaps)
    // instead of all four.  Only valid when every bin reads and writes strictly inside its region, i.e. not for
    // the historical scheme (legacy predicates; a net's old route may lie outside its thread box).
    void part_build(PartTree &T, int levels, bool relaxed)
    {
        T = PartTree();
        T.levels = levels;
        T.relaxed = relaxed;
        const int imax = std::numeric_limits<int>::max();
        PartNode root;
        root.reg = BoundingBox(0, 0, imax, imax);
        T.nodes.push_back(root);
        const int gx = ctx->getGridDimX(), gy = ctx->getGridDimY();
        // Split recursively; members[] holds the nets whose centroid lies in the node.
        std::function<void(int, std::vector<int> &)> split = [&](int ni, std::vector<int> &members) {
            T.nodes[ni].nnets = int(members.size());
            if (T.nodes[ni].depth >= levels)
                return;
            int mx, my;
            BoundingBox reg = T.nodes[ni].reg;
            if (ni == 0) {
                mx = mid_x; // the historical split, from partition_nets()
                my = mid_y;
            } else {
                int lox = std::max(reg.x0, 0), hix = std::min(reg.x1, gx - 1);
                int loy = std::max(reg.y0, 0), hiy = std::min(reg.y1, gy - 1);
                const int min_span = 4; // tiles; smaller cells are not worth a split
                if (hix - lox + 1 < 2 * min_span || hiy - loy + 1 < 2 * min_span || int(members.size()) < 64)
                    return;
                std::map<int, int> cxs, cys;
                for (int n : members) {
                    ++cxs[nets.at(n).cx];
                    ++cys[nets.at(n).cy];
                }
                int halfway = int(members.size()) / 2;
                mx = std::min(std::max(part_median(cxs, halfway, (lox + hix) / 2), lox + min_span - 1), hix - min_span);
                my = std::min(std::max(part_median(cys, halfway, (loy + hiy) / 2), loy + min_span - 1), hiy - min_span);
            }
            T.nodes[ni].mx = mx;
            T.nodes[ni].my = my;
            std::vector<int> sub[4];
            for (int n : members) {
                int xs = nets.at(n).cx > mx, ys = nets.at(n).cy > my;
                sub[ys * 2 + xs].push_back(n);
            }
            members.clear();
            members.shrink_to_fit();
            for (int c = 0; c < 4; c++) {
                int xs = c & 1, ys = c >> 1;
                PartNode ch;
                ch.reg = BoundingBox(xs ? mx + 1 : reg.x0, ys ? my + 1 : reg.y0, xs ? reg.x1 : mx, ys ? reg.y1 : my);
                ch.depth = T.nodes[ni].depth + 1;
                T.nodes[ni].child[c] = int(T.nodes.size());
                T.nodes.push_back(ch);
            }
            for (int c = 0; c < 4; c++)
                split(T.nodes[ni].child[c], sub[c]);
        };
        std::vector<int> all;
        for (int i = 0; i < int(nets.size()); i++)
            if (nets.at(i).cx != -1)
                all.push_back(i);
        split(0, all);
        // Bins in canonical order: leaves (depth-first), then per depth from the deepest internal level up to the
        // root: all y-halves, all x-halves, all own bins.  For one level this is the historical order
        // q0..q3, v0, v1, h0, h1, serial.
        auto add_bin = [&](int ni, int kind, BoundingBox reg) {
            PartBin b;
            b.node = ni;
            b.kind = kind;
            b.reg = reg;
            T.bins.push_back(b);
            return int(T.bins.size()) - 1;
        };
        std::vector<int> dfs;
        std::function<void(int)> walk = [&](int ni) {
            dfs.push_back(ni);
            if (!T.nodes[ni].leaf())
                for (int c = 0; c < 4; c++)
                    walk(T.nodes[ni].child[c]);
        };
        walk(0);
        int maxdepth = 0;
        for (int ni : dfs)
            if (T.nodes[ni].leaf()) {
                T.nodes[ni].bin_own = add_bin(ni, 0, T.nodes[ni].reg);
                ++T.leaves;
            } else
                maxdepth = std::max(maxdepth, T.nodes[ni].depth);
        for (int d = maxdepth; d >= 0; d--) {
            for (int ni : dfs) {
                PartNode &n = T.nodes[ni];
                if (n.leaf() || n.depth != d)
                    continue;
                n.bin_yh[0] = add_bin(ni, 1, BoundingBox(n.reg.x0, n.reg.y0, n.reg.x1, n.my));
                n.bin_yh[1] = add_bin(ni, 1, BoundingBox(n.reg.x0, n.my + 1, n.reg.x1, n.reg.y1));
            }
            for (int ni : dfs) {
                PartNode &n = T.nodes[ni];
                if (n.leaf() || n.depth != d)
                    continue;
                n.bin_xh[0] = add_bin(ni, 2, BoundingBox(n.reg.x0, n.reg.y0, n.mx, n.reg.y1));
                n.bin_xh[1] = add_bin(ni, 2, BoundingBox(n.mx + 1, n.reg.y0, n.reg.x1, n.reg.y1));
            }
            for (int ni : dfs) {
                PartNode &n = T.nodes[ni];
                if (n.leaf() || n.depth != d)
                    continue;
                n.bin_own = add_bin(ni, 3, n.reg);
            }
        }
        T.root_bin = T.nodes[0].bin_own;
        // Dependencies
        auto dep = [&](int before, int after) {
            T.bins[before].waiters.push_back(after);
            ++T.bins[after].ndeps;
        };
        for (auto &n : T.nodes) {
            if (n.leaf())
                continue;
            for (int c = 0; c < 4; c++)
                for (int s = 0; s < 2; s++)
                    if (!relaxed || (c >> 1) == s)
                        dep(T.nodes[n.child[c]].bin_own, n.bin_yh[s]);
            for (int a = 0; a < 2; a++)
                for (int b = 0; b < 2; b++)
                    dep(n.bin_yh[a], n.bin_xh[b]);
            for (int s = 0; s < 2; s++)
                dep(n.bin_xh[s], n.bin_own);
        }
    }

    void partition_nets()
    {
        // Span of all notional wire locations: a thread box that contains it rejects no wire (set_thread_box).
        for (size_t k = 0; k < flat_wires.size(); k++) {
            const auto &wd = flat_wires[k];
            if (k == 0)
                wire_loc_span = BoundingBox(wd.x, wd.y, wd.x, wd.y);
            wire_loc_span.x0 = std::min<int>(wire_loc_span.x0, wd.x);
            wire_loc_span.y0 = std::min<int>(wire_loc_span.y0, wd.y);
            wire_loc_span.x1 = std::max<int>(wire_loc_span.x1, wd.x);
            wire_loc_span.y1 = std::max<int>(wire_loc_span.y1, wd.y);
        }
        // Create a histogram of positions in X and Y positions
        std::map<int, int> cxs, cys;
        for (auto &n : nets) {
            if (n.cx != -1)
                ++cxs[n.cx];
            if (n.cy != -1)
                ++cys[n.cy];
        }
        // The root split (historical: the median over all nets)
        int halfway = int(nets.size()) / 2;
        mid_x = part_median(cxs, halfway, 0);
        mid_y = part_median(cys, halfway, 0);
        if (ctx->verbose) {
            log_info("    x splitpoint: %d\n", mid_x);
            log_info("    y splitpoint: %d\n", mid_y);
        }
        part_build(part_tree_legacy, 1, /*relaxed=*/false);
        // part_tree is only used by the non-legacy schemes (routing+levels 1 always runs part_tree_legacy), whose
        // key box contains everything a net reads or writes, so the relaxed DAG is safe for it.
        part_build(part_tree, cfg.partition_levels, /*relaxed=*/true);
        part_wide.assign(nets.size(), PART_WHY_NONE);
        part_clipped.assign(nets.size(), 0);
        if (cfg.partition_box != Router2Cfg::PART_BOX_ROUTING || cfg.partition_levels != 1 || ctx->verbose)
            log_info("    router2 partition: box=%s levels=%d (%d leaf cells, %d bins), threads=%d, promoteAfter=%d, "
                 "detour=%.2f, patience=%d\n",
                 cfg.partition_box == Router2Cfg::PART_BOX_PINS ? "pins" : "routing", cfg.partition_levels,
                 part_tree.leaves, int(part_tree.bins.size()), cfg.partition_threads, cfg.partition_promote_after,
                 cfg.partition_detour, cfg.partition_patience);
        if (ctx->verbose)
            part_log_tree(part_tree);
    }

    // Compact tree summary (verbose): per depth the internal nodes' splits, then the leaf cells' sizes and nets.
    void part_log_tree(const PartTree &T)
    {
        const int gx = ctx->getGridDimX(), gy = ctx->getGridDimY();
        auto w = [&](const BoundingBox &r) { return std::min(r.x1, gx - 1) - std::max(r.x0, 0) + 1; };
        auto h = [&](const BoundingBox &r) { return std::min(r.y1, gy - 1) - std::max(r.y0, 0) + 1; };
        int maxd = 0;
        for (auto &n : T.nodes)
            maxd = std::max(maxd, n.depth);
        for (int d = 0; d <= maxd; d++) {
            std::string inner, leaves;
            int nleaf = 0, lnets_min = std::numeric_limits<int>::max(), lnets_max = 0;
            for (auto &n : T.nodes) {
                if (n.depth != d)
                    continue;
                if (!n.leaf()) {
                    inner += stringf(" [%dx%d@%d,%d n=%d split %d,%d]", w(n.reg), h(n.reg), std::max(n.reg.x0, 0),
                                     std::max(n.reg.y0, 0), n.nnets, n.mx, n.my);
                } else {
                    ++nleaf;
                    lnets_min = std::min(lnets_min, n.nnets);
                    lnets_max = std::max(lnets_max, n.nnets);
                    if (nleaf <= 16)
                        leaves += stringf(" %dx%d:%d", w(n.reg), h(n.reg), n.nnets);
                }
            }
            if (!inner.empty())
                log_info("        depth %d nodes:%s\n", d, inner.c_str());
            if (nleaf > 0)
                log_info("        depth %d leaves (%d, nets %d..%d, WxH:nets):%s%s\n", d, nleaf, lnets_min, lnets_max,
                         leaves.c_str(), nleaf > 16 ? " ..." : "");
        }
        log_info("        DAG: %s deps, %d bins\n", T.relaxed ? "relaxed" : "strict", int(T.bins.size()));
    }

    // Box of the notional locations of a net's source, sinks and currently bound wires; false if it has none.
    bool part_occupied_box(int n, BoundingBox &b)
    {
        auto &nd = nets.at(n);
        bool any = false;
        auto add = [&](WireId w) {
            if (w == WireId())
                return;
            auto &wd = wire_data(w);
            if (!any) {
                b = BoundingBox(wd.x, wd.y, wd.x, wd.y);
                any = true;
            } else {
                b.x0 = std::min<int>(b.x0, wd.x);
                b.y0 = std::min<int>(b.y0, wd.y);
                b.x1 = std::max<int>(b.x1, wd.x);
                b.y1 = std::max<int>(b.y1, wd.y);
            }
        };
        add(nd.src_wire);
        for (auto &usr : nd.arcs)
            for (auto &ad : usr)
                add(ad.sink_wire);
        for (auto &w : nd.wires)
            add(w.first);
        return any;
    }

    static bool part_box_valid(const BoundingBox &b) { return b.x0 <= b.x1 && b.y0 <= b.y1; }
    static bool part_box_inside(const BoundingBox &in, const BoundingBox &out)
    {
        return in.x0 >= out.x0 && in.x1 <= out.x1 && in.y0 >= out.y0 && in.y1 <= out.y1;
    }

    // Bin of a key box: the historical predicates (legacy) or containment in the bin's region.
    int part_assign(const PartTree &T, const BoundingBox &k, bool legacy) const
    {
        int ni = 0;
        while (true) {
            const PartNode &n = T.nodes[ni];
            if (n.leaf())
                return n.bin_own;
            int xs, ys;
            if (legacy) {
                xs = (k.x0 < n.mx && k.x1 < n.mx) ? 0 : (k.x0 >= n.mx && k.x1 >= n.mx) ? 1 : -1;
                ys = (k.y0 < n.my && k.y1 < n.my) ? 0 : (k.y0 >= n.my && k.y1 >= n.my) ? 1 : -1;
            } else {
                xs = k.x1 <= n.mx ? 0 : k.x0 >= n.mx + 1 ? 1 : -1;
                ys = k.y1 <= n.my ? 0 : k.y0 >= n.my + 1 ? 1 : -1;
            }
            if (xs >= 0 && ys >= 0) {
                ni = n.child[ys * 2 + xs];
                continue;
            }
            if (ys >= 0)
                return n.bin_yh[ys];
            if (xs >= 0)
                return n.bin_xh[xs];
            return n.bin_own;
        }
    }

    // S1: promote a net to its routing box for the rest of the run.
    void part_promote(int n, uint8_t why)
    {
        if (part_wide.at(n) != PART_WHY_NONE)
            return;
        part_wide.at(n) = why;
        ++part_ctr.promoted[why];
    }

    // Persistent worker contexts (queues keep their storage between iterations).
    std::vector<std::unique_ptr<ThreadContext>> part_workers;

    // ---- router2/specBatch: deterministic batched speculative routing ----
    // A bin's nets (the serial root bin; with router2/specMt also each thread bin, inside its region) are routed
    // in batches of up to specBatch nets.  A batch is (1) ripped up in order, (2) searched concurrently, every
    // search against the same frozen congestion state: a search binds its route into its own net's tree only and
    // logs the binds, (3) committed in order: the logged wires that entered the tree get their curr_cong
    // increment.  A net is not committed but rolled back and moved to the next batch if an earlier commit of the
    // batch bound one of its wires or one of its kept arcs is no longer legal; a net whose search failed is
    // rolled back and routed normally in its commit slot.  Membership, order and per-net seeds depend only on the
    // bin's queue and the routing state, never on the thread count, so results are deterministic and independent
    // of --threads.  The difference from the serial order: a batch's nets do not see each other's new routes
    // (they do see each other's rip-ups).  0 or 1 = off (historical loops, bit-identical).
    struct SpecCounters
    {
        int64_t batches = 0, nets = 0, committed = 0, conflicts = 0, kept_broken = 0, failed = 0, serial = 0,
                carried = 0;
        double search_wall = 0, commit_wall = 0, search_busy = 0, serial_wall = 0;
        void add(const SpecCounters &o)
        {
            batches += o.batches, nets += o.nets, committed += o.committed, conflicts += o.conflicts;
            kept_broken += o.kept_broken, failed += o.failed, serial += o.serial, carried += o.carried;
            search_wall += o.search_wall, commit_wall += o.commit_wall, search_busy += o.search_busy;
            serial_wall += o.serial_wall;
        }
    };
    SpecCounters spec_ctr[2]; // [0] thread bins, [1] root bin; per do_route
    std::mutex spec_mtx;      // spec_ctr[0], spec_pool
    // Idle extra worker contexts, each with a private VisitState.  At most --threads - 1 are ever made (memory:
    // one VisitState is 24 B per wire); a batch uses as many as are free, which changes only its speed.
    std::vector<std::unique_ptr<ThreadContext>> spec_pool;
    std::vector<std::unique_ptr<VisitState>> spec_vis;
    int spec_pool_made = 0;

    // How many arcs route_net would re-route (read-only); fills it.arcs (in route_net's order) and it.kept.
    // -1: a net that never goes into a batch (undriven, constant, routed without a box, or an arch with resource
    // groups, whose bind state is not per net).
    int spec_prepare(ThreadContext &bt, NetInfo *net, SpecItem &it, bool is_mt)
    {
        it = SpecItem();
        it.net = net;
#ifdef ARCH_ECP5
        if (net->is_global)
            return -1;
#endif
        if (net->driver.cell == nullptr || is_dedi_const_net(net) || !flat_resources.empty())
            return -1;
        auto &nd = nets.at(net->udata);
        if (nd.bb_useless)
            return -1;
        bool failed_slack = false;
        for (auto usr : net->users.enumerate())
            failed_slack |= arc_failed_slack(net, usr.index);
        for (auto usr : net->users.enumerate()) {
            auto &ad = nd.arcs.at(usr.index.idx());
            for (size_t j = 0; j < ad.size(); j++) {
                const bool keep = arc_is_locked_to_source(net, usr.index, j) ||
                                  (!failed_slack && check_arc_routing(net, usr.index, j, is_mt ? &bt : nullptr));
                if (keep)
                    it.kept.emplace_back(usr.index, j);
                else
                    it.arcs.emplace_back(usr.index, j);
            }
        }
        if (it.arcs.size() > 1) { // route_net's order: most critical first (stable)
            std::vector<std::pair<float, std::pair<store_index<PortRef>, size_t>>> c;
            for (auto &a : it.arcs)
                c.emplace_back(get_arc_crit(net, a.first), a);
            std::stable_sort(c.begin(), c.end(), [](const auto &a, const auto &b) { return a.first > b.first; });
            for (size_t k = 0; k < c.size(); k++)
                it.arcs[k] = c[k].second;
        }
        return int(it.arcs.size());
    }

    // Undo a search's binds to its net's tree (newest first) and mark its arcs unrouted again.
    void spec_rollback(SpecItem &it)
    {
        auto &nd = nets.at(it.net->udata);
        for (auto b = it.binds.rbegin(); b != it.binds.rend(); ++b) {
            WireId w = flat_wires.at(b->wire).w;
            if (b->fresh)
                nd.wires.erase(w);
            else
                --nd.wires.at(w).second;
        }
        it.binds.clear();
        for (auto &a : it.arcs)
            nd.arcs.at(a.first.idx()).at(a.second).routed = false;
    }

    // Phase 2 for one item, on worker context t (any worker: the result does not depend on which).
    void spec_search(ThreadContext &t, SpecItem &it, uint64_t seed, bool is_mt)
    {
        NetInfo *net = it.net;
        auto t0 = std::chrono::steady_clock::now();
        t.processed_sinks.clear();
        t.wire_by_loc.clear();
        t.in_wire_by_loc.clear();
        t.spec_fresh.clear();
        for (auto &k : it.kept)
            update_wire_by_loc(t, net, k.first, k.second, is_mt);
        t.rng.rngseed(seed ^ ((uint64_t(net->udata) + 1) * 0x9E3779B97F4A7C15ULL));
        it.binds.clear();
        it.ok = true;
        t.spec_record = &it.binds;
        try {
            for (auto &a : it.arcs)
                if (route_arc(t, net, a.first, a.second, is_mt, true) != ARC_SUCCESS) {
                    it.ok = false;
                    break;
                }
        } catch (...) {
            // e.g. log_error for a missing wire: the normal route in the commit slot reports it properly
            reset_wires(t);
            it.ok = false;
        }
        t.spec_record = nullptr;
        t.spec_fresh.clear();
        if (!it.ok)
            spec_rollback(it);
        it.us = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - t0).count();
    }

    // One batch: rip up, search, commit.  Nets to retry in the next batch are appended to carry.
    void spec_run_batch(ThreadContext &bt, std::vector<SpecItem> &items, bool is_mt, SpecCounters &ctr,
                        const std::function<void(NetInfo *)> &on_fail, std::vector<NetInfo *> &carry)
    {
        if (items.empty())
            return;
        const size_t carry0 = carry.size();
        ctr.batches++;
        ctr.nets += int64_t(items.size());
        const uint64_t seed = bt.rng.rng64();
        // (1) rip up, in order
        for (auto &it : items)
            for (auto &a : it.arcs)
                ripup_arc(it.net, a.first, a.second, is_mt ? &bt : nullptr);
        // (2) search concurrently against the frozen state.  Worker 0 is the bin's own context (PerWireData's
        // visit fields; nothing else searches its region meanwhile), the others come from spec_pool.
        auto t0 = std::chrono::steady_clock::now();
        std::vector<ThreadContext *> W{&bt};
        std::vector<std::unique_ptr<ThreadContext>> extra;
        const int want = std::min<int>(cfg.partition_threads, int(items.size())) - 1;
        if (want > 0) { // --threads 1: the bin's own context searches every item, no pool involved
            std::lock_guard<std::mutex> lk(spec_mtx);
            while (int(extra.size()) < want) {
                if (spec_pool.empty()) {
                    if (spec_pool_made >= cfg.partition_threads - 1)
                        break;
                    spec_pool_made++;
                    spec_pool.emplace_back(std::make_unique<ThreadContext>());
                    spec_vis.emplace_back(std::make_unique<VisitState>());
                    spec_vis.back()->init(flat_wires.size(), track_expanded);
                    spec_pool.back()->vs = spec_vis.back().get();
                }
                extra.push_back(std::move(spec_pool.back()));
                spec_pool.pop_back();
            }
        }
        for (auto &e : extra) {
            set_thread_box(*e, bt.bb);
            W.push_back(e.get());
        }
        const DeterministicRNG saved_rng = bt.rng;
        std::atomic<int> next{0};
        auto work = [&](int w) {
            for (int k; (k = next.fetch_add(1)) < int(items.size());)
                spec_search(*W.at(w), items.at(k), seed, is_mt);
        };
        if (W.size() == 1) {
            work(0);
        } else {
            std::vector<std::thread> thr;
            for (int w = 1; w < int(W.size()); w++)
                thr.emplace_back(work, w);
            work(0);
            for (auto &th : thr)
                th.join();
        }
        bt.rng = saved_rng;
        if (!extra.empty()) {
            std::lock_guard<std::mutex> lk(spec_mtx);
            for (auto &e : extra)
                spec_pool.push_back(std::move(e));
        }
        auto t1 = std::chrono::steady_clock::now();
        ctr.search_wall += std::chrono::duration<double>(t1 - t0).count();
        for (auto &it : items)
            ctr.search_busy += it.us * 1e-6;
        // (3) commit in order
        pool<int> committed;
        for (auto &it : items) {
            auto &nd = nets.at(it.net->udata);
            if (!it.ok) {
                ctr.failed++;
                if (!route_net(bt, it.net, is_mt))
                    on_fail(it.net);
                for (auto &w : nd.wires)
                    committed.insert(wire_to_idx.at(w.first));
                continue;
            }
            bool conflict = false, broken = false;
            for (auto &b : it.binds)
                if (committed.count(b.wire)) {
                    conflict = true;
                    break;
                }
            // Apply the net's curr_cong increments before checking its kept arcs: a kept arc can share wires
            // with a re-routed arc of the same net (e.g. the same physical sink), whose rip-up took them out of
            // the tree and whose new route put them back as fresh binds; route_net checks such an arc against
            // its own new route too.  Undone if the net is not committed.
            auto apply = [&](int d) {
                for (auto &b : it.binds)
                    if (b.fresh) {
                        auto &wd = flat_wires[b.wire];
                        // a thread bin's searches stay inside its region (route_arc's region test), so do its commits
                        NPNR_ASSERT(!is_mt || thread_test_wire(bt, wd));
                        wd.curr_cong += d;
                    }
            };
            if (!conflict) {
                apply(+1);
                for (auto &k : it.kept)
                    if (!arc_is_locked_to_source(it.net, k.first, k.second) &&
                        !check_arc_routing(it.net, k.first, k.second, is_mt ? &bt : nullptr)) {
                        broken = true;
                        break;
                    }
                if (broken)
                    apply(-1);
            }
            if (conflict || broken) {
                ctr.conflicts += conflict;
                ctr.kept_broken += broken;
                spec_rollback(it);
                if (committed.empty()) {
                    // Nothing committed before it in this batch, so carrying it could repeat forever: route it
                    // normally in its slot instead
                    ctr.serial++;
                    if (!route_net(bt, it.net, is_mt))
                        on_fail(it.net);
                    for (auto &w : nd.wires)
                        committed.insert(wire_to_idx.at(w.first));
                    continue;
                }
                ctr.carried++;
                carry.push_back(it.net);
                continue;
            }
            for (auto &b : it.binds)
                committed.insert(b.wire);
            ctr.committed++;
        }
        ctr.commit_wall += std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count();
        // Progress: a net is carried only after something was committed or routed before it in this batch
        NPNR_ASSERT(int64_t(items.size()) > int64_t(carry.size() - carry0));
        items.clear();
    }

    // A bin's net loop with router2/specBatch > 1.  Nets that cannot go into a batch are routed first, in queue
    // order (interleaving them would cut a batch at each one: batches then average ~3 nets); then the others, in
    // queue order, in batches of specBatch, carried-over nets first.  on_fail: a net route_net reports as failed
    // (thread bins).
    void spec_route_list(ThreadContext &bt, const std::vector<NetInfo *> &list, bool is_mt,
                         const std::function<void(NetInfo *)> &on_fail)
    {
        SpecCounters ctr;
        std::vector<NetInfo *> batchable, carry, members;
        std::vector<SpecItem> items;
        SpecItem it;
        dict<int, int> carries; // net udata -> times carried; after 2 the net is routed on its own
        auto serial = [&](NetInfo *net) {
            ctr.serial++;
            auto s0 = std::chrono::steady_clock::now();
            if (!route_net(bt, net, is_mt))
                on_fail(net);
            ctr.serial_wall += std::chrono::duration<double>(std::chrono::steady_clock::now() - s0).count();
        };
        for (auto *net : list) {
            if (spec_prepare(bt, net, it, is_mt) >= 1)
                batchable.push_back(net);
            else
                serial(net);
        }
        size_t pos = 0;
        while (pos < batchable.size() || !carry.empty()) {
            members.swap(carry);
            carry.clear();
            while (int(members.size()) < cfg.spec_batch && pos < batchable.size())
                members.push_back(batchable[pos++]);
            // Decide again: the state has moved on since the first pass
            for (auto *net : members) {
                if (carries.count(net->udata) && carries.at(net->udata) >= 2)
                    serial(net);
                else if (spec_prepare(bt, net, it, is_mt) >= 1)
                    items.push_back(std::move(it));
                else
                    serial(net);
            }
            members.clear();
            spec_run_batch(bt, items, is_mt, ctr, on_fail, carry);
            for (auto *net : carry)
                ++carries[net->udata];
        }
        std::lock_guard<std::mutex> lk(spec_mtx);
        spec_ctr[is_mt ? 0 : 1].add(ctr);
    }

    void spec_log()
    {
        for (int r = 0; r < 2; r++) {
            const auto &c = spec_ctr[r];
            if (c.nets == 0 && c.serial == 0)
                continue;
            log_info("    spec[%s]: batch=%d batches=%lld nets=%lld committed=%lld conflicts=%lld kept_broken=%lld "
                     "carried=%lld failed=%lld serial=%lld | search wall %.2fs busy %.2fs (%.2fx) commit %.2fs "
                     "serial %.2fs\n",
                     r ? "root" : "bins", cfg.spec_batch, (long long)c.batches, (long long)c.nets,
                     (long long)c.committed, (long long)c.conflicts, (long long)c.kept_broken, (long long)c.carried,
                     (long long)c.failed, (long long)c.serial, c.search_wall, c.search_busy,
                     c.search_wall > 0 ? c.search_busy / c.search_wall : 0.0, c.commit_wall, c.serial_wall);
        }
    }

    void do_route()
    {
        // Don't multithread if fewer than 200 nets (heuristic)
        if (route_queue.size() < 200) {
            ThreadContext st;
            st.rng.rngseed(ctx->rng64());
            set_thread_box(st, BoundingBox(0, 0, std::numeric_limits<int>::max(), std::numeric_limits<int>::max()));
            for (size_t j = 0; j < route_queue.size(); j++) {
                part_clipped.at(route_queue[j]) = 0;
                route_net(st, nets_by_udata[route_queue[j]], false);
            }
            return;
        }
        spec_ctr[0] = spec_ctr[1] = SpecCounters();
        const bool legacy = part_legacy_now();
        const PartTree &T = legacy ? part_tree_legacy : part_tree;
        const int NB = int(T.bins.size());
        struct BinRun
        {
            DeterministicRNG rng;
            std::vector<NetInfo *> nets, failed;
            int64_t work = 0;
            double wall = 0;
            // shared-state decrements this bin deferred (wires outside its region; see unbind_pip_internal)
            std::vector<int> oob_wires;
            std::vector<std::pair<GroupId, int>> oob_values;
            bool oob_applied = false;
        };
        std::vector<BinRun> runs(NB);
        for (auto &r : runs)
            r.rng.rngseed(ctx->rng64());
        part_ctr.ran = true;
        part_ctr.queued = int(route_queue.size());
        for (auto n : route_queue) {
            auto &nd = nets.at(n);
            auto ni = nets_by_udata.at(n);
            part_clipped.at(n) = 0;
            int bin;
            if (legacy) {
                bin = part_assign(T, nd.bb, true);
            } else {
                const bool wide = part_wide.at(n) != PART_WHY_NONE || cfg.partition_box == Router2Cfg::PART_BOX_ROUTING;
                BoundingBox key;
                bool to_root = ni->driver.cell == nullptr || nd.bb_useless || is_dedi_const_net(ni);
                if (wide) {
                    key = nd.bb;
                } else {
                    key = nd.pin_bb;
                    key.x0 = std::max(key.x0 - cfg.partition_margin, 0);
                    key.y0 = std::max(key.y0 - cfg.partition_margin, 0);
                    key.x1 = std::min(key.x1 + cfg.partition_margin, ctx->getGridDimX());
                    key.y1 = std::min(key.y1 + cfg.partition_margin, ctx->getGridDimY());
                }
                to_root |= !part_box_valid(key);
                BoundingBox occ;
                if (!to_root && part_occupied_box(n, occ)) {
                    key.x0 = std::min(key.x0, occ.x0);
                    key.y0 = std::min(key.y0, occ.y0);
                    key.x1 = std::max(key.x1, occ.x1);
                    key.y1 = std::max(key.y1, occ.y1);
                }
                bin = to_root ? T.root_bin : part_assign(T, key, false);
                // Containment is the whole safety argument: anything whose key does not fit its bin's region
                // (e.g. a wire with a notional location outside the grid) routes in the serial bin instead.
                if (bin != T.root_bin && !part_box_inside(key, T.bins[bin].reg)) {
                    bin = T.root_bin;
                    ++part_ctr.uncontained;
                }
                if (bin != T.root_bin && !wide) {
                    const bool cut = !part_box_inside(nd.bb, T.bins[bin].reg);
                    part_clipped.at(n) = cut ? 2 : 1;
                    ++part_ctr.clipped;
                    part_ctr.cut += cut;
                }
                if (wide && cfg.partition_box == Router2Cfg::PART_BOX_PINS)
                    ++part_ctr.wide_queued;
            }
            runs[bin].nets.push_back(ni);
            if (bin == T.root_bin)
                ++part_ctr.root;
            else
                ++part_ctr.by_kind[T.bins[bin].kind];
            // Work estimate for scheduling only (no effect on results): arcs times box size.
            runs[bin].work += int64_t(ni->users.entries() + 1) * (nd.hpwl + 8);
        }
        if (ctx->verbose)
            log_info("%d/%d nets not multi-threadable\n", int(runs[T.root_bin].nets.size()), int(route_queue.size()));

        // ---- the thread bins: a DAG run by a pool of workers, largest ready bin first ----
        int nworkers = std::max(1, std::min(cfg.partition_threads, NB - 1));
#ifdef NPNR_DISABLE_THREADS
        nworkers = 1;
        const bool bin_is_mt = false; // as the historical single-threaded build
#else
        const bool bin_is_mt = true;
#endif
        while (int(part_workers.size()) < nworkers)
            part_workers.emplace_back(new ThreadContext());
        part_ctr.workers = nworkers;
        std::vector<int> ndeps(NB);
        for (int b = 0; b < NB; b++)
            ndeps[b] = T.bins[b].ndeps;
        // Scheduling priority (affects only the order in which ready bins start, never the result): the bin's
        // estimated work plus the heaviest chain of bins that wait for it ("bottom level"), so the DAG's critical
        // path starts first.  Waiters always come later in canonical order, so one backward pass suffices.
        std::vector<int64_t> prio(NB, 0);
        for (int b = NB - 1; b >= 0; b--) {
            if (b == T.root_bin)
                continue;
            int64_t down = 0;
            for (int w : T.bins[b].waiters) {
                NPNR_ASSERT(w > b);
                if (w != T.root_bin)
                    down = std::max(down, prio[w]);
            }
            prio[b] = runs[b].work + down;
        }
        auto ready_less = [&](int a, int b) { return prio[a] != prio[b] ? prio[a] < prio[b] : a > b; };
        std::vector<int> ready; // heap, highest priority on top
        for (int b = 0; b < NB; b++)
            if (b != T.root_bin && ndeps[b] == 0)
                ready.push_back(b);
        std::make_heap(ready.begin(), ready.end(), ready_less);
        int remaining = NB - 1;
        std::mutex mtx;
        std::condition_variable cv;
        auto run_bin = [&](ThreadContext &t, int b) {
            auto t0 = std::chrono::steady_clock::now();
            set_thread_box(t, T.bins[b].reg);
            t.rng = runs[b].rng;
            if (cfg.spec_batch > 1 && cfg.spec_mt)
                spec_route_list(t, runs[b].nets, bin_is_mt, [&](NetInfo *n) { runs[b].failed.push_back(n); });
            else
                for (auto n : runs[b].nets)
                    if (!route_net(t, n, bin_is_mt))
                        runs[b].failed.push_back(n);
            runs[b].rng = t.rng;
            std::swap(runs[b].oob_wires, t.oob_unbind_wires);
            std::swap(runs[b].oob_values, t.oob_unbind_values);
            t.oob_unbind_wires.clear();
            t.oob_unbind_values.clear();
            runs[b].wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        };
        // Deferred decrements (see unbind_pip_internal) are applied in canonical bin order at a point that does not
        // depend on scheduling.  Legacy: when a bin becomes ready, every finished predecessor's list is applied
        // first.  The legacy DAG has full stage barriers, so this is exactly "after each phase's join" as in the
        // historical code, with no other bin running.  Other configurations bin nets so that nothing is ever
        // deferred (checked below); whatever is deferred anyway is applied after the whole DAG, before the serial
        // bin.
        std::vector<std::vector<int>> preds(NB);
        for (int b = 0; b < NB; b++)
            for (int w : T.bins[b].waiters)
                preds[w].push_back(b);
        for (auto &pv : preds)
            std::sort(pv.begin(), pv.end());
        auto apply_oob = [&](int b) {
            auto &r = runs[b];
            if (r.oob_applied)
                return;
            r.oob_applied = true;
            for (int w : r.oob_wires)
                --flat_wires.at(w).curr_cong;
            for (auto &rv : r.oob_values)
                unbind_resource_value(resource_data(rv.first), rv.second);
            part_ctr.oob_deferred += int(r.oob_wires.size() + r.oob_values.size());
        };
        auto worker = [&](ThreadContext &t) {
            std::unique_lock<std::mutex> lk(mtx);
            while (true) {
                cv.wait(lk, [&] { return !ready.empty() || remaining == 0; });
                if (ready.empty())
                    return; // remaining == 0
                std::pop_heap(ready.begin(), ready.end(), ready_less);
                int b = ready.back();
                ready.pop_back();
                lk.unlock();
                run_bin(t, b);
                lk.lock();
                for (int w : T.bins[b].waiters)
                    if (--ndeps[w] == 0 && w != T.root_bin) {
                        if (legacy)
                            for (int p : preds[w])
                                apply_oob(p);
                        ready.push_back(w);
                        std::push_heap(ready.begin(), ready.end(), ready_less);
                    }
                --remaining;
                cv.notify_all();
            }
        };
        auto mt_t0 = std::chrono::steady_clock::now();
        if (nworkers == 1) {
            worker(*part_workers[0]);
        } else {
            std::vector<std::thread> threads;
            for (int i = 0; i < nworkers; i++)
                threads.emplace_back([&, i]() { worker(*part_workers[i]); });
            for (auto &th : threads)
                th.join();
        }
        NPNR_ASSERT(remaining == 0);
        {
            int before = part_ctr.oob_deferred;
            for (int b = 0; b < NB; b++)
                if (b != T.root_bin)
                    apply_oob(b);
            if (!legacy && part_ctr.oob_deferred > before)
                log_warning("router2 partition: %d shared-state updates were deferred outside a bin's region; the "
                            "binning should prevent this\n",
                            part_ctr.oob_deferred - before);
        }
        part_ctr.mt_wall += std::chrono::duration<double>(std::chrono::steady_clock::now() - mt_t0).count();
        for (int b = 0; b < NB; b++)
            if (b != T.root_bin) {
                part_ctr.mt_busy += runs[b].wall;
                part_ctr.bin_wall_max = std::max(part_ctr.bin_wall_max, runs[b].wall);
            }

        // ---- singlethreaded part of routing: nets that cross partitions or don't fit within a region ----
        ThreadContext st;
        st.rng = runs[T.root_bin].rng;
        set_thread_box(st, BoundingBox(0, 0, std::numeric_limits<int>::max(), std::numeric_limits<int>::max()));
        auto ph_t0 = std::chrono::steady_clock::now();
        if (cfg.spec_batch > 1) {
            spec_route_list(st, runs[T.root_bin].nets, false, [](NetInfo *) {});
            spec_log();
        } else
            for (auto st_net : runs[T.root_bin].nets)
                route_net(st, st_net, false);
        part_ctr.root_wall += std::chrono::duration<double>(std::chrono::steady_clock::now() - ph_t0).count();
        // Failed nets, in canonical bin order, then promoted (S1)
        ph_t0 = std::chrono::steady_clock::now();
        for (int b = 0; b < NB; b++)
            for (auto fail : runs[b].failed) {
                ++part_ctr.mt_failed;
                route_net(st, fail, false);
                part_promote(fail->udata, PART_WHY_MTFAIL);
            }
        part_ctr.retry_wall += std::chrono::duration<double>(std::chrono::steady_clock::now() - ph_t0).count();
    }

    // After update_congestion(): S1 promotions from overuse and box growth, S3 end-game, and the counter line.
    void part_after_congestion(int iter)
    {
        const bool ran_legacy = part_legacy_now(); // the scheme this iteration ran under, before S3 below
        if (!part_legacy_now()) {
            for (int n : failed_nets) {
                auto &nd = nets.at(n);
                if (part_wide.at(n) == PART_WHY_NONE && nd.fail_count > 0)
                    ++part_ctr.s1_fc[std::min(nd.fail_count, 3) - 1];
                if (cfg.partition_promote_after > 0 && nd.fail_count >= cfg.partition_promote_after)
                    part_promote(n, PART_WHY_OVERUSE);
            }
            for (size_t n = 0; n < nets.size(); n++)
                if (nets.at(n).bb_expansions > 0)
                    part_promote(int(n), PART_WHY_BBEXP);
        }
        // S2: a detour promotion only helps if the net is routed again; requeue it, but never on an iteration that
        // is otherwise legal (that would re-route after bind_and_check_all()).  Bounded: a promoted net is never
        // pin-binned again, so it can be requeued for a detour at most once.
        if (cfg.partition_detour_requeue && (overused_wires > 0 || overused_resources > 0))
            for (int n : part_detour_new)
                part_ctr.requeued += failed_nets.insert(n).second;
        part_detour_new.clear();
        if (!part_legacy_now() && cfg.partition_patience > 0) {
            if (overused_wires < part_best_overused) {
                part_best_overused = overused_wires;
                part_stall = 0;
            } else if (++part_stall >= cfg.partition_patience) {
                part_endgame = true;
                log_info("    router2 partition: overuse has not improved for %d iterations (best %d overused "
                         "wires); end-game: historical partitioning from iteration %d on\n",
                         part_stall, part_best_overused, iter + 1);
            }
        }
        if (!part_legacy_now() && cfg.partition_end_iter > 0 && iter + 1 >= cfg.partition_end_iter) {
            part_endgame = true;
            log_info("    router2 partition: partitionEndIter=%d reached; end-game: historical partitioning from "
                     "iteration %d on\n",
                     cfg.partition_end_iter, iter + 1);
        }
        auto &c = part_ctr;
        // The counter line: for the partitioned schemes, or with --verbose
        if (c.ran && (!ran_legacy || part_endgame || ctx->verbose)) {
            int wide_total = 0;
            for (auto w : part_wide)
                wide_total += (w != PART_WHY_NONE);
            log_info("    partition: iter=%d %s queued=%d leaf=%d yhalf=%d xhalf=%d node=%d root=%d clipped=%d "
                     "wide_queued=%d mtfail=%d uncontained=%d | promoted total=%d new: overuse=%d "
                     "mtfail=%d bbexp=%d detour=%d | s1 K=%d overused-unpromoted fc1=%d fc2=%d fc3+=%d (would "
                     "promote K1=%d K2=%d K3=%d) | oob deferred=%d | mt %.2fs (busy %.2fs, %.2fx "
                     "on %d, max bin %.2fs) root %.2fs retry %.2fs | cut=%d requeued=%d\n",
                     iter, ran_legacy ? "legacy" : "on", c.queued, c.by_kind[0], c.by_kind[1], c.by_kind[2],
                     c.by_kind[3], c.root, c.clipped, c.wide_queued, c.mt_failed, c.uncontained, wide_total,
                     c.promoted[PART_WHY_OVERUSE], c.promoted[PART_WHY_MTFAIL], c.promoted[PART_WHY_BBEXP],
                     c.promoted[PART_WHY_DETOUR], cfg.partition_promote_after, c.s1_fc[0], c.s1_fc[1], c.s1_fc[2],
                     c.s1_fc[0] + c.s1_fc[1] + c.s1_fc[2], c.s1_fc[1] + c.s1_fc[2], c.s1_fc[2],
                     c.oob_deferred, c.mt_wall, c.mt_busy,
                     c.mt_wall > 0 ? c.mt_busy / c.mt_wall : 0.0, c.workers, c.bin_wall_max, c.root_wall,
                     c.retry_wall, c.cut, c.requeued);
        }
        c = PartCounters();
    }

    // S2, from update_route_delays(): a net routed clipped to a thread region whose arc delay is far above the
    // estimate goes back to its routing box.
    void part_check_detour(int net, store_index<PortRef> usr_idx, delay_t arc_delay)
    {
        if (cfg.partition_detour <= 0 || part_clipped.at(net) != 2 || part_wide.at(net) != PART_WHY_NONE)
            return;
        auto &nd = nets.at(net);
        auto &ad = nd.arcs.at(usr_idx.idx());
        if (ad.empty() || nd.src_wire == WireId())
            return;
        delay_t est = ctx->estimateDelay(nd.src_wire, ad.front().sink_wire);
        if (float(arc_delay) >
            cfg.partition_detour * float(est) + float(ctx->getDelayFromNS(cfg.partition_detour_min_ns))) {
            part_promote(net, PART_WHY_DETOUR);
            part_detour_new.push_back(net);
        }
    }

    delay_t get_route_delay(int net, store_index<PortRef> usr_idx, int phys_idx)
    {
        auto &nd = nets.at(net);
        if (nets_by_udata.at(net)->constant_value != IdString())
            return 0;
        auto &ad = nd.arcs.at(usr_idx.idx()).at(phys_idx);
        WireId cursor = ad.sink_wire;
        if (cursor == WireId() || nd.src_wire == WireId())
            return 0;
        delay_t delay = 0;
        while (true) {
            delay += ctx->getWireDelay(cursor).maxDelay();
            if (!nd.wires.count(cursor))
                break;
            auto &bound = nd.wires.at(cursor);
            if (bound.first == PipId())
                break;
            delay += ctx->getPipDelay(bound.first).maxDelay();
            cursor = ctx->getPipSrcWire(bound.first);
        }
        NPNR_ASSERT(cursor == nd.src_wire);
        return delay;
    }

    void update_route_delays()
    {
        for (int net : route_queue) {
            NetInfo *ni = nets_by_udata.at(net);
#ifdef ARCH_ECP5
            if (ni->is_global)
                continue;
#endif
            auto &nd = nets.at(net);
            for (auto usr : ni->users.enumerate()) {
                delay_t arc_delay = 0;
                for (int j = 0; j < int(nd.arcs.at(usr.index.idx()).size()); j++)
                    arc_delay = std::max(arc_delay, get_route_delay(net, usr.index, j));
                tmg.set_route_delay(CellPortKey(usr.value), DelayPair(arc_delay));
                part_check_detour(net, usr.index, arc_delay);
            }
        }
    }

    // ---- congestion smoothing ---------------------------------------------
    //
    // A post-legality pass.  See docs/routing-smoothing-pass.md for the
    // measurement that motivates it: on a VexRiscv-SMP SoC nextpnr spends
    // 1.97x Vivado's interconnect over 1.10x the tiles, so each tile carries
    // more rather than the design spreading wider, and that design misses
    // its clock by 25%.

    dict<int64_t, int> tile_occ;
    bool smoothing_active = false;
    int smooth_target = 0;

    static int64_t tile_key(int x, int y) { return int64_t(x) * 100000 + int64_t(y); }

    void build_tile_occupancy()
    {
        tile_occ.clear();
        for (auto &n : nets_by_udata) {
            if (n == nullptr)
                continue;
            auto &nd = nets.at(n->udata);
            for (auto &w : nd.wires) {
                PipId pip = w.second.first;
                if (pip == PipId())
                    continue;
                Loc pl = ctx->getPipLocation(pip);
                ++tile_occ[tile_key(pl.x, pl.y)];
            }
        }
    }

    // mean / percentile / max of tile occupancy, and the total pip count --
    // the same numbers the design document compares against Vivado, so the
    // pass can be judged by the metric that motivated it.
    std::tuple<float, int, int, int64_t> occupancy_stats(float pct)
    {
        std::vector<int> v;
        v.reserve(tile_occ.size());
        int64_t total = 0;
        for (auto &kv : tile_occ) {
            v.push_back(kv.second);
            total += kv.second;
        }
        if (v.empty())
            return {0.0f, 0, 0, 0};
        std::sort(v.begin(), v.end());
        size_t idx = std::min(v.size() - 1, size_t(pct * v.size()));
        return {float(total) / float(v.size()), v.at(idx), v.back(), total};
    }

    // A net's routing as the router's own structures hold it.  This is
    // everything a trial re-route can disturb, PROVIDED the Arch-level binding
    // has been released first -- see unbind_arch_routing().
    struct NetRouteSnapshot
    {
        dict<WireId, std::pair<PipId, int>> wires;
        std::vector<std::vector<std::pair<bool, bool>>> arcs; // routed, pre_routed
    };

    NetRouteSnapshot snapshot_net(NetInfo *net)
    {
        auto &nd = nets.at(net->udata);
        NetRouteSnapshot s;
        s.wires = nd.wires;
        s.arcs.resize(nd.arcs.size());
        for (size_t u = 0; u < nd.arcs.size(); u++) {
            s.arcs.at(u).reserve(nd.arcs.at(u).size());
            for (auto &ad : nd.arcs.at(u))
                s.arcs.at(u).emplace_back(ad.routed, ad.pre_routed);
        }
        return s;
    }

    void restore_net(NetInfo *net, const NetRouteSnapshot &s)
    {
        auto &nd = nets.at(net->udata);
        // Unwind whatever is bound now.  Ripping the arcs walks each route tree
        // back to the source; draining any residue afterwards keeps the
        // per-wire congestion and the per-resource counts falling together,
        // which is what unbind_pip_internal() exists to do.
        for (auto usr : net->users.enumerate())
            for (size_t j = 0; j < nd.arcs.at(usr.index.idx()).size(); j++)
                ripup_arc(net, usr.index, j);
        while (!nd.wires.empty()) {
            WireId w = nd.wires.begin()->first;
            unbind_pip_internal(nd, store_index<PortRef>(), w);
        }
        // Re-bind exactly the pips that were there, each as many times as it
        // had arcs sharing it, so curr_cong and the resource counts come back
        // to the values the snapshot was taken at.
        for (auto &w : s.wires)
            for (int k = 0; k < w.second.second; k++)
                bind_pip_internal(nd, store_index<PortRef>(), wire_to_idx.at(w.first), w.second.first);
        for (size_t u = 0; u < nd.arcs.size(); u++)
            for (size_t j = 0; j < nd.arcs.at(u).size(); j++) {
                nd.arcs.at(u).at(j).routed = s.arcs.at(u).at(j).first;
                nd.arcs.at(u).at(j).pre_routed = s.arcs.at(u).at(j).second;
            }
    }

    // How many of this net's pips sit in a tile above the round's target.
    // Measured against tile_occ as built at the start of the round, so a before
    // and an after reading of the same net are on the same yardstick.
    int net_hot_pips(const PerNetData &nd)
    {
        int hot = 0;
        for (auto &w : nd.wires) {
            PipId pip = w.second.first;
            if (pip == PipId())
                continue;
            Loc pl = ctx->getPipLocation(pip);
            auto it = tile_occ.find(tile_key(pl.x, pl.y));
            bool pip_tile_is_hot = it != tile_occ.end() && it->second > smooth_target;
            if (pip_tile_is_hot)
                ++hot;
        }
        return hot;
    }

    // Is this net driven by a clock buffer or clock generator?  Such nets
    // reach their sinks over dedicated global routing that route_net() cannot
    // rebuild, so smoothing must leave them alone.
    bool driven_by_clock_resource(const NetInfo *n) const
    {
        bool driver_is_placed = n->driver.cell != nullptr && n->driver.cell->bel != BelId();
        if (!driver_is_placed)
            return false;
        std::string bt = ctx->getBelType(n->driver.cell->bel).str(ctx);
        for (const char *clock_bel : {"BUFG", "BUFH", "BUFR", "BUFIO", "MMCM", "PLL"})
            if (bt.find(clock_bel) != std::string::npos)
                return true;
        return false;
    }

    dict<int, NetRouteSnapshot> snapshot_all()
    {
        dict<int, NetRouteSnapshot> s;
        for (auto net : nets_by_udata)
            if (net != nullptr)
                s[net->udata] = snapshot_net(net);
        return s;
    }

    void restore_all(const dict<int, NetRouteSnapshot> &s)
    {
        for (auto &kv : s)
            restore_net(nets_by_udata.at(kv.first), kv.second);
    }

    // Release the Arch-level binding.  bind_and_check_all() runs inside the main
    // loop, on the first iteration that comes out legal, so by the time this
    // pass gets to look at anything every wire in the design is bound to its
    // net in the Arch.  The search itself does not care -- it works off
    // PerWireData, which was fixed at setup -- but the re-bind at the end does:
    // bind_and_check_all() rips up and re-binds one net at a time, so a net
    // whose route moved can collide with a net not yet reached.  Clearing the
    // lot first removes that ordering hazard.
    int unbind_arch_routing()
    {
        int released = 0;
        std::vector<WireId> net_wires;
        for (auto net : nets_by_udata) {
            if (net == nullptr)
                continue;
#ifdef ARCH_ECP5
            if (net->is_global)
                continue;
#endif
            net_wires.clear();
            for (auto &w : net->wires)
                if (w.second.strength <= STRENGTH_STRONG)
                    net_wires.push_back(w.first);
            for (auto w : net_wires)
                ctx->unbindWire(w);
            released += int(net_wires.size());
        }
        return released;
    }

    void smooth_congestion(ThreadContext &st)
    {
        if (cfg.smooth_iters <= 0)
            return;
        build_tile_occupancy();
        auto [mean0, p0, max0, total0] = occupancy_stats(cfg.smooth_percentile);
        log_info("Smoothing congestion: %d tiles, mean %.1f, p%.0f %d, max %d, %d pips\n",
                 int(tile_occ.size()), mean0, cfg.smooth_percentile * 100, p0, max0, int(total0));

        // One transaction over the whole pass, on top of the per-net one: if
        // the Arch will not take the smoothed result, the routing that got here
        // goes back untouched.
        auto all_snap = snapshot_all();
        int arch_fail_before = arch_fail;
        // The ThreadContext handed to this pass comes from operator(), which
        // never set its bb -- BoundingBox default-constructs to (-1,-1,-1,-1),
        // and thread_test_wire() then rejects every wire in the fabric, so the
        // search cannot expand at all and only arcs whose two ends already meet
        // can route.  Open it to the whole device, as the single-threaded main
        // loop does for its own context.
        set_thread_box(st, BoundingBox(0, 0, std::numeric_limits<int>::max(), std::numeric_limits<int>::max()));
        log_info("    released %d arch-bound wires for the duration of the pass\n", unbind_arch_routing());

        int stagnant = 0;
        for (int round = 1; round <= cfg.smooth_iters; round++) {
            build_tile_occupancy();
            auto [mean, p95, mx, total] = occupancy_stats(cfg.smooth_percentile);
            (void)mean; (void)mx; (void)total;
            smooth_target = p95;
            if (smooth_target <= 0)
                break;

            // Nets with pips in a hot tile, least critical first: slack is the
            // budget this pass spends, so spend it where there is some.
            dict<int, int> hot_pips; // net udata -> pips in hot tiles
            for (auto &n : nets_by_udata) {
                if (n == nullptr)
                    continue;
                auto &nd = nets.at(n->udata);
                // Never touch a clock.  It reaches its sinks over dedicated
                // global resources that a general re-route cannot reconstruct,
                // so ripping up 'clk' and asking route_net for it back fails
                // outright --
                //   ERROR: Failed to route arc 0.0 of net 'clk', from
                //   BUFGCTRL_X0Y5.O to SLICE_X0Y0.CLKINV_OUT
                // The snapshot below would put it back, but the attempt is
                // certain to fail and costs a full search to find that out.
                // NetInfo::is_global exists only on some arches (not this one)
                // and criticality does not flag clocks either, so the test is
                // the driver's bel type.  That is the whole of it: fanout is
                // NOT a proxy for this -- see smoothMaxFanout.
                bool fanout_too_high = int(n->users.entries()) > cfg.smooth_max_fanout;
                if (fanout_too_high)
                    continue;
                // Driven by a clock buffer?  Then it reaches its sinks over
                // dedicated global routing.  Fanout does not identify these --
                // the johnson example's clock has 25 sinks and still cannot be
                // rebuilt by route_net() -- so test the driver directly.
                bool is_clock_net = driven_by_clock_resource(n);
                if (is_clock_net)
                    continue;
                bool too_critical_to_move = nd.max_crit >= cfg.smooth_max_crit;
                if (too_critical_to_move)
                    continue;
                // Trivial local nets are not worth a search.  A net held in
                // a handful of pips is an intra-slice hop -- a flip-flop
                // output back into a LUT input in the same slice -- which
                // occupies no interconnect, so there is no density to move:
                //   Failed to route arc 0.0 of net 'core.prbs[19]',
                //   from SLICE_X1Y0.A5FF_Q to SLICE_X1Y0.A4
                bool too_small_to_move = int(nd.wires.size()) < cfg.smooth_min_wires;
                if (too_small_to_move)
                    continue;
                int hot = net_hot_pips(nd);
                if (hot > 0)
                    hot_pips[n->udata] = hot;
            }
            if (hot_pips.empty())
                break;

            // Why the peak does not move.  The mean comes down and the max
            // sits still, so say who owns the busiest tile and which filter
            // put each of its nets out of reach.
            if (round == 1) {
                int64_t peak_key = 0;
                int peak = 0;
                for (auto &kv : tile_occ)
                    if (kv.second > peak) {
                        peak = kv.second;
                        peak_key = kv.first;
                    }
                int n_clock = 0, n_fanout = 0, n_crit = 0, n_small = 0, n_eligible = 0, n_pips = 0;
                for (auto &n : nets_by_udata) {
                    if (n == nullptr)
                        continue;
                    auto &nd2 = nets.at(n->udata);
                    int here = 0;
                    for (auto &w : nd2.wires) {
                        if (w.second.first == PipId())
                            continue;
                        Loc pl = ctx->getPipLocation(w.second.first);
                        if (tile_key(pl.x, pl.y) == peak_key)
                            ++here;
                    }
                    if (here == 0)
                        continue;
                    n_pips += here;
                    bool clockish = driven_by_clock_resource(n);
                    bool fanout_too_high = int(n->users.entries()) > cfg.smooth_max_fanout;
                    bool too_critical_to_move = nd2.max_crit >= cfg.smooth_max_crit;
                    bool too_small_to_move = int(nd2.wires.size()) < cfg.smooth_min_wires;
                    if (clockish)
                        n_clock += here;
                    else if (fanout_too_high)
                        n_fanout += here;
                    else if (too_critical_to_move)
                        n_crit += here;
                    else if (too_small_to_move)
                        n_small += here;
                    else
                        n_eligible += here;
                }
                log_info("    busiest tile X%dY%d holds %d pips: %d eligible, %d clock-driven, %d high-fanout, "
                         "%d critical, %d too-small\n",
                         int(peak_key / 100000), int(peak_key % 100000), n_pips, n_eligible, n_clock, n_fanout,
                         n_crit, n_small);
            }

            std::vector<std::pair<int, int>> victims; // (hot pips, udata)
            for (auto &kv : hot_pips)
                victims.emplace_back(kv.second, kv.first);
            std::sort(victims.begin(), victims.end(), std::greater<std::pair<int, int>>());
            // Bounded work per round.
            size_t cap = std::min<size_t>(
                    victims.size(), std::max<size_t>(64, size_t(victims.size() * cfg.smooth_cap_frac)));

            // Each net below is a trial: ripped up, re-routed against the
            // density cost, and kept only if it comes back no worse.  A net the
            // search cannot rebuild reports that with log_error(), which prints
            // an ERROR line before it throws, so say in advance what those
            // lines mean -- they are moves this pass declined and undid, not
            // failures of the run.
            log_info("    round %d: trying %d nets; any ERROR below is a declined move, and is undone\n", round,
                     int(cap));
            smoothing_active = true;
            int rerouted = 0, rejected = 0, unroutable = 0;
            for (size_t i = 0; i < cap; i++) {
                NetInfo *net = nets_by_udata.at(victims.at(i).second);
                if (net == nullptr)
                    continue;
                auto &nd = nets.at(net->udata);
                int hot_before = net_hot_pips(nd);
                // Take the snapshot before touching anything.  A re-route that
                // fails, or that comes back no better, is then a move this pass
                // declines rather than damage it has to live with.
                NetRouteSnapshot snap = snapshot_net(net);
                // Force the rip-up.  route_net() keeps any arc that is already
                // legally routed, so without this it would look at a legal net
                // and do nothing -- the density cost would never be consulted.
                for (auto usr : net->users.enumerate()) {
                    auto &ad = nd.arcs.at(usr.index.idx());
                    for (size_t j = 0; j < ad.size(); j++) {
                        // An arc the placer pre-bound is allowed to break the
                        // normal availability rules (see bind_and_check), and
                        // ripup_arc() drops that privilege on the way out -- as
                        // its own comment says, the routing may then no longer
                        // be the same as before.  Leave those alone.
                        if (ad.at(j).pre_routed)
                            continue;
                        WireId sink = ad.at(j).sink_wire;
                        bool arc_has_no_endpoints = nd.src_wire == WireId() || sink == WireId();
                        if (arc_has_no_endpoints)
                            continue;
                        // Leave arcs that stay inside one tile alone: a
                        // flip-flop output back into a LUT input in the same
                        // slice occupies no interconnect, so there is nothing
                        // for smoothing to move, and the general search cannot
                        // rebuild that hop once it is ripped.  ad.bb does not
                        // identify them -- getRouteBoundingBox() adds a search
                        // margin, so even X79Y221 to X79Y221 comes back as a
                        // box with area -- but PerWireData carries the tile
                        // each wire is in, which answers it exactly.
                        const auto &swd = wire_data(nd.src_wire);
                        const auto &dwd = wire_data(sink);
                        bool arc_stays_in_one_tile = swd.x == dwd.x && swd.y == dwd.y;
                        if (arc_stays_in_one_tile)
                            continue;
                        ripup_arc(net, usr.index, j);
                    }
                }

                bool ok;
                try {
                    ok = route_net(st, net, false);
                } catch (log_execution_error_exception &) {
                    // An arc the search cannot rebuild is reported with
                    // log_error(), which throws rather than returning.  Nothing
                    // else hangs off that throw -- log_error_atexit is never
                    // installed -- so the ERROR line it printed is the only
                    // trace, and the move is simply refused.  The search's
                    // visit marks are cleared before st is used again.
                    reset_wires(st);
                    ok = false;
                }
                if (!ok) {
                    restore_net(net, snap);
                    ++unroutable;
                    continue;
                }
                bool reroute_made_hot_tiles_worse = net_hot_pips(nd) > hot_before;
                if (reroute_made_hot_tiles_worse) {
                    restore_net(net, snap);
                    ++rejected;
                    continue;
                }
                ++rerouted;
            }
            smoothing_active = false;

            // Legality is not negotiable after the fact: if the re-routes left
            // any overuse, fall back to the ordinary cost and route it out.
            update_congestion();
            int recover = 0;
            while (overused_wires > 0 && recover++ < 8) {
                route_queue.clear();
                for (auto &n : nets_by_udata)
                    if (n != nullptr)
                        route_queue.push_back(n->udata);
                for (auto n : route_queue)
                    route_net(st, nets_by_udata.at(n), false);
                update_congestion();
            }

            build_tile_occupancy();
            auto [m2, p2, x2, t2] = occupancy_stats(cfg.smooth_percentile);
            log_info("    round %d: kept %d nets (%d rejected, %d unroutable), mean %.1f, p%.0f %d, max %d, "
                     "%d pips%s\n",
                     round, rerouted, rejected, unroutable, m2, cfg.smooth_percentile * 100, p2, x2, int(t2),
                     overused_wires ? " (OVERUSE REMAINS)" : "");
            bool percentile_did_not_improve = p2 >= p95;
            if (percentile_did_not_improve) {
                if (++stagnant > cfg.smooth_stagnant)
                    break; // no longer improving
            } else {
                stagnant = 0;
            }
        }
        smooth_target = 0;

        // Put the Arch-level binding back.  bind_and_check() rips up any arc it
        // cannot bind and records the net as failed, so a refusal here leaves
        // the routing incomplete with no loop left to repair it -- revert the
        // whole pass instead.
        failed_nets.clear();
        bool arch_refused_binding = !bind_and_check_all() || !failed_nets.empty();
        if (arch_refused_binding) {
            log_info("    smoothing: the arch would not bind the smoothed result, reverting\n");
            restore_all(all_snap);
            failed_nets.clear();
            arch_fail = arch_fail_before;
            unbind_arch_routing();
            if (!bind_and_check_all())
                log_error("Internal error: the pre-smoothing routing no longer binds.\n");
        }
    }

    void operator()()
    {
        log_info("Running router2...\n");
        log_info("Setting up routing resources...\n");
        auto rstart = std::chrono::high_resolution_clock::now();
        setup_resources();
        setup_nets();
        setup_wires();
        find_all_reserved_wires();
        partition_nets();
        curr_cong_weight = cfg.init_curr_cong_weight;
        hist_cong_weight = cfg.hist_cong_weight;
        ThreadContext st;
        int iter = 1;

        std::unique_lock<Context> lock{*ctx};

        for (size_t i = 0; i < nets_by_udata.size(); i++)
            route_queue.push_back(i);

        timing_driven = ctx->setting<bool>("timing_driven");
        if (ctx->settings.count(ctx->id("router/tmg_ripup")))
            timing_driven_ripup = timing_driven && ctx->setting<bool>("router/tmg_ripup");
        else
            timing_driven_ripup = false;
        log_info("Running main router loop...\n");
        if (timing_driven)
            tmg.run(true);
        do {
            ctx->sorted_shuffle(route_queue);

            if (timing_driven && int(route_queue.size()) >= 30) {
                for (auto n : route_queue) {
                    NetInfo *ni = nets_by_udata.at(n);
                    auto &net = nets.at(n);
                    net.max_crit = 0;
                    net.worst_slack = std::numeric_limits<delay_t>::max();
                    for (auto &usr : ni->users) {
                        CellPortKey key(usr);
                        net.max_crit = std::max(net.max_crit, tmg.get_criticality(key));
                        // A sink with no timing path (a clock pin, a constant, an output buffer) reports the
                        // largest delay_t as its slack, which the float round trip turns into the smallest:
                        // leave such sinks out of the net's worst slack.
                        const float slack = tmg.get_setup_slack(key);
                        const bool has_timing_path = slack < 0.5f * float(std::numeric_limits<delay_t>::max());
                        if (has_timing_path)
                            net.worst_slack = std::min(net.worst_slack, delay_t(slack));
                    }
                    if (cfg.bb_budget)
                        apply_budget_bb(net);
                }
                if (cfg.slack_order) {
                    // Worst absolute slack first, rather than highest
                    // criticality.  Criticality is normalised within a clock
                    // domain, so in a design with several -- 100 MHz sys_clk,
                    // 125 MHz ethernet, 200 MHz idelay, 12 MHz SGMII -- a net
                    // at 0.9 in the slowest domain outranks one at 0.85 in the
                    // domain that is actually failing, and gets first pick of
                    // the routing resource it does not need.  Slack in
                    // picoseconds is comparable across domains; criticality is
                    // not.
                    //
                    // This ordering is only as good as the delay estimate
                    // behind it, and on the first iteration nothing is routed
                    // yet, so every number here comes from predictDelay().
                    // That is why this is worth doing now: see
                    // docs/measured-delay-matrix.md.
                    std::stable_sort(route_queue.begin(), route_queue.end(), [&](int na, int nb) {
                        return nets.at(na).worst_slack < nets.at(nb).worst_slack;
                    });
                } else {
                    std::stable_sort(route_queue.begin(), route_queue.end(),
                                     [&](int na, int nb) { return nets.at(na).max_crit > nets.at(nb).max_crit; });
                }
            }

            do_route();
            update_route_delays();
            route_queue.clear();
            update_congestion();
            part_after_congestion(iter);

            if (!cfg.heatmap.empty()) {
                {
                    std::string filename(cfg.heatmap + "_congestion_by_wiretype_" + std::to_string(iter) + ".csv");
                    auto cong_map = open_ofstream_and_log_error(filename, "congestion-by-wiretype heatmap");
                    write_congestion_by_wiretype_heatmap(cong_map);
                    close_ofstream_and_log_error(cong_map, filename, "congestion-by-wiretype heatmap");
                    log_info("        wrote congestion-by-wiretype heatmap to %s.\n", filename.c_str());
                }
                {
                    std::string filename(cfg.heatmap + "_utilisation_by_wiretype_" + std::to_string(iter) + ".csv");
                    auto cong_map = open_ofstream_and_log_error(filename, "utilisation-by-wiretype heatmap");
                    write_utilisation_by_wiretype_heatmap(cong_map);
                    close_ofstream_and_log_error(cong_map, filename, "utilisation-by-wiretype heatmap");
                    log_info("        wrote utilisation-by-wiretype heatmap to %s.\n", filename.c_str());
                }
                {
                    std::string filename(cfg.heatmap + "_congestion_by_coordinate_" + std::to_string(iter) + ".csv");
                    auto cong_map = open_ofstream_and_log_error(filename, "congestion-by-coordinate heatmap");
                    write_congestion_by_coordinate_heatmap(cong_map);
                    close_ofstream_and_log_error(cong_map, filename, "congestion-by-coordinate heatmap");
                    log_info("        wrote congestion-by-coordinate heatmap to %s.\n", filename.c_str());
                }
                {
                    std::string filename(cfg.heatmap + "_congestion_by_net_" + std::to_string(iter) + ".csv");
                    auto cong_map = open_ofstream_and_log_error(filename, "congestion-by-net heatmap");
                    write_congestion_by_net_heatmap(cong_map);
                    close_ofstream_and_log_error(cong_map, filename, "congestion-by-net heatmap");
                    log_info("        wrote congestion-by-net heatmap to %s.\n", filename.c_str());
                }
            }
            int tmgfail = 0;
            if (timing_driven)
                tmg.run(false);
            if (timing_driven_ripup && iter < 1500) {
                for (size_t i = 0; i < nets_by_udata.size(); i++) {
                    NetInfo *ni = nets_by_udata.at(i);
                    for (auto usr : ni->users.enumerate()) {
                        if (arc_failed_slack(ni, usr.index)) {
                            failed_nets.insert(i);
                            ++tmgfail;
                        }
                    }
                }
            }
            if (overused_wires == 0 && overused_resources == 0 && tmgfail == 0) {
                // Try and actually bind nextpnr Arch API wires
                bind_and_check_all();
            }
            for (auto cn : failed_nets)
                route_queue.push_back(cn);
            std::string resource_str = total_resource_use == 0
                                               ? ""
                                               : stringf("resources=%d overused=%d overuse=%d ", total_resource_use,
                                                         overused_resources, total_resource_overuse);
            if (timing_driven_ripup)
                log_info("    iter=%d wires=%d overused=%d overuse=%d %stmgfail=%d "
                         "archfail=%s\n",
                         iter, total_wire_use, overused_wires, total_wire_overuse, resource_str.c_str(), tmgfail,
                         (overused_wires > 0 || tmgfail > 0) ? "NA" : std::to_string(arch_fail).c_str());
            else
                log_info("    iter=%d wires=%d overused=%d overuse=%d %sarchfail=%s\n", iter, total_wire_use,
                         overused_wires, total_wire_overuse, resource_str.c_str(),
                         (overused_wires > 0 || tmgfail > 0) ? "NA" : std::to_string(arch_fail).c_str());
            ++iter;
            if (curr_cong_weight < 1e9)
                curr_cong_weight += cfg.curr_cong_mult;
        } while (!failed_nets.empty());

        // Routing is legal here.  Only now is it meaningful to redistribute:
        // before this point the router is still negotiating overuse, and
        // pulling nets out of dense tiles would fight it.
        smooth_congestion(st);

        if (cfg.perf_profile) {
            std::vector<std::pair<int, IdString>> nets_by_runtime;
            for (auto &n : nets_by_udata) {
                nets_by_runtime.emplace_back(nets.at(n->udata).total_route_us, n->name);
            }
            std::sort(nets_by_runtime.begin(), nets_by_runtime.end(), std::greater<std::pair<int, IdString>>());
            log_info("1000 slowest nets by runtime:\n");
            for (int i = 0; i < std::min(int(nets_by_runtime.size()), 1000); i++) {
                log("        %80s %6d %.1fms\n", nets_by_runtime.at(i).second.c_str(ctx),
                    int(ctx->nets.at(nets_by_runtime.at(i).second)->users.entries()),
                    nets_by_runtime.at(i).first / 1000.0);
            }
        }

        // Check what we did was actually legal
        ctx->check();
        ctx->checkRoutedDesign();

        auto rend = std::chrono::high_resolution_clock::now();

        log_info("Checksum: 0x%08x\n", ctx->checksum());
        log_info("Router2 time %.02fs\n", std::chrono::duration<float>(rend - rstart).count());

#ifdef ARCH_HIMBAECHEL
        // The final report must include the drive_res * load_cap term of pip delays
        ctx->set_fast_pip_delays(false);
#endif
        timing_analysis(ctx, true /* slack_histogram */, true /* print_fmax */, true /* print_path */,
                        true /* warn_on_failure */, true /* update_results */);

        lock.unlock();
    }
};
} // namespace

void router2(Context *ctx, const Router2Cfg &cfg)
{
    Router2 rt(ctx, cfg);
    rt.ctx = ctx;
    rt();
}

Router2Cfg::Router2Cfg(Context *ctx)
{
    backwards_max_iter = ctx->setting<int>("router2/bwdMaxIter", 20);
    global_backwards_max_iter = ctx->setting<int>("router2/glbBwdMaxIter", 200);
    bb_margin_x = ctx->setting<int>("router2/bbMargin/x", 3);
    bb_margin_y = ctx->setting<int>("router2/bbMargin/y", 3);
    // Cap on how many times a congested net's bounding box may grow, and with
    // it a reset of the box once the net routes clean.  0 keeps the unbounded
    // behaviour.  See the expansion in update_congestion().
    bb_expand_max = ctx->setting<int>("router2/bbExpandMax", 0);
    // Size boxes from criticality rather than growing them on congestion.  The
    // loosest margin (a fully-slack net) defaults to 60 tiles: room to detour
    // right around a congested region without the whole-device search cost that
    // sizing every slack net's box at the fabric edge would incur.
    bb_budget = ctx->setting<bool>("router2/bbBudget", false);
    bb_budget_max = ctx->setting<int>("router2/bbBudgetMax", 60);
    ipin_cost_adder = ctx->setting<float>("router2/ipinCostAdder", 0.0f);
    bias_cost_factor = ctx->setting<float>("router2/biasCostFactor", 0.25f);
    if (ctx->settings.count(ctx->id("router2/alt-weights"))) {
        init_curr_cong_weight = ctx->setting<float>("router2/initCurrCongWeight", 5.0f);
        hist_cong_weight = ctx->setting<float>("router2/histCongWeight", 0.5f);
        curr_cong_mult = ctx->setting<float>("router2/currCongWeightMult", 0.0f);
        estimate_weight = ctx->setting<float>("router2/estimateWeight", 1.0f);
    } else {
        init_curr_cong_weight = ctx->setting<float>("router2/initCurrCongWeight", 0.5f);
        hist_cong_weight = ctx->setting<float>("router2/histCongWeight", 1.0f);
        curr_cong_mult = ctx->setting<float>("router2/currCongWeightMult", 2.0f);
        estimate_weight = ctx->setting<float>("router2/estimateWeight", 1.25f);
    }
    {
        // Order the route queue by worst absolute slack instead of by
        // criticality.  See the comment at the sort site.
        slack_order = ctx->setting<bool>("router2/slackOrder", false);
    }
    {
        std::string ss = "expand"; // the default: bit-identical to off
        if (ctx->settings.count(ctx->id("router2/staleSkip")))
            ss = ctx->settings.at(ctx->id("router2/staleSkip")).as_string();
        if (ss == "off")
            stale_skip = STALE_SKIP_OFF;
        else if (ss == "expand")
            stale_skip = STALE_SKIP_EXPAND;
        else if (ss == "pop")
            stale_skip = STALE_SKIP_POP;
        else
            log_error("router2/staleSkip: '%s' is not off, expand or pop\n", ss.c_str());
    }
    spec_batch = ctx->setting<int>("router2/specBatch", 0);
    spec_mt = ctx->setting<bool>("router2/specMt", false);
    // Smoothing is opt-in: --router2-smooth-iters N, or router2/smoothIters.
    smooth_iters = ctx->setting<int>("router2/smoothIters", 0);
    smooth_weight = ctx->setting<float>("router2/smoothWeight", 1.0f);
    // Which tiles count as hot.  0.95 targets the tail rather than the mean:
    // peak occupancy is what lengthens the paths that set fmax.
    smooth_percentile = ctx->setting<float>("router2/smoothPercentile", 0.95f);
    // Nets at or above this criticality are left alone.  They are already
    // where the timing-driven router put them, and moving them is how a
    // smoothing pass makes timing worse.
    smooth_max_crit = ctx->setting<float>("router2/smoothMaxCrit", 0.8f);
    // Fanout cap, off by default.  It used to be 32, on the theory that a
    // high-fanout net is a clock or a reset on dedicated resources.  That is
    // wrong for this flow: the only global buffer meaningfully supported is
    // CLKG, which is on dedicated routing and so does not appear in the tile
    // occupancy at all, and the driver-bel test below catches it directly.
    // Everything else with a large fanout is an ordinary signal on ordinary
    // interconnect -- and it is what the crowded tiles are made of.  On the
    // vc707 LiteX design the busiest tile holds 531 pips, of which a cap of 64
    // put 412 out of reach and left only 79 eligible; that is why the mean came
    // down and the peak never moved.  Uncapped, the same tile offers 491, and
    // the peak moves for the first time.
    smooth_max_fanout = ctx->setting<int>("router2/smoothMaxFanout", std::numeric_limits<int>::max());
    // How much of the candidate list to spend per round.  A quarter keeps a
    // round cheap; 1.0 takes every candidate, which is what "aggressive" means
    // here -- the selection, not the cost weight, is what bounds this pass.
    smooth_cap_frac = ctx->setting<float>("router2/smoothCapFrac", 0.25f);
    // Nets held in fewer wires than this are skipped as not worth a search.
    // The per-arc intra-tile test is what actually keeps unroutable hops out,
    // so this is a cost filter, not a safety one, and can go down to 2.
    smooth_min_wires = ctx->setting<int>("router2/smoothMinWires", 8);
    // How many rounds that fail to lower the percentile to tolerate before
    // giving up.  Redistribution can need a round that goes sideways before it
    // finds the one that helps.
    smooth_stagnant = ctx->setting<int>("router2/smoothStagnant", 0);
    {
        std::string pb = "routing";
        if (ctx->settings.count(ctx->id("router2/partitionBox")))
            pb = ctx->settings.at(ctx->id("router2/partitionBox")).as_string();
        if (pb == "routing")
            partition_box = PART_BOX_ROUTING;
        else if (pb == "pins")
            partition_box = PART_BOX_PINS;
        else
            log_error("router2/partitionBox: '%s' is not routing or pins\n", pb.c_str());
        partition_levels = ctx->setting<int>("router2/partitionLevels", 1);
        if (partition_levels < 0 || partition_levels > 6)
            log_error("router2/partitionLevels: %d is not in 0..6\n", partition_levels);
        partition_margin = ctx->setting<int>("router2/partitionMargin", 3);
        partition_promote_after = ctx->setting<int>("router2/partitionPromoteAfter", 2);
        partition_detour = ctx->setting<float>("router2/partitionDetour", 1.5f);
        partition_detour_min_ns = ctx->setting<float>("router2/partitionDetourMinNs", 0.5f);
        partition_detour_requeue = ctx->setting<bool>("router2/partitionDetourRequeue", true);
        partition_patience = ctx->setting<int>("router2/partitionPatience", 3);
        partition_end_iter = ctx->setting<int>("router2/partitionEndIter", 0);
        int hw = int(std::thread::hardware_concurrency());
        partition_threads = ctx->settings.count(ctx->id("threads")) ? ctx->setting<int>("threads") : std::max(1, hw);
        partition_threads = std::max(1, std::min(partition_threads, 256));
    }
    perf_profile = ctx->setting<bool>("router2/perfProfile", false);
    if (ctx->settings.count(ctx->id("router2/heatmap")))
        heatmap = ctx->settings.at(ctx->id("router2/heatmap")).as_string();
    else
        heatmap = "";
}

NEXTPNR_NAMESPACE_END
