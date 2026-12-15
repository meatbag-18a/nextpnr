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
 */

#include "nextpnr.h"

NEXTPNR_NAMESPACE_BEGIN

inline float default_base_cost(Context *ctx, WireId wire, PipId pip, float crit_weight)
{
    (void)crit_weight; // unused
    return ctx->getDelayNS(ctx->getPipDelay(pip).maxDelay() + ctx->getWireDelay(wire).maxDelay() +
                           ctx->getDelayEpsilon());
}

struct Router2Cfg
{
    Router2Cfg(Context *ctx);

    // Maximum iterations for backwards routing attempt
    int backwards_max_iter;
    // Maximum iterations for backwards routing attempt for global nets
    int global_backwards_max_iter;
    // Padding added to bounding boxes to account for imperfect routing,
    // congestion, etc
    int bb_margin_x, bb_margin_y;
    // Cost factor added to input pin wires; effectively reduces the
    // benefit of sharing interconnect
    float ipin_cost_adder;
    // Cost factor for "bias" towards center location of net
    float bias_cost_factor;
    // Starting current and historical congestion cost factor
    float init_curr_cong_weight, hist_cong_weight;
    // Current congestion cost multiplier
    float curr_cong_mult;

    // Weight given to delay estimate in A*. Higher values
    // mean faster and more directed routing, at the risk
    // of choosing a less congestion/delay-optimal route
    float estimate_weight;

    // Congestion smoothing: a post-legality rip-up and re-route that makes
    // tile DENSITY a cost.  router2's own congestion cost is driven by
    // overuse -- nets illegally sharing a wire -- so once routing is legal
    // its gradient is flat, and a tile carrying four times its neighbours'
    // traffic is invisible to it.  Off by default; see
    // docs/routing-smoothing-pass.md.
    int smooth_iters = 0;
    float smooth_weight;
    float smooth_percentile;
    float smooth_max_crit;
    int smooth_max_fanout;
    float smooth_cap_frac;
    int smooth_min_wires;
    int smooth_stagnant;

    // Order the route queue by worst absolute slack rather than by criticality.
    bool slack_order;

    // Bound on bounding-box growth for congested nets; 0 = unbounded (the
    // historical behaviour).
    int bb_expand_max;

    // Size each net's box from timing criticality (tight for critical, loose
    // for slack) instead of growing it on congestion; bb_budget_max is the
    // loosest margin, given to a fully-slack net.
    bool bb_budget;
    int bb_budget_max;

    // Print additional performance profiling information
    bool perf_profile = false;

    // router2/staleSkip: what the search does with a popped queue entry whose wire was pushed again since, at a
    // lower delay (a wire can be queued several times, each later push at strictly lower delay).
    //   off:    walk its pips as always.
    //   expand: skip its pip walk when the wire's pips were already walked at an equal or lower delay in this
    //           search.  That walk would push nothing (every child is already recorded at a delay no higher than
    //           it would get), so routing is bit-identical to off.  The default.
    //   pop:    skip the pip walk of any entry whose wire has a strictly lower delay recorded; its children are
    //           queued by the fresher entry instead.  Prunes no wire, but changes the search order and so the
    //           results.
    enum StaleSkip
    {
        STALE_SKIP_OFF,
        STALE_SKIP_EXPAND,
        STALE_SKIP_POP,
    } stale_skip = STALE_SKIP_EXPAND;

    std::string heatmap;
    std::function<float(Context *ctx, WireId wire, PipId pip, float crit_weight)> get_base_cost = default_base_cost;

    // Spatial partitioning for parallel routing (see do_route()).
    //   router2/partitionBox=routing|pins: which box decides a net's bin.  routing = the net's routing box
    //     (historical); pins = its pins' box plus partitionMargin (the routing box still bounds the search).
    //   router2/partitionLevels=N: depth of the partition tree (0 = everything serial, 1 = the historical
    //     4/2/2 scheme).  The tree comes from placement only, never from the thread count.
    //   routing + 1 level reproduces the historical results bit for bit.
    enum PartitionBox
    {
        PART_BOX_ROUTING,
        PART_BOX_PINS,
    } partition_box = PART_BOX_ROUTING;
    int partition_levels = 1;
    int partition_margin = 3;
    // S1 (router2/partitionPromoteAfter=K): a net on an overused wire in K consecutive iterations is binned by its
    // routing box for the rest of the run; a net that failed in a thread or had its box grown is promoted at once.
    // K=2 (default) is the routability-first choice.  K=3 coincides with budget mode's first box growth (at
    // fail_count 3) and keeps more nets parallel, at the price of one more clipped iteration for a net that really
    // has to leave its cell.  K=1 promotes every queued net from iteration 2 on.  0: overuse never promotes.
    int partition_promote_after = 2;
    // S2: promote a net whose routing box was cut by its bin's region and whose routed arc delay exceeds
    // detour * estimateDelay + detourMinNs.  0 = off.  detourRequeue: also re-route it next iteration (with its
    // routing box), unless that iteration is otherwise legal.
    float partition_detour = 1.5f;
    float partition_detour_min_ns = 0.5f;
    bool partition_detour_requeue = true;
    // S3: once overuse has not improved for this many iterations, go back to the historical scheme.  0 = off.
    int partition_patience = 3;
    // S3 cap: from this iteration on, the historical scheme regardless of progress.  0 = off.
    int partition_end_iter = 0;
    // Worker threads for the partitioned phase: --threads, else the hardware's.  Does not affect results.
    int partition_threads = 1;
    // router2/specBatch=N: route the serial (root) bin in batches of up to N nets, searched concurrently against
    // a frozen state and committed in order (see spec_route_list in router2.cc).  Results depend on N, never on
    // the thread count.  0/1 = off (historical loop).  router2/specMt: batch inside the thread bins too.
    int spec_batch = 0;
    bool spec_mt = false;
};

void router2(Context *ctx, const Router2Cfg &cfg);

NEXTPNR_NAMESPACE_END
