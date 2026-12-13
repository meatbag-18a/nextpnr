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
 *  [[cite]] HeAP
 *  Analytical Placement for Heterogeneous FPGAs, Marcel Gort and Jason H. Anderson
 *  https://janders.eecg.utoronto.ca/pdfs/marcelfpl12.pdf
 *
 *  [[cite]] SimPL
 *  SimPL: An Effective Placement Algorithm, Myung-Chul Kim, Dong-Jin Lee and Igor L. Markov
 *  http://www.ece.umich.edu/cse/awards/pdfs/iccad10-simpl.pdf
 */

#ifndef PLACER_HEAP_H
#define PLACER_HEAP_H
#include "log.h"
#include "nextpnr.h"

#include <functional>

NEXTPNR_NAMESPACE_BEGIN

struct PlacerHeapCfg
{
    PlacerHeapCfg(Context *ctx);

    float alpha, beta;
    float criticalityExponent;
    float timingWeight;
    bool timing_driven;
    // Congestion-driven spreading (prototype, off by default): estimate routing
    // congestion (RUDY) from the current placement and shrink the spreader's
    // effective bel capacity in hot tiles, so cells spread out of congested
    // regions the router cannot otherwise route.  congestionWeight scales how
    // hard hot tiles are penalised.
    bool congestionSpread;
    int legaliseEffort; // rip-up budget: max(5000, legaliseEffort * cells) legalisations
    float congestionWeight;
    float solverTolerance;
    bool placeAllAtOnce;
    // --placer-heap-seed FILE: lines "cell\tx\ty", the solver's starting
    // positions (an external placer's result, in tile coordinates) instead
    // of random ones.  --placer-heap-legalise-only: no solving at all --
    // spread and legalise the seeded positions once, then refine.
    std::string seedFile;
    bool legaliseOnly = false;
    float netShareWeight;
    bool parallelRefine;
    bool chainRipup;
    int cell_placement_timeout;
    // The main loop ends after this many iterations in a row without a better legal placement (5 unless an arch
    // changes it).  The legal wirelength is noisy from one iteration to the next, so a short patience can end the
    // loop on a plateau that a few more iterations would have left.
    int patience = 5;

    int hpwl_scale_x, hpwl_scale_y;
    int spread_scale_x, spread_scale_y;

    // These cell types will be randomly locked to prevent singular matrices
    pool<IdString> ioBufTypes;
    // These cell types are part of the same unit (e.g. slices split into
    // components) so will always be spread together
    std::vector<pool<BelBucketId>> cellGroups;

    // this is an optional callback to prioritise certain cells/clusters for legalisation
    std::function<float(Context *, CellInfo *)> get_cell_legalisation_weight = [](Context *, CellInfo *) { return 1; };

    // Optional per-tile density target for the spreader, asked before every spreading pass: the share of a
    // bucket's bels in a tile that may be filled.  Without the callback, or for a value <= 0, a tile is over-full
    // only above its bel count and an over-full region grows until beta of its bels suffice -- which, where a
    // cell can block a second bel (an xc7 LUT position is a 6LUT and a 5LUT bel), is no density target at all.
    // With a value, a tile's capacity for that bucket is that share of its bels (rounded per tile with a fixed
    // dither, so the mean holds), both for finding over-full tiles and for growing their regions (beta is not
    // applied on top).
    std::function<float(Context *, BelBucketId)> get_spread_capacity;

    bool disableCtrlSet;

    /*
    Control set API
    HeAP legalisation can be sped up by directly searching for nearby tiles to place an FF with a compatible control
    set. Only one shared control set is currently supported, however, as a full validity check is always performed too,
    this doesn't need to encompass every possible incompatibility (this is only for performance/QoR not correctness)

    ff_bel_bucket is the bel bucket ID for the flipflop (or logic cell if combined with LUT) bel type

    ff_control_set_groups contains the Z-location of flipflops in a control set group.
    Each entry in this represents a SLICE, i.e. the set of flipflops that share the control set. In XC7 this would be
    the two SLICEs in a tile.

    get_cell_control_set should return a unique index for every control set possibility. i.e. if this function returns
    the same value the flipflops could be placed in the same group.
    */

    BelBucketId ff_bel_bucket = BelBucketId();
    std::vector<std::vector<int>> ff_control_set_groups;

    // ctrl_set_max_radius is specified as a schedule per iteration, in general this should decrease over time
    std::vector<int> ctrl_set_max_radius;

    // TODO: control sets might have a hierarchy, like ultrascale+ CE vs CLK/SR
    std::function<int32_t(Context *, const CellInfo *)> get_cell_control_set = [](Context *, const CellInfo *) {
        return -1;
    };
};

extern bool placer_heap(Context *ctx, PlacerHeapCfg cfg);
NEXTPNR_NAMESPACE_END
#endif
