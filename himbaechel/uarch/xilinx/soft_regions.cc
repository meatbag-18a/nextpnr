/*
 *  nextpnr -- Next Generation Place and Route
 *
 *  Soft placement regions: a floorplan hint, not a partition.
 *
 *  -o region=<prefix>:x0,y0,x1,y1 (repeatable) names a rectangle of the chipdb
 *  tile grid (inclusive, the X/Y of bel names) for the fabric cells (CLB,
 *  block RAM and DSP tiles) that belong to the hierarchy <prefix>.  They get
 *  nextpnr's Region constraint, which the analytic placer, its legaliser and
 *  the refinement honour.  Unlike -o pr-window nothing is exclusive: any other
 *  cell may be placed in the rectangle and any net may route through it.
 *
 *  -o region=<prefix>:none exempts a sub-hierarchy.  Where several prefixes
 *  match a name, the longest wins.
 *
 *  Which cells belong to a prefix.  After flattening and abc9 only a small
 *  part of the cells still has a hierarchical name (11 % in the design this
 *  was written for), and the src attribute of a LUT is a techmap path.  So,
 *  on the packed netlist:
 *    1. a cell takes the label of its own name;
 *    2. else of the name (or an alias) of a net it drives;
 *    3. else the majority label of the cells it shares a net of at most 64
 *       pins with, repeated until nothing changes.
 *  A name that matches no prefix but is hierarchical ("h.u_x.q", no leading
 *  '$') is a label of its own, "elsewhere", so that the rest of the design
 *  takes part in the vote.  Then a cluster (a carry chain with its LUTs and
 *  flip-flops, a LUT-RAM group) takes the majority label of its members: it
 *  is placed as one.
 *
 *  Not constrained: a cell that already has a bel (I/O, SERDES, clocking, PS7,
 *  LOC constraints) or shares a cluster with one, a cell whose bel type lies
 *  outside CLB, BRAM and DSP tiles, and all cells of a type the rectangle has
 *  too few bels for (with a warning).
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
 */

#include <boost/algorithm/string.hpp>
#include <fstream>

#include "log.h"
#include "nextpnr.h"
#include "util.h"
#include "xilinx.h"

#define HIMBAECHEL_CONSTIDS "uarch/xilinx/constids.inc"
#include "himbaechel_constids.h"

NEXTPNR_NAMESPACE_BEGIN

namespace {
const int max_vote_fanout = 64;

bool is_fabric_tile(const std::string &name)
{
    return boost::starts_with(name, "CLBL") || boost::starts_with(name, "BRAM_") || boost::starts_with(name, "DSP_");
}
} // namespace

void XilinxImpl::init_soft_regions()
{
    const ArchArgs &args = ctx->args;
    if (!args.options.count("region"))
        return;
    const int w = ctx->chip_info->width, h = ctx->chip_info->height;
    for (const std::string &spec : args.options.at("region").as<std::vector<std::string>>()) {
        auto colon = spec.rfind(':');
        const bool has_both_parts = colon != std::string::npos && colon != 0 && colon + 1 < spec.size();
        if (!has_both_parts)
            log_error("-o region wants <name prefix>:x0,y0,x1,y1 or <name prefix>:none, got '%s'\n", spec.c_str());
        SoftRegion r;
        r.prefix = spec.substr(0, colon);
        const std::string where = spec.substr(colon + 1);
        for (auto &other : soft_regions)
            if (other.prefix == r.prefix)
                log_error("-o region: prefix '%s' is given twice\n", r.prefix.c_str());
        if (where == "none") {
            r.none = true;
        } else {
            std::vector<std::string> parts;
            boost::split(parts, where, boost::is_any_of(","));
            if (parts.size() != 4)
                log_error("-o region wants <name prefix>:x0,y0,x1,y1 or <name prefix>:none, got '%s'\n", spec.c_str());
            try {
                r.x0 = std::stoi(parts[0]);
                r.y0 = std::stoi(parts[1]);
                r.x1 = std::stoi(parts[2]);
                r.y1 = std::stoi(parts[3]);
            } catch (std::exception &) {
                log_error("-o region=%s: the rectangle is not four numbers\n", spec.c_str());
            }
            const bool off_the_grid = r.x0 < 0 || r.y0 < 0 || r.x1 >= w || r.y1 >= h || r.x0 > r.x1 || r.y0 > r.y1;
            if (off_the_grid)
                log_error("-o region=%s is not a rectangle inside the %dx%d tile grid\n", spec.c_str(), w, h);
        }
        soft_regions.push_back(r);
    }
}

// The label of a name: the index of the longest prefix that matches it, soft_regions.size() ("elsewhere") for any
// other hierarchical name, -1 for a name that says nothing.
int XilinxImpl::soft_region_label(const std::string &name) const
{
    int best = -1;
    size_t best_len = 0;
    for (size_t i = 0; i < soft_regions.size(); i++) {
        const std::string &p = soft_regions[i].prefix;
        if (p.size() >= best_len && boost::starts_with(name, p)) {
            best = int(i);
            best_len = p.size();
        }
    }
    if (best >= 0)
        return best;
    const bool hierarchical_user_name = !name.empty() && name[0] != '$' && name.find('.') != std::string::npos;
    return hierarchical_user_name ? int(soft_regions.size()) : -1;
}

void XilinxImpl::soft_regions_constrain_cells()
{
    if (soft_regions.empty())
        return;
    const int elsewhere = int(soft_regions.size());
    dict<IdString, int> label;
    std::vector<CellInfo *> cells; // in the netlist's own order: the votes below do not depend on it, the log does
    for (auto &cell : ctx->cells)
        if (!cell.second->isPseudo())
            cells.push_back(cell.second.get());

    // 1 and 2: the cell's name, then the nets it drives
    int by_name = 0, by_net = 0;
    for (CellInfo *ci : cells) {
        int l = soft_region_label(ci->name.str(ctx));
        if (l >= 0) {
            by_name++;
        } else {
            for (auto &port : ci->ports) {
                const NetInfo *ni = port.second.net;
                if (port.second.type != PORT_OUT || ni == nullptr)
                    continue;
                l = soft_region_label(ni->name.str(ctx));
                for (size_t a = 0; l < 0 && a < ni->aliases.size(); a++)
                    l = soft_region_label(ni->aliases[a].str(ctx));
                if (l >= 0)
                    break;
            }
            if (l >= 0)
                by_net++;
        }
        if (l >= 0)
            label[ci->name] = l;
    }

    // 3: the neighbours' majority, all cells at once per round
    auto small_net = [&](const NetInfo *ni) {
        return ni != nullptr && int(ni->users.entries()) + (ni->driver.cell != nullptr) <= max_vote_fanout;
    };
    int by_vote = 0, rounds = 0;
    for (;; rounds++) {
        std::vector<std::pair<IdString, int>> added;
        std::vector<int> votes(elsewhere + 1);
        for (CellInfo *ci : cells) {
            if (label.count(ci->name))
                continue;
            std::fill(votes.begin(), votes.end(), 0);
            bool any = false;
            auto vote = [&](const CellInfo *other) {
                if (other == nullptr)
                    return;
                auto it = label.find(other->name);
                if (it == label.end())
                    return;
                votes[it->second]++;
                any = true;
            };
            for (auto &port : ci->ports) {
                const NetInfo *ni = port.second.net;
                if (!small_net(ni))
                    continue;
                vote(ni->driver.cell);
                for (auto &usr : ni->users)
                    vote(usr.cell);
            }
            if (any)
                added.emplace_back(ci->name, int(std::max_element(votes.begin(), votes.end()) - votes.begin()));
        }
        if (added.empty() || rounds == 200)
            break;
        for (auto &a : added)
            label[a.first] = a.second;
        by_vote += int(added.size());
    }

    // A cluster is placed as one: its members' majority, and no constraint at all if a member is already placed.
    dict<ClusterId, std::vector<CellInfo *>> clusters;
    for (CellInfo *ci : cells)
        if (ci->cluster != ClusterId())
            clusters[ci->cluster].push_back(ci);
    pool<ClusterId> placed_clusters;
    int relabelled = 0;
    for (auto &cl : clusters) {
        std::vector<int> votes(elsewhere + 1);
        bool any = false;
        for (CellInfo *ci : cl.second) {
            if (ci->bel != BelId())
                placed_clusters.insert(cl.first);
            auto it = label.find(ci->name);
            if (it != label.end()) {
                votes[it->second]++;
                any = true;
            }
        }
        if (!any)
            continue;
        const int l = int(std::max_element(votes.begin(), votes.end()) - votes.begin());
        for (CellInfo *ci : cl.second) {
            auto it = label.find(ci->name);
            if (it == label.end() || it->second != l)
                relabelled++;
            label[ci->name] = l;
        }
    }
    log_info("Soft regions: %d of %d cells labelled (%d by name, %d by a net they drive, %d by their neighbours in %d "
             "rounds); %d follow their cluster.\n",
             int(label.size()), int(cells.size()), by_name, by_net, by_vote, rounds, relabelled);

    // The cells a prefix covers, per bel bucket; then the rectangle's bels of those buckets.
    std::vector<dict<IdString, std::vector<CellInfo *>>> members(soft_regions.size());
    std::vector<int> skipped_placed(soft_regions.size());
    for (CellInfo *ci : cells) {
        auto it = label.find(ci->name);
        if (it == label.end() || it->second == elsewhere)
            continue;
        soft_regions[it->second].labelled++;
        soft_region_of_cell[ci->name] = it->second;
        if (soft_regions[it->second].none)
            continue;
        const bool already_placed =
                ci->bel != BelId() || (ci->cluster != ClusterId() && placed_clusters.count(ci->cluster));
        if (already_placed) {
            skipped_placed[it->second]++;
            continue;
        }
        members[it->second][getBelBucketForCellType(ci->type)].push_back(ci);
    }
    for (size_t i = 0; i < soft_regions.size(); i++) {
        SoftRegion &r = soft_regions[i];
        if (r.none) {
            log_info("Soft region '%s': none, %d cells left free.\n", r.prefix.c_str(), r.labelled);
            continue;
        }
        // the prefix is in the name for the placer's messages
        r.name = ctx->id(stringf("$SOFT_REGION%d[%s]", int(i), r.prefix.c_str()));
        ctx->createRectangularRegion(r.name, r.x0, r.y0, r.x1, r.y1);
        dict<IdString, int> fabric_bels;
        int positions = 0;
        for (BelId bel : ctx->region.at(r.name)->bels) {
            if (!is_fabric_tile(tile_name(bel.tile)))
                continue;
            fabric_bels[getBelBucketForBel(bel)]++;
            positions += ctx->getBelType(bel) == id_SLICE_LUTX && (ctx->getBelLocation(bel).z & 0xF) == BEL_6LUT;
        }
        r.positions = positions;
        int constrained = 0, lut_cells = 0, lut_whole = 0;
        std::string by_type;
        std::vector<IdString> buckets;
        for (auto &m : members[i])
            buckets.push_back(m.first);
        std::sort(buckets.begin(), buckets.end(),
                  [&](IdString a, IdString b) { return a.str(ctx) < b.str(ctx); });
        for (IdString bucket : buckets) {
            auto &list = members[i].at(bucket);
            const int have = get_or_default(fabric_bels, bucket, 0);
            const int want = int(list.size());
            if (have == 0) {
                log_info("    %d %s cells stay free (no such bel in CLB, BRAM or DSP tiles of the rectangle).\n", want,
                         bucket.c_str(ctx));
                continue;
            }
            if (want > have) {
                log_warning("Soft region '%s': %d %s cells but the rectangle has %d such bels; they stay free.\n",
                            r.prefix.c_str(), want, bucket.c_str(ctx), have);
                continue;
            }
            for (CellInfo *ci : list) {
                ci->region = ctx->region.at(r.name).get();
                if (ci->type == id_SLICE_LUTX) {
                    lut_cells++;
                    lut_whole += lut_takes_whole_position(ci);
                }
            }
            constrained += want;
            by_type += stringf("%s%d %s", by_type.empty() ? "" : ", ", want, bucket.c_str(ctx));
        }
        r.constrained = constrained;
        const int lut_lower = lut_whole + (lut_cells - lut_whole + 1) / 2;
        log_info("Soft region '%s': X%d..%d Y%d..%d, %d of %d labelled cells constrained (%s); %d already placed.\n",
                 r.prefix.c_str(), r.x0, r.x1, r.y0, r.y1, constrained, r.labelled, by_type.c_str(), skipped_placed[i]);
        log_info("    its %d SLICE_LUTX cells need %d to %d LUT positions; the rectangle has %d.\n", lut_cells,
                 lut_lower, lut_cells, positions);
        if (lut_lower > positions)
            log_error("Soft region '%s' cannot hold its LUTs: at least %d positions needed, %d in the rectangle.\n",
                      r.prefix.c_str(), lut_lower, positions);
    }

    // -o region-labels=<file>: "<cell>\t<prefix or ->\t<constrained 0/1>", for checking the matching
    if (ctx->args.options.count("region-labels")) {
        const std::string path = ctx->args.options.at("region-labels").as<std::string>();
        std::ofstream out(path);
        if (!out)
            log_error("cannot write -o region-labels=%s\n", path.c_str());
        for (CellInfo *ci : cells) {
            auto it = label.find(ci->name);
            const bool in_a_prefix = it != label.end() && it->second != elsewhere;
            out << ci->name.str(ctx) << '\t' << (in_a_prefix ? soft_regions[it->second].prefix : std::string("-"))
                << '\t' << (ci->region != nullptr ? 1 : 0) << '\n';
        }
    }
}

// After placement: where each prefix's cells ended up.
void XilinxImpl::soft_regions_report() const
{
    for (size_t i = 0; i < soft_regions.size(); i++) {
        const SoftRegion &r = soft_regions[i];
        pool<std::pair<int, int>> own_positions, all_positions;
        int inside = 0, outside = 0, constrained_outside = 0;
        for (auto &cell : ctx->cells) {
            const CellInfo *ci = cell.second.get();
            if (ci->bel == BelId())
                continue;
            const Loc loc = ctx->getBelLocation(ci->bel);
            const bool in_rect = !r.none && loc.x >= r.x0 && loc.x <= r.x1 && loc.y >= r.y0 && loc.y <= r.y1;
            const bool is_lut = ci->type == id_SLICE_LUTX;
            if (in_rect && is_lut)
                all_positions.insert({ci->bel.tile, loc.z >> 4});
            auto it = soft_region_of_cell.find(ci->name);
            if (it == soft_region_of_cell.end() || it->second != int(i))
                continue;
            if (is_lut)
                own_positions.insert({ci->bel.tile, loc.z >> 4});
            (in_rect ? inside : outside)++;
            constrained_outside += !in_rect && ci->region != nullptr;
        }
        if (r.none) {
            log_info("Soft region '%s' (none) after placement: %d cells, %d LUT positions.\n", r.prefix.c_str(),
                     outside, int(own_positions.size()));
            continue;
        }
        log_info("Soft region '%s' after placement: %d cells inside X%d..%d Y%d..%d, %d outside (%d of them "
                 "constrained); its LUTs occupy %d positions; %d of the rectangle's %d positions are occupied.\n",
                 r.prefix.c_str(), inside, r.x0, r.x1, r.y0, r.y1, outside, constrained_outside,
                 int(own_positions.size()), int(all_positions.size()), r.positions);
        if (constrained_outside != 0)
            log_warning("Soft region '%s': %d constrained cells were placed outside the rectangle.\n",
                        r.prefix.c_str(), constrained_outside);
    }
}

NEXTPNR_NAMESPACE_END
