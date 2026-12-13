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
 *
 *  Notable changes from the original algorithm
 *   - Following the other nextpnr placer, Bels are placed rather than CLBs. This means a strict legalisation pass is
 *     added in addition to coarse legalisation (referred to as "spreading" to avoid confusion with strict legalisation)
 *     as described in HeAP to ensure validity. This searches random bels in the vicinity of the position chosen by
 *     spreading, with diameter increasing over iterations, with a heuristic to prefer lower wirelength choices.
 *   - To make the placer timing-driven, the bound2bound weights are multiplied by (1 + 10 * crit^2)
 */

#include "placer_heap.h"
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <Eigen/Core>
#include <Eigen/IterativeLinearSolvers>
#include <boost/lexical_cast.hpp>
#include <boost/optional.hpp>
#include <chrono>
#include <deque>
#include <fstream>
#include <mutex>
#include <numeric>
#include <queue>
#include <tuple>
#include "array2d.h"
#include "fast_bels.h"
#include "log.h"
#include "nextpnr.h"
#include "parallel_refine.h"
#include "place_common.h"
#include "placer1.h"
#include "timing.h"
#include "util.h"

NEXTPNR_NAMESPACE_BEGIN

namespace {
// A simple internal representation for a sparse system of equations Ax = rhs
// This is designed to decouple the functions that build the matrix to the engine that
// solves it, and the representation that requires
template <typename T> struct EquationSystem
{

    EquationSystem(size_t rows, size_t cols)
    {
        A.resize(cols);
        rhs.resize(rows);
    }

    // Simple sparse format, easy to convert to CCS for solver
    std::vector<std::vector<std::pair<int, T>>> A; // col -> (row, x[row, col]) sorted by row
    std::vector<T> rhs;                            // RHS vector
    void reset()
    {
        for (auto &col : A)
            col.clear();
        std::fill(rhs.begin(), rhs.end(), T());
    }

    void add_coeff(int row, int col, T val)
    {
        auto &Ac = A.at(col);
        // Binary search
        int b = 0, e = int(Ac.size()) - 1;
        while (b <= e) {
            int i = (b + e) / 2;
            if (Ac.at(i).first == row) {
                Ac.at(i).second += val;
                return;
            }
            if (Ac.at(i).first > row)
                e = i - 1;
            else
                b = i + 1;
        }
        Ac.insert(Ac.begin() + b, std::make_pair(row, val));
    }

    void add_rhs(int row, T val) { rhs[row] += val; }

    void solve(std::vector<T> &x, float tolerance)
    {
        using namespace Eigen;
        if (x.empty())
            return;
        NPNR_ASSERT(x.size() == A.size());

        VectorXd vx(x.size()), vb(rhs.size());
        SparseMatrix<T> mat(A.size(), A.size());

        std::vector<int> colnnz;
        for (auto &Ac : A)
            colnnz.push_back(int(Ac.size()));
        mat.reserve(colnnz);
        for (int col = 0; col < int(A.size()); col++) {
            auto &Ac = A.at(col);
            for (auto &el : Ac)
                mat.insert(el.first, col) = el.second;
        }

        for (int i = 0; i < int(x.size()); i++)
            vx[i] = x.at(i);
        for (int i = 0; i < int(rhs.size()); i++)
            vb[i] = rhs.at(i);

        ConjugateGradient<SparseMatrix<T>, Lower | Upper> solver;
        solver.setTolerance(tolerance);
        VectorXd xr = solver.compute(mat).solveWithGuess(vb, vx);
        for (int i = 0; i < int(x.size()); i++)
            x.at(i) = xr[i];
        // for (int i = 0; i < int(x.size()); i++)
        //    log_info("x[%d] = %f\n", i, x.at(i));
    }
};

struct ControlSetState
{
    int32_t ctrl_set = -1;
    int32_t count = 0;
    void bind(int32_t ctrl_set)
    {
        if (count == 0) {
            this->ctrl_set = ctrl_set;
        } else {
            NPNR_ASSERT(this->ctrl_set == ctrl_set);
        }
        ++count;
    }
    void unbind()
    {
        --count;
        NPNR_ASSERT(count >= 0);
        if (count == 0)
            this->ctrl_set = -1;
    }
    bool check(int32_t ctrl_set) { return count == 0 || ctrl_set == this->ctrl_set; }
};

} // namespace

class HeAPPlacer
{
  public:
    HeAPPlacer(Context *ctx, PlacerHeapCfg cfg)
            : ctx(ctx), cfg(cfg), fast_bels(ctx, /*check_bel_available=*/true, -1), tmg(ctx)
    {
        tmg.setup_only = true;
        tmg.setup();

        for (auto &cell : ctx->cells)
            if (!cell.second->isPseudo() && cell.second->cluster != ClusterId())
                cluster2cells[cell.second->cluster].push_back(cell.second.get());
        if (!cfg.seedFile.empty()) {
            std::ifstream in(cfg.seedFile);
            if (!in)
                log_error("cannot read placer seed file '%s'\n", cfg.seedFile.c_str());
            std::string line;
            int line_no = 0;
            // "<cell>\t<x>\t<y>[\t...]": a coordinate must be a whole integer
            auto parse_int = [](const std::string &field, int &value) {
                if (field.empty())
                    return false;
                char *end = nullptr;
                errno = 0;
                long v = std::strtol(field.c_str(), &end, 10);
                if (errno != 0 || *end != '\0' || v < std::numeric_limits<int>::min() ||
                    v > std::numeric_limits<int>::max())
                    return false;
                value = int(v);
                return true;
            };
            while (std::getline(in, line)) {
                ++line_no;
                if (!line.empty() && line.back() == '\r')
                    line.pop_back();
                if (line.empty() || line[0] == '#')
                    continue;
                auto t1 = line.find('\t');
                auto t2 = line.find('\t', t1 + 1);
                if (t1 == std::string::npos || t2 == std::string::npos)
                    continue;
                auto t3 = line.find('\t', t2 + 1);
                int x = 0, y = 0;
                if (!parse_int(line.substr(t1 + 1, t2 - t1 - 1), x) ||
                    !parse_int(line.substr(t2 + 1, t3 == std::string::npos ? std::string::npos : t3 - t2 - 1), y))
                    log_error("placer seed file '%s', line %d: the coordinates are not integers: '%s'\n",
                              cfg.seedFile.c_str(), line_no, line.c_str());
                seed[ctx->id(line.substr(0, t1))] = std::make_pair(x, y);
            }
            log_info("placer seed: %zu cell positions from %s\n", seed.size(), cfg.seedFile.c_str());
        }
    }
    dict<IdString, std::pair<int, int>> seed;

    bool place()
    {
        auto startt = std::chrono::high_resolution_clock::now();

        std::unique_lock<Context> lock{*ctx};
        place_constraints();
        build_fast_bels();
        alloc_control_sets();
        seed_placement();
        if (!seed.empty()) {
            int seeded = 0;
            for (auto cell : place_cells) {
                auto it = seed.find(cell->name);
                if (it == seed.end())
                    continue;
                auto &cl = cell_locs.at(cell->name);
                cl.x = std::max(0, std::min(max_x, it->second.first));
                cl.y = std::max(0, std::min(max_y, it->second.second));
                cl.rawx = cl.x;
                cl.rawy = cl.y;
                seeded++;
            }
            log_info("placer seed: %d of %zu movable cells start at their seeded positions\n", seeded, place_cells.size());
            if (cfg.legaliseOnly && seeded < int(place_cells.size()))
                log_warning("placer seed: --placer-heap-legalise-only with %d movable cells not in the seed; they are "
                            "legalised from their random initial positions\n",
                            int(place_cells.size()) - seeded);
        }
        if (cfg.legaliseOnly && seed.empty())
            log_error("--placer-heap-legalise-only needs a seed (--placer-heap-seed): there is no placement to "
                      "legalise\n");
        update_all_chains();
        wirelen_t hpwl = total_hpwl();
        log_info("Creating initial analytic placement for %d cells, %s placement wirelen = %d.\n",
                 int(place_cells.size()), seed.empty() ? "random" : "seeded", int(hpwl));
        for (int i = 0; i < 4 && !cfg.legaliseOnly; i++) {
            setup_solve_cells();
            auto solve_startt = std::chrono::high_resolution_clock::now();
#ifdef NPNR_DISABLE_THREADS
            build_solve_direction(false, -1);
            build_solve_direction(true, -1);
#else
            boost::thread xaxis([&]() { build_solve_direction(false, -1); });
            build_solve_direction(true, -1);
            xaxis.join();
#endif
            auto solve_endt = std::chrono::high_resolution_clock::now();
            solve_time += std::chrono::duration<double>(solve_endt - solve_startt).count();

            update_all_chains();

            hpwl = total_hpwl();
            log_info("    at initial placer iter %d, wirelen = %d\n", i, int(hpwl));
        }

        wirelen_t solved_hpwl = 0, spread_hpwl = 0, legal_hpwl = 0, best_hpwl = std::numeric_limits<wirelen_t>::max();
        iter = 0;
        int stalled = 0;

        std::vector<std::tuple<CellInfo *, BelId, PlaceStrength>> solution;

        std::vector<pool<BelBucketId>> heap_runs;
        pool<BelBucketId> all_buckets;
        dict<BelBucketId, int> bucket_count;

        for (auto cell : place_cells) {
            BelBucketId bucket = ctx->getBelBucketForCellType(cell->type);
            if (!all_buckets.count(bucket)) {
                heap_runs.push_back(pool<BelBucketId>{bucket});
                all_buckets.insert(bucket);
            }
            bucket_count[bucket]++;
        }
        // If more than 98% of cells are one cell type, always solve all at once
        // Otherwise, follow full HeAP strategy of rotate&all
        for (auto &c : bucket_count) {
            if (c.second >= 0.98 * int(place_cells.size())) {
                heap_runs.clear();
                break;
            }
        }

        if (cfg.placeAllAtOnce) {
            // Never want to deal with LUTs, FFs, MUXFxs separately,
            // for now disable all single-cell-type runs and only have heterogeneous
            // runs
            heap_runs.clear();
        }

        heap_runs.push_back(all_buckets);
        // The main HeAP placer loop
        if (cfg.cell_placement_timeout > 0)
            log_info("Running main analytical placer, max placement attempts per cell = %d.\n",
                     cfg.cell_placement_timeout);
        else
            log_info("Running main analytical placer.\n");
        if (cfg.patience != 5)
            log_info("    patience: stop after %d iterations without a better legal placement (default 5)\n",
                     cfg.patience);
        int best_iter = 0;
        while (stalled < cfg.patience && (solved_hpwl <= legal_hpwl * 0.8) && !(cfg.legaliseOnly && iter > 0)) {
            // Alternate between particular bel types and all bels
            for (auto &run : heap_runs) {
                auto run_startt = std::chrono::high_resolution_clock::now();

                setup_solve_cells(&run);
                if (solve_cells.empty())
                    continue;
                // Heuristic: don't bother with threading below a certain size
                auto solve_startt = std::chrono::high_resolution_clock::now();

                // Build the connectivity matrix and run the solver; multithreaded between x and y axes if applicable
                if (cfg.legaliseOnly) {
                    // the seeded positions are the solution: spread and legalise them
                } else
#ifndef NPNR_DISABLE_THREADS
                if (solve_cells.size() >= 500) {
                    boost::thread xaxis([&]() { build_solve_direction(false, (iter == 0) ? -1 : iter); });
                    build_solve_direction(true, (iter == 0) ? -1 : iter);
                    xaxis.join();
                } else
#endif
                {
                    build_solve_direction(false, (iter == 0) ? -1 : iter);
                    build_solve_direction(true, (iter == 0) ? -1 : iter);
                }
                auto solve_endt = std::chrono::high_resolution_clock::now();
                solve_time += std::chrono::duration<double>(solve_endt - solve_startt).count();
                update_all_chains();
                solved_hpwl = total_hpwl();

                update_all_chains();

                // Run the spreader
                for (const auto &group : cfg.cellGroups)
                    CutSpreader(this, group).run();

                for (auto type : run)
                    if (std::all_of(cfg.cellGroups.begin(), cfg.cellGroups.end(),
                                    [type](const pool<BelBucketId> &grp) { return !grp.count(type); }))
                        CutSpreader(this, {type}).run();

                // Run strict legalisation to find a valid bel for all cells
                update_all_chains();
                spread_hpwl = total_hpwl();
                legalise_placement_strict();
                update_all_chains();

                legal_hpwl = total_hpwl();
                auto run_stopt = std::chrono::high_resolution_clock::now();

                IdString bucket_name = ctx->getBelBucketName(*run.begin());
                log_info("    at iteration #%d, type %s: wirelen solved = %d, spread = %d, legal = %d; time = %.02fs\n",
                         iter + 1, (run.size() > 1 ? "ALL" : bucket_name.c_str(ctx)), int(solved_hpwl),
                         int(spread_hpwl), int(legal_hpwl),
                         std::chrono::duration<double>(run_stopt - run_startt).count());
            }

            // Update timing weights
            if (cfg.timing_driven)
                tmg.run();

            if (legal_hpwl < best_hpwl) {
                best_hpwl = legal_hpwl;
                best_iter = iter + 1;
                stalled = 0;
                // Save solution
                solution.clear();
                for (auto &cell : ctx->cells) {
                    if (cell.second->isPseudo())
                        continue;
                    solution.emplace_back(cell.second.get(), cell.second->bel, cell.second->belStrength);
                }
            } else {
                ++stalled;
            }
            for (auto &cl : cell_locs) {
                cl.second.legal_x = cl.second.x;
                cl.second.legal_y = cl.second.y;
            }
            ctx->yield();
            ++iter;
        }
        // Which iteration is kept, and which of the loop's conditions ended it
        log_info("    best legal placement: iteration #%d of %d, wirelen = %d; stopped %s\n", best_iter, iter,
                 int(best_hpwl),
                 (cfg.legaliseOnly && iter > 0)
                         ? "after one pass (legalise only)"
                         : stalled >= cfg.patience ? "after the patience ran out"
                                                   : "because the solved wirelength passed 80% of the legal one");

        // Remove any previous binding
        for (auto &sc : solution) {
            CellInfo *cell = std::get<0>(sc);
            if (cell->bel != BelId())
                ctx->unbindBel(cell->bel);
        }
        // Apply saved solution
        for (auto &sc : solution) {
            CellInfo *cell;
            BelId bel;
            PlaceStrength strength;
            std::tie(cell, bel, strength) = sc;
            // Just skip unbound cells here, these errors are handled just after
            if (bel == BelId())
                continue;
            ctx->bindBel(bel, cell, strength);
        }

        // Find and display all errors to help in finding the root cause of issues
        unsigned num_errors = 0;
        for (auto &cell : ctx->cells) {
            if (cell.second->isPseudo())
                continue;
            if (cell.second->bel == BelId()) {
                log_nonfatal_error("Found unbound cell '%s' of type '%s'\n", cell.first.c_str(ctx),
                                   cell.second->type.c_str(ctx));
                num_errors++;
            } else if (ctx->getBoundBelCell(cell.second->bel) != cell.second.get()) {
                log_nonfatal_error("Found mismatched binding for '%s' or type '%s'\n", cell.first.c_str(ctx),
                                   cell.second->type.c_str(ctx));
                num_errors++;
            } else if (ctx->debug)
                log_info("AP soln: %s -> %s\n", cell.first.c_str(ctx), ctx->nameOfBel(cell.second->bel));
        }
        if (num_errors > 0) {
            log_error("Stopping the program after %u errors found\n", num_errors);
        }

        bool any_bad_placements = false;
        for (auto bel : ctx->getBels()) {
            CellInfo *cell = ctx->getBoundBelCell(bel);
            if (!ctx->isBelLocationValid(bel, /* explain_invalid */ true)) {
                std::string cell_text = "no cell";
                if (cell != nullptr)
                    cell_text = std::string("cell '") + ctx->nameOf(cell) + "'";
                log_warning("post-placement validity check failed for Bel '%s' "
                            "(%s)\n",
                            ctx->nameOfBel(bel), cell_text.c_str());
                any_bad_placements = true;
            }
        }

        if (any_bad_placements) {
            return false;
        }

        auto endtt = std::chrono::high_resolution_clock::now();
        log_info("HeAP Placer Time: %.02fs\n", std::chrono::duration<double>(endtt - startt).count());
        log_info("  of which solving equations: %.02fs\n", solve_time);
        log_info("  of which spreading cells: %.02fs\n", cl_time);
        log_info("  of which strict legalisation: %.02fs\n", sl_time);

        if (ctx->verbose) {
            for (auto pair : time_per_cell_type) {
                log_info("     %s %.03fs\n", ctx->nameOf(pair.first), pair.second);
            }
        }

        ctx->check();
        lock.unlock();

#if !defined(NPNR_DISABLE_THREADS)
        if (cfg.parallelRefine) {
            if (!parallel_refine(ctx, ParallelRefineCfg(ctx))) {
                return false;
            }
        } else
#endif
        {
            auto placer1_cfg = Placer1Cfg(ctx);
            placer1_cfg.hpwl_scale_x = cfg.hpwl_scale_x;
            placer1_cfg.hpwl_scale_y = cfg.hpwl_scale_y;
            placer1_cfg.netShareWeight = cfg.netShareWeight;
            if (!placer1_refine(ctx, placer1_cfg)) {
                return false;
            }
        }

        return true;
    }

  private:
    Context *ctx;
    PlacerHeapCfg cfg;

    int max_x = 0, max_y = 0;
    FastBels fast_bels;
    dict<IdString, std::tuple<int, int>> bel_types;

    TimingAnalyser tmg;

    dict<IdString, BoundingBox> constraint_region_bounds;

    dict<IdString, float> time_per_cell_type;

    // In some cases, we can't use bindBel because we allow overlap in the earlier stages. So we use this custom
    // structure instead
    struct CellLocation
    {
        int x, y;
        int legal_x, legal_y;
        double rawx, rawy;
        bool locked, global;
    };
    dict<IdString, CellLocation> cell_locs;
    // The set of cells that we will actually place. This excludes locked cells and children cells of macros/chains
    // (only the root of each macro is placed.)
    std::vector<CellInfo *> place_cells;

    // The cells in the current equation being solved (a subset of place_cells in some cases, where we only place
    // cells of a certain type)
    std::vector<CellInfo *> solve_cells;

    dict<ClusterId, std::vector<CellInfo *>> cluster2cells;
    dict<IdString, int> cell_ctrl_set;
    dict<ClusterId, int> chain_size;
    // Tracking control sets
    array2d<std::vector<ControlSetState>> control_sets;
    dict<int, int> z_to_ctrl_set;
    // Performance counting
    double solve_time = 0, cl_time = 0, sl_time = 0;
    int iter = 0;

    // Place cells with the BEL attribute set to constrain them
    void place_constraints()
    {
        size_t placed_cells = 0;
        std::vector<BelId> constrained;
        // Initial constraints placer
        for (auto &cell_entry : ctx->cells) {
            CellInfo *cell = cell_entry.second.get();
            if (cell->isPseudo())
                continue;
            auto loc = cell->attrs.find(ctx->id("BEL"));
            if (loc != cell->attrs.end()) {
                std::string loc_name = loc->second.as_string();
                BelId bel = ctx->getBelByNameStr(loc_name);
                if (bel == BelId()) {
                    log_error("No Bel named \'%s\' located for "
                              "this chip (processing BEL attribute on \'%s\')\n",
                              loc_name.c_str(), cell->name.c_str(ctx));
                }

                if (!ctx->isValidBelForCellType(cell->type, bel)) {
                    IdString bel_type = ctx->getBelType(bel);
                    log_error("Bel \'%s\' of type \'%s\' does not match cell "
                              "\'%s\' of type \'%s\'\n",
                              loc_name.c_str(), bel_type.c_str(ctx), cell->name.c_str(ctx), cell->type.c_str(ctx));
                }
                auto bound_cell = ctx->getBoundBelCell(bel);
                const bool packing_already_put_it_there = (bound_cell == cell);
                if (packing_already_put_it_there) {
                    // packing put it there already (a clock buffer on its
                    // dedicated route, say); the constraint just agrees
                    constrained.push_back(bel);
                    placed_cells++;
                    continue;
                }
                const bool bel_is_taken_by_another_cell = (bound_cell != nullptr);
                if (bel_is_taken_by_another_cell) {
                    log_error("Cell \'%s\' cannot be bound to bel \'%s\' since it is already bound to cell \'%s\'\n",
                              cell->name.c_str(ctx), loc_name.c_str(), bound_cell->name.c_str(ctx));
                }

                ctx->bindBel(bel, cell, STRENGTH_USER);
                constrained.push_back(bel);
                placed_cells++;
            }
        }
        // A constrained cluster root carries its unconstrained members with
        // it (the packer's own cells in a pinned cluster: a constant LUT
        // beside a pinned mux, say), at the cluster's own offsets.
        for (BelId bel : std::vector<BelId>(constrained)) {
            CellInfo *root = ctx->getBoundBelCell(bel);
            const bool cell_is_not_a_cluster_root =
                    root->cluster == ClusterId() || ctx->getClusterRootCell(root->cluster) != root;
            if (cell_is_not_a_cluster_root)
                continue;
            std::vector<std::pair<CellInfo *, BelId>> placement;
            const bool cluster_does_not_fit_around_this_root = !ctx->getClusterPlacement(root->cluster, bel, placement);
            if (cluster_does_not_fit_around_this_root)
                continue;
            for (auto &pb : placement) {
                const bool member_already_has_a_bel = (pb.first->bel != BelId());
                if (member_already_has_a_bel)
                    continue;
                const bool wanted_bel_is_taken = (ctx->getBoundBelCell(pb.second) != nullptr);
                if (wanted_bel_is_taken)
                    log_error("cluster member '%s' of pinned '%s' needs bel '%s', which '%s' holds\n",
                              pb.first->name.c_str(ctx), root->name.c_str(ctx), ctx->nameOfBel(pb.second),
                              ctx->getBoundBelCell(pb.second)->name.c_str(ctx));
                ctx->bindBel(pb.second, pb.first, STRENGTH_USER);
                constrained.push_back(pb.second);
                placed_cells++;
            }
        }
        // A bel's validity depends on what else is in its site (a LUT and
        // its flip-flop, the flip-flops sharing a slice's control set), so a
        // set of constraints -- a whole frozen placement -- is only judged
        // once every member is bound.
        for (BelId bel : constrained) {
            const bool bel_is_not_valid_where_it_is = !ctx->isBelLocationValid(bel, /* explain_invalid */ true);
            if (bel_is_not_valid_where_it_is) {
                CellInfo *cell = ctx->getBoundBelCell(bel);
                IdString bel_type = ctx->getBelType(bel);
                log_error("Bel \'%s\' of type \'%s\' is not valid for cell "
                          "\'%s\' of type \'%s\'\n",
                          ctx->nameOfBel(bel), bel_type.c_str(ctx), cell->name.c_str(ctx), cell->type.c_str(ctx));
            }
        }
        log_info("Placed %d cells based on constraints.\n", int(placed_cells));
        ctx->yield();
    }

    void build_fast_bels()
    {
        for (auto bel : ctx->getBels()) {
            if (!ctx->checkBelAvail(bel))
                continue;
            Loc loc = ctx->getBelLocation(bel);
            max_x = std::max(max_x, loc.x);
            max_y = std::max(max_y, loc.y);
        }

        pool<IdString> cell_types_in_use;
        pool<BelBucketId> buckets_in_use;
        for (auto &cell : ctx->cells) {
            if (cell.second->isPseudo())
                continue;
            IdString cell_type = cell.second->type;
            cell_types_in_use.insert(cell_type);
            BelBucketId bucket = ctx->getBelBucketForCellType(cell_type);
            buckets_in_use.insert(bucket);
        }

        for (auto cell_type : cell_types_in_use) {
            fast_bels.addCellType(cell_type);
        }
        for (auto bucket : buckets_in_use) {
            fast_bels.addBelBucket(bucket);
        }

        // Determine bounding boxes of region constraints
        for (auto &region : ctx->region) {
            Region *r = region.second.get();
            BoundingBox bb;
            if (r->constr_bels) {
                bb.x0 = std::numeric_limits<int>::max();
                bb.x1 = std::numeric_limits<int>::min();
                bb.y0 = std::numeric_limits<int>::max();
                bb.y1 = std::numeric_limits<int>::min();
                for (auto bel : r->bels) {
                    Loc loc = ctx->getBelLocation(bel);
                    bb.x0 = std::min(bb.x0, loc.x);
                    bb.x1 = std::max(bb.x1, loc.x);
                    bb.y0 = std::min(bb.y0, loc.y);
                    bb.y1 = std::max(bb.y1, loc.y);
                }
            } else {
                bb.x0 = 0;
                bb.y0 = 0;
                bb.x1 = max_x;
                bb.y1 = max_y;
            }
            constraint_region_bounds[r->name] = bb;
        }
    }

    void alloc_control_sets()
    {
        if (cfg.ff_bel_bucket == BelBucketId() || cfg.disableCtrlSet)
            return;
        FastBels::FastBelsData *ff_bels;
        fast_bels.getBelsForBelBucket(cfg.ff_bel_bucket, &ff_bels);
        control_sets.reset(max_x + 1, max_y + 1);
        for (int x = 0; x <= max_x; x++) {
            if (x >= int(ff_bels->size()))
                continue;
            auto &col = ff_bels->at(x);
            for (int y = 0; y <= max_y; y++) {
                if (y < int(col.size()) && !col.at(y).empty())
                    control_sets.at(x, y).resize(cfg.ff_control_set_groups.size());
            }
        }
        for (int g = 0; g < int(cfg.ff_control_set_groups.size()); g++) {
            for (int z : cfg.ff_control_set_groups.at(g)) {
                z_to_ctrl_set[z] = g;
            }
        }
        // determine cell control sets
        for (const auto &cell : ctx->cells) {
            const CellInfo *ci = cell.second.get();
            if (ctx->getBelBucketForCellType(ci->type) != cfg.ff_bel_bucket)
                continue;
            auto ctrl_set = cfg.get_cell_control_set(ctx, ci);
            if (ctrl_set != -1) {
                cell_ctrl_set[ci->name] = ctrl_set;
                if (ci->bel != BelId())
                    bind_ctrl_set(ci->bel, ci->name);
            }
        }
    }

    bool test_ctrl_set(BelId bel, IdString cell)
    {
        if (cfg.ff_bel_bucket == BelBucketId() || cfg.disableCtrlSet)
            return true;
        if (ctx->getBelBucketForBel(bel) != cfg.ff_bel_bucket)
            return true;
        auto loc = ctx->getBelLocation(bel);
        return control_sets.at(loc.x, loc.y).at(z_to_ctrl_set.at(loc.z)).check(cell_ctrl_set.at(cell));
    }

    void bind_ctrl_set(BelId bel, IdString cell)
    {
        if (cfg.ff_bel_bucket == BelBucketId() || cfg.disableCtrlSet)
            return;
        if (ctx->getBelBucketForBel(bel) != cfg.ff_bel_bucket)
            return;
        auto loc = ctx->getBelLocation(bel);
        control_sets.at(loc.x, loc.y).at(z_to_ctrl_set.at(loc.z)).bind(cell_ctrl_set.at(cell));
    }

    void unbind_ctrl_set(BelId bel)
    {
        if (cfg.ff_bel_bucket == BelBucketId() || cfg.disableCtrlSet)
            return;
        if (ctx->getBelBucketForBel(bel) != cfg.ff_bel_bucket)
            return;
        auto loc = ctx->getBelLocation(bel);
        auto &tile = control_sets.at(loc.x, loc.y);
        if (tile.empty())
            return;
        auto fnd = z_to_ctrl_set.find(loc.z);
        if (fnd == z_to_ctrl_set.end())
            return;
        tile.at(fnd->second).unbind();
    }

    int32_t get_cluster_control_set(ClusterId cluster)
    {
        int32_t ctrl_set = -1;
        if (cfg.ff_bel_bucket == BelBucketId() || cfg.disableCtrlSet)
            return -1;
        for (auto cell : cluster2cells.at(cluster)) {
            auto ofs = ctx->getClusterOffset(cell);
            if (ofs.x != 0 || ofs.y != 0)
                return -1; // big cluster
            if (ctx->getBelBucketForCellType(cell->type) != cfg.ff_bel_bucket)
                continue;
            auto cell_ctrl_set = cfg.get_cell_control_set(ctx, cell);
            if (cell_ctrl_set == -1)
                continue;
            if (ctrl_set == -1 || ctrl_set == cell_ctrl_set) {
                ctrl_set = cell_ctrl_set;
            } else {
                // mismatch, complex cluster
                return -1;
            }
        }
        return ctrl_set;
    }

    std::vector<Loc> find_control_set_candidates(int cx, int cy, int32_t ctrl_set, int max_radius, int &nonempty)
    {
        std::vector<Loc> result;

        int radius = 1;
        nonempty = 0;
        auto process_location = [&](int x, int y) {
            if (y < 0 || y > max_y)
                return;
            if (x < 0 || x > max_x)
                return;
            const auto &tile = control_sets.at(x, y);
            if (tile.empty())
                return;
            ++nonempty;
            for (int g = 0; g < int(tile.size()); g++) {
                if (tile.at(g).count > 0 && tile.at(g).ctrl_set == ctrl_set) {
                    result.emplace_back(x, y, g);
                }
            }
        };
        process_location(cx, cy);
        while (radius < max_radius && int(result.size()) < 10) {
            for (int y = cy - radius; y <= cy + radius; y++) {
                process_location(cx - radius, y);
                process_location(cx + radius, y);
            }
            for (int x = cx - (radius - 1); x <= cx + (radius - 1); x++) {
                process_location(x, cy - radius);
                process_location(x, cy + radius);
            }
            ++radius;
        }

        std::stable_sort(result.begin(), result.end(), [&](Loc a, Loc b) {
            int d0 = std::abs(a.x - cx) + std::abs(a.y - cy);
            int d1 = std::abs(b.y - cx) + std::abs(b.y - cy);
            return d0 < d1;
        });

        return result;
    }

    // Build and solve in one direction
    void build_solve_direction(bool yaxis, int iter)
    {
        for (int i = 0; i < 5; i++) {
            EquationSystem<double> esx(solve_cells.size(), solve_cells.size());
            build_equations(esx, yaxis, iter);
            solve_equations(esx, yaxis);
        }
    }

    // Check if a cell has any meaningful connectivity
    bool has_connectivity(CellInfo *cell)
    {
        for (auto port : cell->ports) {
            if (port.second.net != nullptr && port.second.net->driver.cell != nullptr &&
                !port.second.net->users.empty())
                return true;
        }
        return false;
    }

    // Build up a random initial placement, without regard to legality
    // FIXME: Are there better approaches to the initial placement (e.g. greedy?)
    void seed_placement()
    {
        pool<IdString> cell_types;
        for (const auto &cell : ctx->cells) {
            if (cell.second->isPseudo())
                continue;
            cell_types.insert(cell.second->type);
        }

        pool<BelId> bels_used;
        dict<IdString, std::deque<BelId>> available_bels;

        for (auto bel : ctx->getBels()) {
            if (!ctx->checkBelAvail(bel)) {
                continue;
            }

            for (auto cell_type : cell_types) {
                if (ctx->isValidBelForCellType(cell_type, bel)) {
                    available_bels[cell_type].push_back(bel);
                }
            }
        }

        for (auto &t : available_bels) {
            ctx->shuffle(t.second.begin(), t.second.end());
        }

        for (auto &cell : ctx->cells) {
            CellInfo *ci = cell.second.get();
            if (ci->isPseudo()) {
                Loc loc = ci->pseudo_cell->getLocation();
                cell_locs[cell.first].x = loc.x;
                cell_locs[cell.first].y = loc.y;
                cell_locs[cell.first].locked = true;
                cell_locs[cell.first].global = false;
                continue;
            }
            if (ci->bel != BelId()) {
                Loc loc = ctx->getBelLocation(ci->bel);
                cell_locs[cell.first].x = loc.x;
                cell_locs[cell.first].y = loc.y;
                cell_locs[cell.first].locked = true;
                cell_locs[cell.first].global = ctx->getBelGlobalBuf(ci->bel);
            } else if (ci->cluster == ClusterId() || ctx->getClusterRootCell(ci->cluster) == ci) {
                bool placed = false;
                int attempt_count = 0;
                while (!placed) {
                    ++attempt_count;
                    if (attempt_count > 25000) {
                        log_error("Unable to find a placement location for cell '%s'\n", ci->name.c_str(ctx));
                    }

                    // Make sure this cell type is in the available BEL map at
                    // all.
                    if (!available_bels.count(ci->type)) {
                        log_error("Unable to place cell '%s', no BELs remaining to implement cell type '%s'\n",
                                  ci->name.c_str(ctx), ci->type.c_str(ctx));
                    }

                    // Find an unused BEL from bels_for_cell_type.
                    auto &bels_for_cell_type = available_bels.at(ci->type);
                    BelId bel;
                    while (true) {
                        if (bels_for_cell_type.empty()) {
                            log_error("Unable to place cell '%s', no BELs remaining to implement cell type '%s'\n",
                                      ci->name.c_str(ctx), ci->type.c_str(ctx));
                        }

                        BelId candidate_bel = bels_for_cell_type.back();
                        bels_for_cell_type.pop_back();
                        if (bels_used.count(candidate_bel)) {
                            // candidate_bel has already been used by another
                            // cell type, skip it.
                            continue;
                        }

                        bel = candidate_bel;
                        break;
                    }

                    Loc loc = ctx->getBelLocation(bel);
                    cell_locs[cell.first].x = loc.x;
                    cell_locs[cell.first].y = loc.y;
                    cell_locs[cell.first].locked = false;
                    cell_locs[cell.first].global = ctx->getBelGlobalBuf(bel);

                    // FIXME
                    if (has_connectivity(cell.second.get()) && !cfg.ioBufTypes.count(ci->type)) {
                        bels_used.insert(bel);
                        place_cells.push_back(ci);
                        placed = true;
                    } else {
                        ctx->bindBel(bel, ci, STRENGTH_STRONG);
                        bind_ctrl_set(bel, ci->name);
                        if (ctx->isBelLocationValid(bel)) {
                            cell_locs[cell.first].locked = true;
                            placed = true;
                            bels_used.insert(bel);
                        } else {
                            ctx->unbindBel(bel);
                            unbind_ctrl_set(bel);
                            available_bels.at(ci->type).push_front(bel);
                        }
                    }
                }
            }
        }
    }

    // Setup the cells to be solved, returns the number of rows
    int setup_solve_cells(pool<BelBucketId> *buckets = nullptr)
    {
        int row = 0;
        solve_cells.clear();
        // First clear the udata of all cells
        for (auto &cell : ctx->cells) {
            cell.second->udata = dont_solve;
        }
        // Then update cells to be placed, which excludes cell children
        for (auto cell : place_cells) {
            if (buckets && !buckets->count(ctx->getBelBucketForCellType(cell->type)))
                continue;
            cell->udata = row++;
            solve_cells.push_back(cell);
        }
        // Finally, update the udata of children
        for (auto &cluster : cluster2cells)
            for (auto child : cluster.second)
                child->udata = ctx->getClusterRootCell(cluster.first)->udata;
        return row;
    }

    // Update all chains
    void update_all_chains()
    {
        for (auto cell : place_cells) {
            chain_size[cell->name] = 1;
            if (cell->cluster != ClusterId()) {
                const auto base = cell_locs[ctx->getClusterRootCell(cell->cluster)->name];
                for (auto child : cluster2cells.at(cell->cluster)) {
                    if (child != cell)
                        chain_size[cell->name]++;
                    Loc offset = ctx->getClusterOffset(child);
                    cell_locs[child->name].x = std::max(0, std::min(max_x, base.x + offset.x));
                    cell_locs[child->name].y = std::max(0, std::min(max_y, base.y + offset.y));
                }
            }
        }
    }

    // Run a function on all ports of a net - including the driver and all users
    template <typename Tf> void foreach_port(NetInfo *net, Tf func)
    {
        if (net->driver.cell != nullptr)
            func(net->driver, store_index<PortRef>());
        for (auto usr : net->users.enumerate())
            func(usr.value, usr.index);
    }

    double arc_weight = getenv("NPNR_HEAP_ARC_WEIGHT") ? atof(getenv("NPNR_HEAP_ARC_WEIGHT")) : 0.0;
    double arc_crit_min = getenv("NPNR_HEAP_ARC_CRIT") ? atof(getenv("NPNR_HEAP_ARC_CRIT")) : 0.5;
    // Build the system of equations for either X or Y
    void build_equations(EquationSystem<double> &es, bool yaxis, int iter = -1)
    {
        // Return the x or y position of a cell, depending on ydir
        auto cell_pos = [&](CellInfo *cell) { return yaxis ? cell_locs.at(cell->name).y : cell_locs.at(cell->name).x; };
        auto legal_pos = [&](CellInfo *cell) {
            return yaxis ? cell_locs.at(cell->name).legal_y : cell_locs.at(cell->name).legal_x;
        };

        es.reset();

        for (auto &net : ctx->nets) {
            NetInfo *ni = net.second.get();
            if (ni->driver.cell == nullptr)
                continue;
            if (ni->users.empty())
                continue;
            if (cell_locs.at(ni->driver.cell->name).global)
                continue;
            // Find the bounds of the net in this axis, and the ports that correspond to these bounds
            PortRef *lbport = nullptr, *ubport = nullptr;
            int lbpos = std::numeric_limits<int>::max(), ubpos = std::numeric_limits<int>::min();
            foreach_port(ni, [&](PortRef &port, store_index<PortRef> user_idx) {
                int pos = cell_pos(port.cell);
                if (pos < lbpos) {
                    lbpos = pos;
                    lbport = &port;
                }
                if (pos > ubpos) {
                    ubpos = pos;
                    ubport = &port;
                }
            });
            NPNR_ASSERT(lbport != nullptr);
            NPNR_ASSERT(ubport != nullptr);

            auto stamp_equation = [&](PortRef &var, PortRef &eqn, double weight) {
                if (eqn.cell->udata == dont_solve)
                    return;
                int row = eqn.cell->udata;
                int v_pos = cell_pos(var.cell);
                if (var.cell->udata != dont_solve) {
                    es.add_coeff(row, var.cell->udata, weight);
                } else {
                    es.add_rhs(row, -v_pos * weight);
                }
                if (var.cell->cluster != ClusterId()) {
                    Loc offset = ctx->getClusterOffset(var.cell);
                    es.add_rhs(row, -(yaxis ? offset.y : offset.x) * weight);
                }
            };

            // Add all relevant connections to the matrix
            foreach_port(ni, [&](PortRef &port, store_index<PortRef> user_idx) {
                int this_pos = cell_pos(port.cell);
                auto process_arc = [&](PortRef *other) {
                    if (other == &port)
                        return;
                    int o_pos = cell_pos(other->cell);
                    double weight = 1.0 / (ni->users.entries() *
                                           std::max<double>(1, (yaxis ? cfg.hpwl_scale_y : cfg.hpwl_scale_x) *
                                                                       std::abs(o_pos - this_pos)));

                    if (user_idx) {
                        weight *= (1.0 + cfg.timingWeight * std::pow(tmg.get_criticality(CellPortKey(port)),
                                                                     cfg.criticalityExponent));
                    }

                    // If cell 0 is not fixed, it will stamp +w on its equation and -w on the other end's equation,
                    // if the other end isn't fixed
                    stamp_equation(port, port, weight);
                    stamp_equation(port, *other, -weight);
                    stamp_equation(*other, *other, weight);
                    stamp_equation(*other, port, -weight);
                };
                process_arc(lbport);
                process_arc(ubport);
            });
            // Driver to critical sink, directly. The bound-to-bound terms above tie a pin only to the two
            // ends of its net and divide by the fanout, so on a net of many loads the distance from the
            // driver to the one sink that matters is hardly in the objective at all: a critical path's
            // cells could be placed zig-zag across the device at no cost. This term is a two-pin
            // connection driver-sink for each critical sink, weighted by its criticality and not
            // divided by the fanout. (NPNR_HEAP_ARC_WEIGHT: 0 or unset = off.)
            if (arc_weight > 0 && ni->users.entries() > 1) {
                PortRef &drv = ni->driver;
                int d_pos = cell_pos(drv.cell);
                for (auto &usr : ni->users) {
                    double crit = tmg.get_criticality(CellPortKey(usr));
                    if (crit < arc_crit_min)
                        continue;
                    int u_pos = cell_pos(usr.cell);
                    double weight = arc_weight * std::pow(crit, cfg.criticalityExponent) /
                                    std::max<double>(1, (yaxis ? cfg.hpwl_scale_y : cfg.hpwl_scale_x) *
                                                                std::abs(u_pos - d_pos));
                    stamp_equation(drv, drv, weight);
                    stamp_equation(drv, usr, -weight);
                    stamp_equation(usr, usr, weight);
                    stamp_equation(usr, drv, -weight);
                }
            }
        }
        if (iter != -1) {
            float alpha = cfg.alpha;
            for (size_t row = 0; row < solve_cells.size(); row++) {
                int l_pos = legal_pos(solve_cells.at(row));
                int c_pos = cell_pos(solve_cells.at(row));

                double weight =
                        alpha * iter /
                        std::max<double>(1, (yaxis ? cfg.hpwl_scale_y : cfg.hpwl_scale_x) * std::abs(l_pos - c_pos));
                // Add an arc from legalised to current position
                es.add_coeff(row, row, weight);
                es.add_rhs(row, weight * l_pos);
            }
        }
    }

    // Build the system of equations for either X or Y
    void solve_equations(EquationSystem<double> &es, bool yaxis)
    {
        // Return the x or y position of a cell, depending on ydir
        auto cell_pos = [&](CellInfo *cell) { return yaxis ? cell_locs.at(cell->name).y : cell_locs.at(cell->name).x; };
        std::vector<double> vals;
        std::transform(solve_cells.begin(), solve_cells.end(), std::back_inserter(vals), cell_pos);
        es.solve(vals, cfg.solverTolerance);
        for (size_t i = 0; i < vals.size(); i++)
            if (yaxis) {
                cell_locs.at(solve_cells.at(i)->name).rawy = vals.at(i);
                cell_locs.at(solve_cells.at(i)->name).y = std::min(max_y, std::max(0, int(vals.at(i))));
                if (solve_cells.at(i)->region != nullptr)
                    cell_locs.at(solve_cells.at(i)->name).y =
                            limit_to_reg(solve_cells.at(i)->region, cell_locs.at(solve_cells.at(i)->name).y, true);
            } else {
                cell_locs.at(solve_cells.at(i)->name).rawx = vals.at(i);
                cell_locs.at(solve_cells.at(i)->name).x = std::min(max_x, std::max(0, int(vals.at(i))));
                if (solve_cells.at(i)->region != nullptr)
                    cell_locs.at(solve_cells.at(i)->name).x =
                            limit_to_reg(solve_cells.at(i)->region, cell_locs.at(solve_cells.at(i)->name).x, false);
            }
    }

    // Compute HPWL
    wirelen_t total_hpwl()
    {
        wirelen_t hpwl = 0;
        for (auto &net : ctx->nets) {
            NetInfo *ni = net.second.get();
            if (ni->driver.cell == nullptr)
                continue;
            CellLocation &drvloc = cell_locs.at(ni->driver.cell->name);
            if (drvloc.global)
                continue;
            int xmin = drvloc.x, xmax = drvloc.x, ymin = drvloc.y, ymax = drvloc.y;
            for (auto &user : ni->users) {
                CellLocation &usrloc = cell_locs.at(user.cell->name);
                xmin = std::min(xmin, usrloc.x);
                xmax = std::max(xmax, usrloc.x);
                ymin = std::min(ymin, usrloc.y);
                ymax = std::max(ymax, usrloc.y);
            }
            hpwl += cfg.hpwl_scale_x * (xmax - xmin) + cfg.hpwl_scale_y * (ymax - ymin);
        }
        return hpwl;
    }

    // Strict placement legalisation, performed after the initial HeAP spreading
    void legalise_placement_strict()
    {
        StrictLegaliser legaliser(this);
        legaliser.run();
    }
    // Implementation of the cut-based spreading as described in the HeAP/SimPL papers

    template <typename T> T limit_to_reg(Region *reg, T val, bool dir)
    {
        if (reg == nullptr)
            return val;
        int limit_low = dir ? constraint_region_bounds[reg->name].y0 : constraint_region_bounds[reg->name].x0;
        int limit_high = dir ? constraint_region_bounds[reg->name].y1 : constraint_region_bounds[reg->name].x1;
        return std::max<T>(std::min<T>(val, limit_high), limit_low);
    }

    struct ChainExtent
    {
        int x0, y0, x1, y1;
    };

    struct SpreaderRegion
    {
        int id;
        int x0, y0, x1, y1;
        std::vector<int> cells, bels;
        // beta: per bucket (cfg.beta, or 1 for a bucket with its own density target)
        bool overused(const std::vector<float> &beta) const
        {
            for (size_t t = 0; t < cells.size(); t++) {
                if (bels.at(t) < 4) {
                    if (cells.at(t) > bels.at(t))
                        return true;
                } else {
                    if (cells.at(t) > beta.at(t) * bels.at(t))
                        return true;
                }
            }
            return false;
        }
    };

    class StrictLegaliser
    {
      public:
        StrictLegaliser(HeAPPlacer *p) : p(p), ctx(p->ctx) {};

        void run()
        {
            auto startt = std::chrono::high_resolution_clock::now();

            // Unbind all cells placed in this solution
            for (auto &cell : ctx->cells) {
                CellInfo *ci = cell.second.get();
                if (ci->bel != BelId() &&
                    (ci->udata != dont_solve ||
                     (ci->cluster != ClusterId() && ctx->getClusterRootCell(ci->cluster)->udata != dont_solve))) {
                    p->unbind_ctrl_set(ci->bel);
                    ctx->unbindBel(ci->bel);
                }
            }

            // At the moment we don't follow the full HeAP algorithm using cuts for legalisation, instead using
            // the simple greedy largest-macro-first approach.
            for (auto cell : p->solve_cells) {
                remaining.emplace(legalise_priority(cell), cell->name);
            }
            ripup_radius = 2;
            chain_ripup_radius = std::max(p->max_x, p->max_y); // only ripup chains as last resort
            total_iters = 0;
            total_iters_noreset = 0;
            while (!remaining.empty()) {
                auto top = remaining.top();
                remaining.pop();

                CellInfo *ci = ctx->cells.at(top.second).get();
                // Was now placed, ignore
                if (ci->bel != BelId())
                    continue;
                std::chrono::high_resolution_clock::time_point ci_startt;
                if (ctx->verbose)
                    ci_startt = std::chrono::high_resolution_clock::now();

                if (ctx->debug)
                    log_info("   Legalising %s (%s) priority=%d\n", top.second.c_str(ctx), ci->type.c_str(ctx),
                             top.first);

                legalise_cell(ci);

                if (ctx->verbose) {
                    auto ci_endt = std::chrono::high_resolution_clock::now();
                    p->time_per_cell_type[ci->type] += std::chrono::duration<float>(ci_endt - ci_startt).count();
                }
            }
            auto endt = std::chrono::high_resolution_clock::now();
            p->sl_time += std::chrono::duration<float>(endt - startt).count();
        }
        void legalise_cell(CellInfo *ci)
        {
            p->fast_bels.getBelsForCellType(ci->type, &fb);
            radius = 0;
            iter = 0;
            iter_at_radius = 0;
            total_iters_for_cell = 0;
            placed = false;
            bestBel = BelId();
            best_inp_len = std::numeric_limits<int>::max();

            total_iters++;
            total_iters_noreset++;
            if (total_iters > int(p->solve_cells.size())) {
                total_iters = 0;
                ripup_radius = std::min(std::max(p->max_x, p->max_y), ripup_radius * 2);
            }

            const int64_t budget = std::max<int64_t>(5000, int64_t(p->cfg.legaliseEffort) * int64_t(ctx->cells.size()));
            ++legalise_count[ci->name];
            if (total_iters_noreset > budget) {
                // Say what would not settle: the unplaced cells by type and
                // region, and the cells ripped up and re-legalised most often.
                dict<std::pair<IdString, IdString>, int> unplaced;
                for (auto cell : p->solve_cells) {
                    if (cell->bel != BelId())
                        continue;
                    const IdString region = cell->region ? cell->region->name : IdString();
                    // a cluster root stands for its whole cluster, which is unplaced with it
                    if (cell->cluster != ClusterId() && p->cluster2cells.count(cell->cluster)) {
                        for (auto member : p->cluster2cells.at(cell->cluster))
                            if (member->bel == BelId())
                                ++unplaced[{member->type, region}];
                    } else {
                        ++unplaced[{cell->type, region}];
                    }
                }
                log_info("Legaliser gave up after %lld legalisations, on '%s' (%s%s%s); unplaced:\n",
                         (long long)total_iters_noreset, ctx->nameOf(ci), ci->type.c_str(ctx),
                         ci->region ? ", region " : "", ci->region ? ci->region->name.c_str(ctx) : "");
                for (auto &u : unplaced)
                    log_info("    %6d %s%s%s\n", u.second, u.first.first.c_str(ctx), u.first.second != IdString() ? " in " : "",
                             u.first.second != IdString() ? u.first.second.c_str(ctx) : "");
                std::vector<std::pair<int, IdString>> churn;
                for (auto &lc : legalise_count)
                    churn.emplace_back(lc.second, lc.first);
                std::sort(churn.rbegin(), churn.rend());
                for (size_t i = 0; i < std::min<size_t>(10, churn.size()); ++i) {
                    const CellInfo *cc = ctx->cells.at(churn[i].second).get();
                    log_info("    legalised %d times: %s (%s%s%s)\n", churn[i].first, ctx->nameOf(cc), cc->type.c_str(ctx),
                             cc->region ? ", region " : "", cc->region ? cc->region->name.c_str(ctx) : "");
                }
                log_error("Unable to find legal placement for all cells, design is probably at utilisation limit.\n");
            }

            if (p->cfg.ff_bel_bucket != BelBucketId() && !p->cfg.disableCtrlSet) {
                // Try placing based on same control set in window first
                int32_t ctrl_set = -1;
                if (ci->cluster != ClusterId()) {
                    ctrl_set = p->get_cluster_control_set(ci->cluster);
                } else if (ctx->getBelBucketForCellType(ci->type) == p->cfg.ff_bel_bucket) {
                    ctrl_set = p->cfg.get_cell_control_set(ctx, ci);
                }
                if (ctrl_set != -1) {
                    int nonempty = 0;
                    int ctrl_set_radius = p->cfg.ctrl_set_max_radius.at(
                            std::min(p->iter, int(p->cfg.ctrl_set_max_radius.size()) - 1));
                    auto candidates =
                            p->find_control_set_candidates(p->cell_locs.at(ci->name).x, p->cell_locs.at(ci->name).y,
                                                           ctrl_set, ctrl_set_radius, nonempty);
                    // log_info("%s %d/%d %d (%d, %d)\n", ci->name.c_str(ctx), int(candidates.size()), nonempty,
                    // ctrl_set,
                    //    int(p->cell_locs.at(ci->name).x), int(p->cell_locs.at(ci->name).y));
                    for (auto loc : candidates) {

                        if (ci->cluster == ClusterId()) {
                            try_place_cell(ci, loc.x, loc.y, loc.z);
                        } else {
                            try_place_cluster(ci, loc.x, loc.y, loc.z);
                        }

                        if (placed) {
                            return;
                        }
                    }
                }
            }

            const int region_limit = in_a_region(ci) ? region_attempt_limit(ci) : 0;
            while (!placed) {
                if (region_limit > 0 && total_iters_for_cell > region_limit)
                    region_placement_failed(ci);
                if (p->cfg.cell_placement_timeout > 0 && total_iters_for_cell > p->cfg.cell_placement_timeout)
                    log_error("Unable to find legal placement for cell '%s' of type '%s' after %d attempts, check "
                              "constraints and "
                              "utilisation. Use `--placer-heap-cell-placement-timeout` to change the number of "
                              "attempts.\n",
                              ctx->nameOf(ci), ci->type.c_str(ctx), total_iters_for_cell);
                int nx, ny;
                std::tie(nx, ny) = pick_random_loc_for_cell(ci);

                iter++;
                iter_at_radius++;
                if (iter >= (10 * (radius + 1))) {
                    // No luck yet, increase radius
                    radius = std::min(std::max(p->max_x, p->max_y), radius + 1);
                    while (radius < std::max(p->max_x, p->max_y)) {
                        // Keep increasing the radius until it will actually increase the number of cells we are
                        // checking (e.g. BRAM and DSP will not be in all cols/rows), so we don't waste effort
                        for (int x = std::max(0, p->cell_locs.at(ci->name).x - radius);
                             x <= std::min(p->max_x, p->cell_locs.at(ci->name).x + radius); x++) {
                            if (x >= int(fb->size()))
                                break;
                            for (int y = std::max(0, p->cell_locs.at(ci->name).y - radius);
                                 y <= std::min(p->max_y, p->cell_locs.at(ci->name).y + radius); y++) {
                                if (y >= int(fb->at(x).size()))
                                    break;
                                if (fb->at(x).at(y).size() > 0)
                                    goto notempty;
                            }
                        }
                        radius = std::min(std::max(p->max_x, p->max_y), radius + 1);
                    }
                notempty:
                    iter_at_radius = 0;
                    iter = 0;
                }
                // If our randomly chosen cooridnate is out of bounds; or points to a tile with no relevant bels; ignore
                // it
                if (nx < 0 || nx > p->max_x)
                    continue;
                if (ny < 0 || ny > p->max_y)
                    continue;

                if (nx >= int(fb->size()))
                    continue;
                if (ny >= int(fb->at(nx).size()))
                    continue;
                if (fb->at(nx).at(ny).empty())
                    continue;

                // The number of attempts to find a location to try
                need_to_explore = 2 * radius;

                // If we have found at least one legal location; and made enough attempts; assume it's good enough and
                // finish
                if (iter_at_radius >= need_to_explore && bestBel != BelId()) {
                    CellInfo *bound = ctx->getBoundBelCell(bestBel);
                    if (bound != nullptr) {
                        p->unbind_ctrl_set(bound->bel);
                        ctx->unbindBel(bound->bel);
                        remaining.emplace(legalise_priority(bound), bound->name);
                    }
                    p->bind_ctrl_set(bestBel, ci->name);
                    ctx->bindBel(bestBel, ci, STRENGTH_WEAK);
                    placed = true;
                    Loc loc = ctx->getBelLocation(bestBel);
                    p->cell_locs[ci->name].x = loc.x;
                    p->cell_locs[ci->name].y = loc.y;
                    break;
                }

                if (ci->cluster == ClusterId()) {
                    try_place_cell(ci, nx, ny);
                } else {
                    try_place_cluster(ci, nx, ny);
                }

                total_iters_for_cell++;
            }
        }

      private:
        HeAPPlacer *p;
        Context *ctx;

        int ripup_radius, chain_ripup_radius, total_iters, total_iters_noreset;
        dict<IdString, int> legalise_count; // per cell, for the give-up report

        FastBels::FastBelsData *fb;

        int radius, iter, iter_at_radius, total_iters_for_cell, need_to_explore;
        bool placed;
        BelId bestBel;
        int best_inp_len;

        typedef decltype(CellInfo::udata) cell_udata_t;
        cell_udata_t dont_solve = std::numeric_limits<cell_udata_t>::max();
        std::priority_queue<std::pair<int, IdString>> remaining;

        static bool in_a_region(const CellInfo *cell) { return cell->region != nullptr && cell->region->constr_bels; }

        // Cells with a region constraint are legalised as if the unconstrained cells were not there: they come
        // first in the queue (largest macro first among them, as before), and an unconstrained cell never takes
        // the site of one (keeps_its_place).  A chain can take a site from single cells only, never from another
        // chain (unless cfg.chainRipup), and a constrained cell cannot leave its region: were the unconstrained
        // chains placed first, they could use up the carry columns of the region, and a constrained chain would
        // search it for ever.  The unconstrained cells have the rest of the device.  Nothing changes in a design
        // without regions.
        int legalise_priority(CellInfo *cell)
        {
            const int prio = p->chain_size[cell->name] * p->cfg.get_cell_legalisation_weight(ctx, cell);
            if (!in_a_region(cell))
                return prio;
            const int first = 1 << 28;
            return first + std::max(0, std::min(prio, first));
        }
        static bool keeps_its_place(const CellInfo *bound, const CellInfo *wants)
        {
            return in_a_region(bound) && !in_a_region(wants);
        }

        // A cell with a region constraint only ever looks at the tiles of its region, so its search is bounded:
        // enough attempts for the search radius to reach its maximum, and then for 64 looks at every tile of the
        // region that has bels for it.
        int region_attempt_limit(CellInfo *ci)
        {
            auto &r = p->constraint_region_bounds[ci->region->name];
            int64_t tiles = 0;
            for (int x = std::max(0, r.x0); x <= r.x1 && x < int(fb->size()); x++)
                for (int y = std::max(0, r.y0); y <= r.y1 && y < int(fb->at(x).size()); y++)
                    if (!fb->at(x).at(y).empty())
                        ++tiles;
            const int64_t max_radius = std::max(p->max_x, p->max_y);
            const int64_t limit = 5 * (max_radius + 2) * (max_radius + 2) + 64 * std::max<int64_t>(tiles, 16);
            return int(std::min<int64_t>(limit, std::numeric_limits<int>::max() - 1));
        }

        // No place in its region for a constrained cell: say what the region holds.
        [[noreturn]] void region_placement_failed(CellInfo *ci)
        {
            auto &r = p->constraint_region_bounds[ci->region->name];
            int sites = 0, free_sites = 0, by_region = 0, by_other_region = 0, by_unconstrained = 0, by_fixed = 0;
            for (int x = std::max(0, r.x0); x <= r.x1 && x < int(fb->size()); x++)
                for (int y = std::max(0, r.y0); y <= r.y1 && y < int(fb->at(x).size()); y++)
                    for (auto bel : fb->at(x).at(y)) {
                        if (!ci->testRegion(bel))
                            continue;
                        ++sites;
                        const CellInfo *bound = ctx->getBoundBelCell(bel);
                        if (bound == nullptr)
                            ++free_sites;
                        else if (bound->belStrength > STRENGTH_STRONG)
                            ++by_fixed;
                        else if (bound->region == ci->region)
                            ++by_region;
                        else if (bound->region != nullptr)
                            ++by_other_region;
                        else
                            ++by_unconstrained;
                    }
            // Where the whole cluster could go: root sites whose other bels exist inside the region (an arch may
            // allow a cluster on some of its bels only: an xc7 carry chain starts in the first slice of a tile),
            // and those of them where every bel is free now.
            int root_sites = sites, root_sites_free = free_sites;
            if (ci->cluster != ClusterId()) {
                root_sites = 0;
                root_sites_free = 0;
                for (int x = std::max(0, r.x0); x <= r.x1 && x < int(fb->size()); x++)
                    for (int y = std::max(0, r.y0); y <= r.y1 && y < int(fb->at(x).size()); y++)
                        for (auto bel : fb->at(x).at(y)) {
                            std::vector<std::pair<CellInfo *, BelId>> targets;
                            if (!ctx->getClusterPlacement(ci->cluster, bel, targets))
                                continue;
                            bool inside = true, all_free = true;
                            for (auto &target : targets) {
                                inside &= target.first->testRegion(target.second);
                                all_free &= ctx->getBoundBelCell(target.second) == nullptr;
                            }
                            if (!inside)
                                continue;
                            ++root_sites;
                            root_sites_free += all_free;
                        }
            }
            int same_type = 1, members = 1;
            if (ci->cluster != ClusterId() && p->cluster2cells.count(ci->cluster)) {
                same_type = 0;
                members = 0;
                for (auto member : p->cluster2cells.at(ci->cluster)) {
                    ++members;
                    if (member->type == ci->type)
                        ++same_type;
                }
            }
            int waiting = 0; // cells of this type and region that are not placed yet, this one included
            for (auto cell : p->solve_cells) {
                if (cell->region != ci->region || cell->type != ci->type)
                    continue;
                if (cell->cluster != ClusterId() && p->cluster2cells.count(cell->cluster)) {
                    for (auto member : p->cluster2cells.at(cell->cluster))
                        if (member->type == ci->type && member->bel == BelId())
                            ++waiting;
                } else if (cell->bel == BelId()) {
                    ++waiting;
                }
            }
            log_error("Unable to find legal placement for cell '%s' of type '%s' in its region '%s' (X%d..%d Y%d..%d) "
                      "after %d attempts.  Its cluster has %d cells, %d of them %s; %d %s cells of the region are "
                      "not placed yet.  The region has %d %s sites: %d free, %d occupied by cells of this region, "
                      "%d by cells of another region, %d by unconstrained cells, %d by fixed cells.  The whole "
                      "cluster fits inside the region from %d of them, and at %d of those all its bels are free "
                      "(the other cells of those tiles must still be legal beside it).\n",
                      ctx->nameOf(ci), ci->type.c_str(ctx), ci->region->name.c_str(ctx), r.x0, r.x1, r.y0, r.y1,
                      total_iters_for_cell, members, same_type, ci->type.c_str(ctx), waiting, ci->type.c_str(ctx),
                      sites, ci->type.c_str(ctx), free_sites, by_region, by_other_region, by_unconstrained, by_fixed,
                      root_sites, root_sites_free);
        }

        std::pair<int, int> pick_random_loc_for_cell(CellInfo *ci)
        {
            // Determine a search radius around the solver location (which increases over time) that is clamped to
            // the region constraint for the cell (if applicable)
            int x0 = std::max(p->cell_locs.at(ci->name).x - radius, 0);
            int y0 = std::max(p->cell_locs.at(ci->name).y - radius, 0);
            int x1 = p->cell_locs.at(ci->name).x + radius;
            int y1 = p->cell_locs.at(ci->name).y + radius;

            if (ci->region != nullptr) {
                auto &r = p->constraint_region_bounds[ci->region->name];
                // Clamp search box to a region
                x0 = std::max(x0, r.x0);
                y0 = std::max(y0, r.y0);
                x1 = std::min(x1, r.x1);
                y1 = std::min(y1, r.y1);
                if (x0 > x1)
                    std::swap(x0, x1);
                if (y0 > y1)
                    std::swap(y0, y1);
            }

            // Pick a random X and Y location within our search radius / search box
            int nx = ctx->rng(x1 - x0 + 1) + x0;
            int ny = ctx->rng(y1 - y0 + 1) + y0;
            return std::make_pair(nx, ny);
        }

        void try_place_cell(CellInfo *ci, int nx, int ny, int ctrl_set_group = -1)
        {
            for (auto sz : fb->at(nx).at(ny)) {
                // Look through all bels in this tile; checking region constraint if applicable
                if (!ci->testRegion(sz))
                    continue;
                if (ctrl_set_group != -1 && p->z_to_ctrl_set.at(ctx->getBelLocation(sz).z) != ctrl_set_group)
                    continue;
                if (ctrl_set_group == -1 && !p->test_ctrl_set(sz, ci->name))
                    continue;
                // Prefer available bels; unless we are dealing with a wide radius (e.g. difficult control sets)
                // or occasionally trigger a tiebreaker
                if (ctx->checkBelAvail(sz) ||
                    (ctrl_set_group == -1 && (radius > ripup_radius || ctx->rng(20000) < 10))) {
                    CellInfo *bound = ctx->getBoundBelCell(sz);
                    if (bound != nullptr) {
                        // Only rip up cells without constraints
                        if (bound->cluster != ClusterId() || bound->belStrength > STRENGTH_WEAK)
                            continue;
                        if (keeps_its_place(bound, ci))
                            continue;
                        ctx->unbindBel(bound->bel);
                    }
                    // Provisionally bind the bel
                    ctx->bindBel(sz, ci, STRENGTH_WEAK);
                    if (!ctx->isBelLocationValid(sz)) {
                        // New location is not legal; unbind the cell (and rebind the cell we ripped up if
                        // applicable)
                        ctx->unbindBel(sz);
                        if (bound != nullptr) {
                            ctx->bindBel(sz, bound, STRENGTH_WEAK);
                        }
                    } else if (ctrl_set_group == -1 && iter_at_radius < need_to_explore) {
                        // It's legal, but we haven't tried enough locations yet
                        ctx->unbindBel(sz);
                        if (bound != nullptr) {
                            ctx->bindBel(sz, bound, STRENGTH_WEAK);
                        }
                        int input_len = 0;
                        // Compute a fast input wirelength metric at this bel; and save if better than our last
                        // try
                        for (auto &port : ci->ports) {
                            auto &pi = port.second;
                            if (pi.type != PORT_IN || pi.net == nullptr || pi.net->driver.cell == nullptr)
                                continue;
                            CellInfo *drv = pi.net->driver.cell;
                            auto drv_loc = p->cell_locs.find(drv->name);
                            if (drv_loc == p->cell_locs.end())
                                continue;
                            if (drv_loc->second.global)
                                continue;
                            input_len += std::abs(drv_loc->second.x - nx) + std::abs(drv_loc->second.y - ny);
                        }
                        if (input_len < best_inp_len) {
                            best_inp_len = input_len;
                            bestBel = sz;
                        }
                        break;
                    } else {
                        // It's legal, and we've tried enough. Finish.
                        if (bound != nullptr) {
                            p->unbind_ctrl_set(sz);
                            remaining.emplace(legalise_priority(bound), bound->name);
                        }
                        Loc loc = ctx->getBelLocation(sz);
                        p->bind_ctrl_set(sz, ci->name);
                        p->cell_locs[ci->name].x = loc.x;
                        p->cell_locs[ci->name].y = loc.y;
                        placed = true;
                        break;
                    }
                }
            }
        }

        void try_place_cluster(CellInfo *ci, int nx, int ny, int ctrl_set_group = -1)
        {
            // We do have relative constraints
            for (auto sz : fb->at(nx).at(ny)) {
                // List of cells and their destination
                std::vector<std::pair<CellInfo *, BelId>> targets;
                // List of bels we placed things at; and the cell that was there before if applicable
                dict<BelId, CellInfo *> moves_made;

                if (!ctx->getClusterPlacement(ci->cluster, sz, targets))
                    continue;

                bool ctrl_set_match = false;

                for (auto &target : targets) {
                    // Check it satisfies the region constraint if applicable
                    if (!target.first->testRegion(target.second))
                        goto fail;
                    if (ctrl_set_group != -1 && ctx->getBelBucketForBel(target.second) == p->cfg.ff_bel_bucket &&
                        p->z_to_ctrl_set.at(ctx->getBelLocation(target.second).z) == ctrl_set_group)
                        ctrl_set_match = true;
                    CellInfo *bound = ctx->getBoundBelCell(target.second);
                    // Chains cannot overlap; so if we have to ripup a cell make sure it isn't part of a chain
                    if (bound != nullptr) {
                        if (ctrl_set_group != -1)
                            goto fail;
                        if (bound->belStrength > (p->cfg.chainRipup ? STRENGTH_STRONG : STRENGTH_WEAK))
                            goto fail;
                        if (bound->cluster != ClusterId() && (!p->cfg.chainRipup || radius < chain_ripup_radius))
                            goto fail;
                        if (keeps_its_place(bound, ci))
                            goto fail;
                    }
                }

                if (ctrl_set_group != -1 && !ctrl_set_match)
                    goto fail;

                // Actually perform the move; keeping track of the moves we make so we can revert them if needed
                for (auto &target : targets) {
                    CellInfo *bound = ctx->getBoundBelCell(target.second);
                    if (bound != nullptr) {
                        if (bound->cluster != ClusterId()) {
                            for (auto cell : p->cluster2cells[bound->cluster]) {
                                if (cell->bel != BelId()) {
                                    moves_made[cell->bel] = cell;
                                    ctx->unbindBel(cell->bel);
                                }
                            }
                        } else {
                            ctx->unbindBel(target.second);
                        }
                    }
                    ctx->bindBel(target.second, target.first, STRENGTH_STRONG);
                    moves_made[target.second] = bound;
                }
                // Check that the move we have made is legal
                for (auto &move : moves_made) {
                    if (!ctx->isBelLocationValid(move.first))
                        goto fail;
                }

                if (false) {
                fail:
                    // If the move turned out to be illegal; revert all the moves we made
                    for (auto &move : moves_made) {
                        if (ctx->getBoundBelCell(move.first)) {
                            ctx->unbindBel(move.first);
                        }
                        if (move.second != nullptr) {
                            ctx->bindBel(move.first, move.second, STRENGTH_WEAK);
                        }
                    }
                    continue;
                }
                for (auto &move : moves_made) {
                    if (move.second)
                        p->unbind_ctrl_set(move.first);
                }
                for (auto &target : targets) {
                    Loc loc = ctx->getBelLocation(target.second);
                    p->cell_locs[target.first->name].x = loc.x;
                    p->cell_locs[target.first->name].y = loc.y;
                    p->bind_ctrl_set(target.second, target.first->name);
                    // log_info("%s %d %d %d\n", target.first->name.c_str(ctx), loc.x, loc.y, loc.z);
                }
                for (auto &move : moves_made) {
                    // Where we have ripped up cells; add them to the queue
                    if (move.second != nullptr && (move.second->cluster == ClusterId() ||
                                                   ctx->getClusterRootCell(move.second->cluster) == move.second))
                        remaining.emplace(legalise_priority(move.second), move.second->name);
                }

                placed = true;
                break;
            }
        }
    };

    class CutSpreader
    {
      public:
        CutSpreader(HeAPPlacer *p, const pool<BelBucketId> &buckets) : p(p), ctx(p->ctx), buckets(buckets)
        {
            // Get fast BELs data for all buckets being Cut/Spread.
            size_t idx = 0;
            for (BelBucketId bucket : buckets) {
                type_index[bucket] = idx;
                FastBels::FastBelsData *fast_bels;
                p->fast_bels.getBelsForBelBucket(bucket, &fast_bels);
                fb.push_back(fast_bels);
                cap_share.push_back(p->cfg.get_spread_capacity ? p->cfg.get_spread_capacity(ctx, bucket) : 0.0f);
                ++idx;
                NPNR_ASSERT(fb.size() == idx);
            }
        }
        static int seq;
        void run()
        {
            auto startt = std::chrono::high_resolution_clock::now();
            init();
            init_congestion();
            find_overused_regions();
            for (auto &r : regions) {
                if (merged_regions.count(r.id))
                    continue;
#if 0
                log_info("%s (%d, %d) |_> (%d, %d) %d/%d\n", beltype.c_str(ctx), r.x0, r.y0, r.x1, r.y1, r.cells,
                         r.bels);
#endif
            }
            expand_regions();
            std::queue<std::pair<int, bool>> workqueue;
#if 0
            std::vector<std::pair<double, double>> orig;
            if (ctx->debug)
                for (auto c : p->solve_cells)
                    orig.emplace_back(p->cell_locs[c->name].rawx, p->cell_locs[c->name].rawy);
#endif
            for (auto &r : regions) {
                if (merged_regions.count(r.id))
                    continue;
#if 0
                for (auto t : sorted(beltype)) {
                    log_info("%s (%d, %d) |_> (%d, %d) %d/%d\n", t.c_str(ctx), r.x0, r.y0, r.x1, r.y1,
                             r.cells.at(type_index.at(t)), r.bels.at(type_index.at(t)));
                }

#endif
                workqueue.emplace(r.id, false);
            }
            while (!workqueue.empty()) {
                auto front = workqueue.front();
                workqueue.pop();
                auto &r = regions.at(front.first);
                if (std::all_of(r.cells.begin(), r.cells.end(), [](int x) { return x == 0; }))
                    continue;
                auto res = cut_region(r, front.second);
                if (res) {
                    workqueue.emplace(res->first, !front.second);
                    workqueue.emplace(res->second, !front.second);
                } else {
                    // Try the other dir, in case stuck in one direction only
                    auto res2 = cut_region(r, !front.second);
                    if (res2) {
                        workqueue.emplace(res2->first, front.second);
                        workqueue.emplace(res2->second, front.second);
                    }
                }
            }
#if 0
            if (ctx->debug) {
                std::ofstream sp("spread" + std::to_string(seq) + ".csv");
                for (size_t i = 0; i < p->solve_cells.size(); i++) {
                    auto &c = p->solve_cells.at(i);
                    if (c->type != beltype)
                        continue;
                    sp << orig.at(i).first << "," << orig.at(i).second << "," << p->cell_locs[c->name].rawx << "," << p->cell_locs[c->name].rawy << std::endl;
                }
                std::ofstream oc("cells" + std::to_string(seq) + ".csv");
                for (size_t y = 0; y <= p->max_y; y++) {
                    for (size_t x = 0; x <= p->max_x; x++) {
                        oc << cells_at_location.at(x).at(y).size() << ", ";
                    }
                    oc << std::endl;
                }
                ++seq;
            }
#endif
            auto endt = std::chrono::high_resolution_clock::now();
            p->cl_time += std::chrono::duration<float>(endt - startt).count();
        }

      private:
        HeAPPlacer *p;
        Context *ctx;
        pool<BelBucketId> buckets;
        dict<BelBucketId, size_t> type_index;
        std::vector<std::vector<std::vector<int>>> occupancy;
        std::vector<std::vector<std::vector<int>>> fixed_occupancy;
        // Congestion-driven spreading: per-tile RUDY (normalised to ~1.0 mean).
        std::vector<std::vector<float>> congestion;
        bool cong_on = false;
        float cong_w = 0.0f;

        std::vector<std::vector<int>> groups;
        std::vector<std::vector<ChainExtent>> chaines;
        std::map<IdString, ChainExtent> cell_extents;

        std::vector<std::vector<std::vector<std::vector<BelId>>> *> fb;
        // cfg.get_spread_capacity per bucket (type index); <= 0: none
        std::vector<float> cap_share;

        std::vector<SpreaderRegion> regions;
        pool<int> merged_regions;
        // Cells at a location, sorted by real (not integer) x and y
        std::vector<std::vector<std::vector<CellInfo *>>> cells_at_location;

        int occ_at(int x, int y, int type) { return occupancy.at(x).at(y).at(type); }

        int bels_at(int x, int y, int type)
        {
            if (x >= int(fb.at(type)->size()) || y >= int(fb.at(type)->at(x).size()))
                return 0;
            const int all = int(fb.at(type)->at(x).at(y).size());
            const int fixed = fixed_occupancy.at(x).at(y).at(type);
            int raw = std::max(0, all - fixed);
            // A density target for this bucket: the tile offers that share of its bels, less the cells that are
            // fixed here for this pass (the LUTs of a carry chain move with their CARRY4, another bucket): the
            // target is on everything in the tile.  The fraction is rounded up in a fixed pattern of tiles (a hash
            // of x and y), so the mean capacity is the target.
            const float share = cap_share.at(type);
            if (share > 0.0f && all > 0) {
                const float want = all * share;
                const int whole = int(std::floor(want));
                const unsigned h = (unsigned(x) * 73856093u) ^ (unsigned(y) * 19349663u);
                const float dither = float((h >> 3) & 0xFF) / 256.0f;
                raw = std::max(0, std::min(all, whole + (dither < want - whole ? 1 : 0)) - fixed);
            }
            // In congested tiles, tell the spreader there is LESS room than
            // there really is, so it pushes cells out.  Only above-average
            // congestion bites, and the reduction is bounded (never below half)
            // so the strict legaliser -- which uses the REAL capacity -- can
            // still pack what remains.  The spreader only decides WHERE cells
            // want to be; final legality is unaffected.
            const bool congestion_map_usable = cong_on && !congestion.empty();
            const bool tile_can_be_penalised = congestion_map_usable && raw > 0;
            if (tile_can_be_penalised) {
                const float tile_congestion = congestion.at(x).at(y);
                const bool denser_than_typical = tile_congestion > 1.0f;
                if (denser_than_typical) {
                    const float unclamped = 1.0f / (1.0f + cong_w * (tile_congestion - 1.0f));
                    const float factor = std::max(0.5f, unclamped);
                    raw = std::max(1, int(std::floor(raw * factor)));
                }
            }
            return raw;
        }

        // RUDY-style congestion from the current placement: each net spreads its
        // wire density (HPWL / bounding-box area) over the tiles its box covers.
        // No routing -- a placement-domain estimate, cheap enough to run before
        // every spread.  Normalised so the MEDIAN tile that any net crosses
        // reads 1.0.
        void init_congestion()
        {
            cong_on = p->cfg.congestionSpread;
            cong_w = p->cfg.congestionWeight;
            if (!cong_on)
                return;
            int W = p->max_x + 1, H = p->max_y + 1;
            congestion.assign(W, std::vector<float>(H, 0.0f));
            auto loc = [&](CellInfo *c, int &x, int &y) -> bool {
                if (c == nullptr)
                    return false;
                auto it = p->cell_locs.find(c->name);
                const bool cell_has_location = it != p->cell_locs.end();
                if (!cell_has_location)
                    return false;
                // Locked and pseudo cells keep the location of a bel that
                // build_fast_bels never saw (it skips bound bels), so they are
                // not bounded by max_x/max_y the way solved cells are.
                x = std::max(0, std::min(p->max_x, it->second.x));
                y = std::max(0, std::min(p->max_y, it->second.y));
                return true;
            };
            for (auto &net_pair : ctx->nets) {
                NetInfo *ni = net_pair.second.get();
                int minx = W, miny = H, maxx = -1, maxy = -1, cx, cy;
                if (loc(ni->driver.cell, cx, cy)) {
                    minx = std::min(minx, cx); maxx = std::max(maxx, cx);
                    miny = std::min(miny, cy); maxy = std::max(maxy, cy);
                }
                for (auto &usr : ni->users) {
                    if (loc(usr.cell, cx, cy)) {
                        minx = std::min(minx, cx); maxx = std::max(maxx, cx);
                        miny = std::min(miny, cy); maxy = std::max(maxy, cy);
                    }
                }
                const bool net_has_placed_pins = maxx >= minx && maxy >= miny;
                if (!net_has_placed_pins)
                    continue;
                int bw = maxx - minx, bh = maxy - miny;
                double area = double(bw + 1) * double(bh + 1);
                double dens = double(bw + bh) / area; // wires per tile the net demands
                for (int x = minx; x <= maxx; x++)
                    for (int y = miny; y <= maxy; y++)
                        congestion.at(x).at(y) += float(dens);
            }
            // Normalise by the MEDIAN over the tiles some net crosses.  The
            // mean over every tile drives the divisor to near zero in a sparse
            // design and every used tile reads as wildly "hot" (johnson peaked
            // at 1574x); the mean over crossed tiles is dragged up by the RUDY
            // power law -- a few tiles the whole design crosses read thousands
            // of times typical -- and then almost nothing reads "hot".  The
            // median keeps "above 1.0" meaning denser than typical.  Note this
            // is a RELATIVE measure: about half of the crossed tiles are above
            // it whether or not the design is congested at all.
            std::vector<float> crossed;
            for (int x = 0; x < W; x++)
                for (int y = 0; y < H; y++) {
                    const bool some_net_crosses_tile = congestion.at(x).at(y) > 0.0f;
                    if (some_net_crosses_tile)
                        crossed.push_back(congestion.at(x).at(y));
                }
            float median = 1.0f;
            if (!crossed.empty()) {
                std::nth_element(crossed.begin(), crossed.begin() + crossed.size() / 2, crossed.end());
                median = crossed.at(crossed.size() / 2);
            }
            const bool median_unusable = !(median > 0.0f);
            if (median_unusable)
                median = 1.0f;
            float peak = 0;
            int hot = 0;
            for (int x = 0; x < W; x++)
                for (int y = 0; y < H; y++) {
                    congestion.at(x).at(y) /= median;
                    peak = std::max(peak, congestion.at(x).at(y));
                    const bool denser_than_typical = congestion.at(x).at(y) > 1.0f;
                    if (denser_than_typical)
                        ++hot;
                }
            log_info("    congestion-spread: RUDY map built, peak %.1fx median, %d hot tiles (weight %.2f)\n", peak, hot, cong_w);
        }

        bool is_cell_fixed(const CellInfo &cell) const
        {
            return buckets.count(ctx->getBelBucketForCellType(cell.type)) == 0;
        }

        size_t cell_index(const CellInfo &cell) const { return type_index.at(ctx->getBelBucketForCellType(cell.type)); }

        void init()
        {
            occupancy.resize(p->max_x + 1,
                             std::vector<std::vector<int>>(p->max_y + 1, std::vector<int>(buckets.size(), 0)));
            fixed_occupancy.resize(p->max_x + 1,
                                   std::vector<std::vector<int>>(p->max_y + 1, std::vector<int>(buckets.size(), 0)));
            groups.resize(p->max_x + 1, std::vector<int>(p->max_y + 1, -1));
            chaines.resize(p->max_x + 1, std::vector<ChainExtent>(p->max_y + 1));
            cells_at_location.resize(p->max_x + 1, std::vector<std::vector<CellInfo *>>(p->max_y + 1));
            for (int x = 0; x <= p->max_x; x++)
                for (int y = 0; y <= p->max_y; y++) {
                    for (int t = 0; t < int(buckets.size()); t++) {
                        occupancy.at(x).at(y).at(t) = 0;
                    }
                    groups.at(x).at(y) = -1;
                    chaines.at(x).at(y) = {x, y, x, y};
                }

            auto set_chain_ext = [&](IdString cell, int x, int y) {
                if (!cell_extents.count(cell))
                    cell_extents[cell] = {x, y, x, y};
                else {
                    cell_extents[cell].x0 = std::min(cell_extents[cell].x0, x);
                    cell_extents[cell].y0 = std::min(cell_extents[cell].y0, y);
                    cell_extents[cell].x1 = std::max(cell_extents[cell].x1, x);
                    cell_extents[cell].y1 = std::max(cell_extents[cell].y1, y);
                }
            };

            for (auto &cell_loc : p->cell_locs) {
                IdString cell_name = cell_loc.first;
                const CellInfo &cell = *ctx->cells.at(cell_name);
                const CellLocation &loc = cell_loc.second;
                if (is_cell_fixed(cell)) {
                    continue;
                }

                if (cell.belStrength > STRENGTH_STRONG) {
                    continue;
                }
                if (cell.cluster != ClusterId() && is_cell_fixed(*ctx->getClusterRootCell(cell.cluster))) {
                    fixed_occupancy.at(cell_loc.second.x).at(cell_loc.second.y).at(cell_index(cell))++;
                } else {
                    occupancy.at(cell_loc.second.x).at(cell_loc.second.y).at(cell_index(cell))++;
                }

                // Compute ultimate extent of each chain root
                if (cell.cluster != ClusterId()) {
                    set_chain_ext(ctx->getClusterRootCell(cell.cluster)->name, loc.x, loc.y);
                }
            }

            for (auto &cell_loc : p->cell_locs) {
                IdString cell_name = cell_loc.first;
                const CellInfo &cell = *ctx->cells.at(cell_name);
                const CellLocation &loc = cell_loc.second;
                if (is_cell_fixed(cell)) {
                    continue;
                }

                if (cell.belStrength > STRENGTH_STRONG) {
                    continue;
                }

                // Transfer chain extents to the actual chains structure
                ChainExtent *ce = nullptr;
                if (cell.cluster != ClusterId()) {
                    ce = &(cell_extents.at(ctx->getClusterRootCell(cell.cluster)->name));
                }

                if (ce) {
                    auto &lce = chaines.at(loc.x).at(loc.y);
                    lce.x0 = std::min(lce.x0, ce->x0);
                    lce.y0 = std::min(lce.y0, ce->y0);
                    lce.x1 = std::max(lce.x1, ce->x1);
                    lce.y1 = std::max(lce.y1, ce->y1);
                }
            }

            for (auto cell : p->solve_cells) {
                if (is_cell_fixed(*cell)) {
                    continue;
                }

                cells_at_location.at(p->cell_locs.at(cell->name).x).at(p->cell_locs.at(cell->name).y).push_back(cell);
            }
        }

        void merge_regions(SpreaderRegion &merged, SpreaderRegion &mergee)
        {
            // Prevent grow_region from recursing while doing this
            for (int x = mergee.x0; x <= mergee.x1; x++) {
                for (int y = mergee.y0; y <= mergee.y1; y++) {
                    // log_info("%d %d\n", groups.at(x).at(y), mergee.id);
                    NPNR_ASSERT(groups.at(x).at(y) == mergee.id);
                    groups.at(x).at(y) = merged.id;
                    for (size_t t = 0; t < buckets.size(); t++) {
                        merged.cells.at(t) += occ_at(x, y, t);
                        merged.bels.at(t) += bels_at(x, y, t);
                    }
                }
            }

            merged_regions.insert(mergee.id);
            grow_region(merged, mergee.x0, mergee.y0, mergee.x1, mergee.y1);
        }

        void grow_region(SpreaderRegion &r, int x0, int y0, int x1, int y1, bool init = false)
        {
            // log_info("growing to (%d, %d) |_> (%d, %d)\n", x0, y0, x1, y1);
            if ((x0 >= r.x0 && y0 >= r.y0 && x1 <= r.x1 && y1 <= r.y1) || init)
                return;
            int old_x0 = r.x0 + (init ? 1 : 0), old_y0 = r.y0, old_x1 = r.x1, old_y1 = r.y1;
            r.x0 = std::min(r.x0, x0);
            r.y0 = std::min(r.y0, y0);
            r.x1 = std::max(r.x1, x1);
            r.y1 = std::max(r.y1, y1);

            auto process_location = [&](int x, int y) {
                // Merge with any overlapping regions
                if (groups.at(x).at(y) == -1) {
                    for (size_t t = 0; t < buckets.size(); t++) {
                        r.bels.at(t) += bels_at(x, y, t);
                        r.cells.at(t) += occ_at(x, y, t);
                    }
                }

                if (groups.at(x).at(y) != -1 && groups.at(x).at(y) != r.id)
                    merge_regions(r, regions.at(groups.at(x).at(y)));
                groups.at(x).at(y) = r.id;
                // Grow to cover any chains
                auto &chaine = chaines.at(x).at(y);
                grow_region(r, chaine.x0, chaine.y0, chaine.x1, chaine.y1);
            };
            for (int x = r.x0; x < old_x0; x++)
                for (int y = r.y0; y <= r.y1; y++)
                    process_location(x, y);
            for (int x = old_x1 + 1; x <= x1; x++)
                for (int y = r.y0; y <= r.y1; y++)
                    process_location(x, y);
            for (int y = r.y0; y < old_y0; y++)
                for (int x = r.x0; x <= r.x1; x++)
                    process_location(x, y);
            for (int y = old_y1 + 1; y <= r.y1; y++)
                for (int x = r.x0; x <= r.x1; x++)
                    process_location(x, y);
        }

        void find_overused_regions()
        {
            for (int x = 0; x <= p->max_x; x++)
                for (int y = 0; y <= p->max_y; y++) {
                    // Either already in a group, or not overutilised. Ignore
                    if (groups.at(x).at(y) != -1)
                        continue;
                    bool overutilised = false;
                    for (size_t t = 0; t < buckets.size(); t++) {
                        if (occ_at(x, y, t) > bels_at(x, y, t)) {
                            overutilised = true;
                            break;
                        }
                    }

                    if (!overutilised)
                        continue;
                    // log_info("%d %d %d\n", x, y, occ_at(x, y));
                    int id = int(regions.size());
                    groups.at(x).at(y) = id;
                    SpreaderRegion reg;
                    reg.id = id;
                    reg.x0 = reg.x1 = x;
                    reg.y0 = reg.y1 = y;
                    for (size_t t = 0; t < buckets.size(); t++) {
                        reg.bels.push_back(bels_at(x, y, t));
                        reg.cells.push_back(occ_at(x, y, t));
                    }
                    // Make sure we cover carries, etc
                    grow_region(reg, reg.x0, reg.y0, reg.x1, reg.y1, true);

                    bool expanded = true;
                    while (expanded) {
                        expanded = false;
                        // Keep trying expansion in x and y, until we find no over-occupancy cells
                        // or hit grouped cells

                        // First try expanding in x
                        if (reg.x1 < p->max_x) {
                            bool over_occ_x = false;
                            for (int y1 = reg.y0; y1 <= reg.y1; y1++) {
                                for (size_t t = 0; t < buckets.size(); t++) {
                                    if (occ_at(reg.x1 + 1, y1, t) > bels_at(reg.x1 + 1, y1, t)) {
                                        over_occ_x = true;
                                        break;
                                    }
                                }
                            }
                            if (over_occ_x) {
                                expanded = true;
                                grow_region(reg, reg.x0, reg.y0, reg.x1 + 1, reg.y1);
                            }
                        }

                        if (reg.y1 < p->max_y) {
                            bool over_occ_y = false;
                            for (int x1 = reg.x0; x1 <= reg.x1; x1++) {
                                for (size_t t = 0; t < buckets.size(); t++) {
                                    if (occ_at(x1, reg.y1 + 1, t) > bels_at(x1, reg.y1 + 1, t)) {
                                        over_occ_y = true;
                                        break;
                                    }
                                }
                            }
                            if (over_occ_y) {
                                expanded = true;
                                grow_region(reg, reg.x0, reg.y0, reg.x1, reg.y1 + 1);
                            }
                        }
                    }
                    regions.push_back(reg);
                }
        }

        void expand_regions()
        {
            std::queue<int> overu_regions;
            std::vector<float> beta(buckets.size(), p->cfg.beta);
            for (size_t t = 0; t < beta.size(); t++)
                if (cap_share.at(t) > 0.0f)
                    beta.at(t) = 1.0f;
            for (auto &r : regions) {
                if (!merged_regions.count(r.id) && r.overused(beta))
                    overu_regions.push(r.id);
            }
            while (!overu_regions.empty()) {
                int rid = overu_regions.front();
                overu_regions.pop();
                if (merged_regions.count(rid))
                    continue;
                auto &reg = regions.at(rid);
                while (reg.overused(beta)) {
                    bool changed = false;
                    for (int j = 0; j < p->cfg.spread_scale_x; j++) {
                        if (reg.x0 > 0) {
                            grow_region(reg, reg.x0 - 1, reg.y0, reg.x1, reg.y1);
                            changed = true;
                            if (!reg.overused(beta))
                                break;
                        }
                        if (reg.x1 < p->max_x) {
                            grow_region(reg, reg.x0, reg.y0, reg.x1 + 1, reg.y1);
                            changed = true;
                            if (!reg.overused(beta))
                                break;
                        }
                    }
                    for (int j = 0; j < p->cfg.spread_scale_y; j++) {
                        if (reg.y0 > 0) {
                            grow_region(reg, reg.x0, reg.y0 - 1, reg.x1, reg.y1);
                            changed = true;
                            if (!reg.overused(beta))
                                break;
                        }
                        if (reg.y1 < p->max_y) {
                            grow_region(reg, reg.x0, reg.y0, reg.x1, reg.y1 + 1);
                            changed = true;
                            if (!reg.overused(beta))
                                break;
                        }
                    }
                    if (!changed) {
                        for (auto bucket : buckets) {
                            // A density target is not a limit: where even the whole device is short of it (cells
                            // fixed for this pass can use up a tile's share), spread as evenly as the cuts manage.
                            if (cap_share.at(type_index.at(bucket)) > 0.0f)
                                continue;
                            if (reg.cells > reg.bels) {
                                IdString bucket_name = ctx->getBelBucketName(bucket);
                                log_error("Failed to expand region (%d, %d) |_> (%d, %d) of %d %ss\n", reg.x0, reg.y0,
                                          reg.x1, reg.y1, reg.cells.at(type_index.at(bucket)), bucket_name.c_str(ctx));
                            }
                        }
                        break;
                    }
                }
            }
        }

        // Implementation of the recursive cut-based spreading as described in the HeAP paper
        // Note we use "left" to mean "-x/-y" depending on dir and "right" to mean "+x/+y" depending on dir

        std::vector<CellInfo *> cut_cells;

        boost::optional<std::pair<int, int>> cut_region(SpreaderRegion &r, bool dir)
        {
            cut_cells.clear();
            auto &cal = cells_at_location;
            int total_cells = 0;
            for (int x = r.x0; x <= r.x1; x++) {
                for (int y = r.y0; y <= r.y1; y++) {
                    std::copy(cal.at(x).at(y).begin(), cal.at(x).at(y).end(), std::back_inserter(cut_cells));
                }
            }
            for (auto &cell : cut_cells) {
                total_cells += p->chain_size.count(cell->name) ? p->chain_size.at(cell->name) : 1;
            }
            std::sort(cut_cells.begin(), cut_cells.end(), [&](const CellInfo *a, const CellInfo *b) {
                return dir ? (p->cell_locs.at(a->name).rawy < p->cell_locs.at(b->name).rawy)
                           : (p->cell_locs.at(a->name).rawx < p->cell_locs.at(b->name).rawx);
            });

            if (cut_cells.size() < 2)
                return {};
            // Find the cells midpoint, counting chains in terms of their total size - making the initial source cut
            int pivot_cells = 0;
            int pivot = 0;
            for (auto &cell : cut_cells) {
                pivot_cells += p->chain_size.count(cell->name) ? p->chain_size.at(cell->name) : 1;
                if (pivot_cells >= total_cells / 2)
                    break;
                pivot++;
            }
            if (pivot >= int(cut_cells.size())) {
                pivot = int(cut_cells.size()) - 1;
            }
            // log_info("orig pivot %d/%d lc %d rc %d\n", pivot, int(cut_cells.size()), pivot_cells, total_cells -
            // pivot_cells);

            // Find the clearance required either side of the pivot
            int clearance_l = 0, clearance_r = 0;
            for (size_t i = 0; i < cut_cells.size(); i++) {
                int size;
                if (cell_extents.count(cut_cells.at(i)->name)) {
                    auto &ce = cell_extents.at(cut_cells.at(i)->name);
                    size = dir ? (ce.y1 - ce.y0 + 1) : (ce.x1 - ce.x0 + 1);
                } else {
                    size = 1;
                }
                if (int(i) < pivot)
                    clearance_l = std::max(clearance_l, size);
                else
                    clearance_r = std::max(clearance_r, size);
            }
            // Find the target cut that minimises difference in utilisation, whilst trying to ensure that all chains
            // still fit

            // First trim the boundaries of the region in the axis-of-interest, skipping any rows/cols without any
            // bels of the appropriate type
            int trimmed_l = dir ? r.y0 : r.x0, trimmed_r = dir ? r.y1 : r.x1;
            while (trimmed_l < (dir ? r.y1 : r.x1)) {
                bool have_bels = false;
                for (int i = dir ? r.x0 : r.y0; i <= (dir ? r.x1 : r.y1); i++) {
                    for (size_t t = 0; t < buckets.size(); t++) {
                        if (bels_at(dir ? i : trimmed_l, dir ? trimmed_l : i, t) > 0) {
                            have_bels = true;
                            break;
                        }
                    }
                }

                if (have_bels)
                    break;

                trimmed_l++;
            }
            while (trimmed_r > (dir ? r.y0 : r.x0)) {
                bool have_bels = false;
                for (int i = dir ? r.x0 : r.y0; i <= (dir ? r.x1 : r.y1); i++) {
                    for (size_t t = 0; t < buckets.size(); t++) {
                        if (bels_at(dir ? i : trimmed_r, dir ? trimmed_r : i, t) > 0) {
                            have_bels = true;
                            break;
                        }
                    }
                }

                if (have_bels)
                    break;

                trimmed_r--;
            }
            // log_info("tl %d tr %d cl %d cr %d\n", trimmed_l, trimmed_r, clearance_l, clearance_r);
            if ((trimmed_r - trimmed_l + 1) <= std::max(clearance_l, clearance_r))
                return {};
            // Now find the initial target cut that minimises utilisation imbalance, whilst
            // meeting the clearance requirements for any large macros
            std::vector<int> left_cells_v(buckets.size(), 0), right_cells_v(buckets.size(), 0);
            std::vector<int> left_bels_v(buckets.size(), 0), right_bels_v(r.bels);
            for (int i = 0; i <= pivot; i++)
                left_cells_v.at(cell_index(*cut_cells.at(i))) +=
                        p->chain_size.count(cut_cells.at(i)->name) ? p->chain_size.at(cut_cells.at(i)->name) : 1;
            for (int i = pivot + 1; i < int(cut_cells.size()); i++)
                right_cells_v.at(cell_index(*cut_cells.at(i))) +=
                        p->chain_size.count(cut_cells.at(i)->name) ? p->chain_size.at(cut_cells.at(i)->name) : 1;

            int best_tgt_cut = -1;
            double best_deltaU = std::numeric_limits<double>::max();
            // std::pair<int, int> target_cut_bels;
            std::vector<int> slither_bels(buckets.size(), 0);
            for (int i = trimmed_l; i <= trimmed_r; i++) {
                for (size_t t = 0; t < buckets.size(); t++)
                    slither_bels.at(t) = 0;
                for (int j = dir ? r.x0 : r.y0; j <= (dir ? r.x1 : r.y1); j++) {
                    for (size_t t = 0; t < buckets.size(); t++)
                        slither_bels.at(t) += dir ? bels_at(j, i, t) : bels_at(i, j, t);
                }
                for (size_t t = 0; t < buckets.size(); t++) {
                    left_bels_v.at(t) += slither_bels.at(t);
                    right_bels_v.at(t) -= slither_bels.at(t);
                }

                if (((i - trimmed_l) + 1) >= clearance_l && ((trimmed_r - i) + 1) >= clearance_r) {
                    // Solution is potentially valid
                    double aU = 0;
                    for (size_t t = 0; t < buckets.size(); t++)
                        aU += (left_cells_v.at(t) + right_cells_v.at(t)) *
                              std::abs(double(left_cells_v.at(t)) / double(std::max(left_bels_v.at(t), 1)) -
                                       double(right_cells_v.at(t)) / double(std::max(right_bels_v.at(t), 1)));
                    if (aU < best_deltaU) {
                        best_deltaU = aU;
                        best_tgt_cut = i;
                    }
                }
            }
            if (best_tgt_cut == -1)
                return {};
            // left_bels = target_cut_bels.first;
            // right_bels = target_cut_bels.second;
            for (size_t t = 0; t < buckets.size(); t++) {
                left_bels_v.at(t) = 0;
                right_bels_v.at(t) = 0;
            }
            for (int x = r.x0; x <= (dir ? r.x1 : best_tgt_cut); x++)
                for (int y = r.y0; y <= (dir ? best_tgt_cut : r.y1); y++) {
                    for (size_t t = 0; t < buckets.size(); t++) {
                        left_bels_v.at(t) += bels_at(x, y, t);
                    }
                }
            for (int x = dir ? r.x0 : (best_tgt_cut + 1); x <= r.x1; x++)
                for (int y = dir ? (best_tgt_cut + 1) : r.y0; y <= r.y1; y++) {
                    for (size_t t = 0; t < buckets.size(); t++) {
                        right_bels_v.at(t) += bels_at(x, y, t);
                    }
                }
            if (std::accumulate(left_bels_v.begin(), left_bels_v.end(), 0) == 0 ||
                std::accumulate(right_bels_v.begin(), right_bels_v.end(), 0) == 0)
                return {};

            // Perturb the source cut to eliminate overutilisation
            auto is_part_overutil = [&](bool r) {
                double delta = 0;
                for (size_t t = 0; t < left_cells_v.size(); t++) {
                    delta += double(left_cells_v.at(t)) / double(std::max(left_bels_v.at(t), 1)) -
                             double(right_cells_v.at(t)) / double(std::max(right_bels_v.at(t), 1));
                }
                return r ? delta < 0 : delta > 0;
            };
            while (pivot > 0 && is_part_overutil(false)) {
                auto &move_cell = cut_cells.at(pivot);
                int size = p->chain_size.count(move_cell->name) ? p->chain_size.at(move_cell->name) : 1;
                left_cells_v.at(cell_index(*cut_cells.at(pivot))) -= size;
                right_cells_v.at(cell_index(*cut_cells.at(pivot))) += size;
                pivot--;
            }
            while (pivot < int(cut_cells.size()) - 1 && is_part_overutil(true)) {
                auto &move_cell = cut_cells.at(pivot + 1);
                int size = p->chain_size.count(move_cell->name) ? p->chain_size.at(move_cell->name) : 1;
                left_cells_v.at(cell_index(*cut_cells.at(pivot))) += size;
                right_cells_v.at(cell_index(*cut_cells.at(pivot))) -= size;
                pivot++;
            }

            // Split regions into bins, and then spread cells by linear interpolation within those bins
            auto spread_binlerp = [&](int cells_start, int cells_end, double area_l, double area_r) {
                int N = cells_end - cells_start;
                if (N <= 2) {
                    for (int i = cells_start; i < cells_end; i++) {
                        auto &pos = dir ? p->cell_locs.at(cut_cells.at(i)->name).rawy
                                        : p->cell_locs.at(cut_cells.at(i)->name).rawx;
                        pos = area_l + i * ((area_r - area_l) / N);
                    }
                    return;
                }
                // Split region into up to 10 (K) bins
                int K = std::min<int>(N, 10);
                std::vector<std::pair<int, double>> bin_bounds; // [(cell start, area start)]
                bin_bounds.emplace_back(cells_start, area_l);
                for (int i = 1; i < K; i++)
                    bin_bounds.emplace_back(cells_start + (N * i) / K, area_l + ((area_r - area_l + 0.99) * i) / K);
                bin_bounds.emplace_back(cells_end, area_r + 0.99);
                for (int i = 0; i < K; i++) {
                    auto &bl = bin_bounds.at(i), br = bin_bounds.at(i + 1);
                    double orig_left = dir ? p->cell_locs.at(cut_cells.at(bl.first)->name).rawy
                                           : p->cell_locs.at(cut_cells.at(bl.first)->name).rawx;
                    double orig_right = dir ? p->cell_locs.at(cut_cells.at(br.first - 1)->name).rawy
                                            : p->cell_locs.at(cut_cells.at(br.first - 1)->name).rawx;
                    double m = (br.second - bl.second) / std::max(0.00001, orig_right - orig_left);
                    for (int j = bl.first; j < br.first; j++) {
                        Region *cr = cut_cells.at(j)->region;
                        if (cr != nullptr) {
                            // Limit spreading bounds to constraint region; if applicable
                            double brsc = p->limit_to_reg(cr, br.second, dir);
                            double blsc = p->limit_to_reg(cr, bl.second, dir);
                            double mr = (brsc - blsc) / std::max(0.00001, orig_right - orig_left);
                            auto &pos = dir ? p->cell_locs.at(cut_cells.at(j)->name).rawy
                                            : p->cell_locs.at(cut_cells.at(j)->name).rawx;
                            NPNR_ASSERT(pos >= orig_left && pos <= orig_right);
                            pos = blsc + mr * (pos - orig_left);
                        } else {
                            auto &pos = dir ? p->cell_locs.at(cut_cells.at(j)->name).rawy
                                            : p->cell_locs.at(cut_cells.at(j)->name).rawx;
                            NPNR_ASSERT(pos >= orig_left && pos <= orig_right);
                            pos = bl.second + m * (pos - orig_left);
                        }
                    }
                }
            };
            spread_binlerp(0, pivot + 1, trimmed_l, best_tgt_cut);
            spread_binlerp(pivot + 1, int(cut_cells.size()), best_tgt_cut + 1, trimmed_r);
            // Update various data structures
            for (int x = r.x0; x <= r.x1; x++)
                for (int y = r.y0; y <= r.y1; y++) {
                    cells_at_location.at(x).at(y).clear();
                }
            for (auto cell : cut_cells) {
                auto &cl = p->cell_locs.at(cell->name);
                cl.x = std::min(r.x1, std::max(r.x0, int(cl.rawx)));
                cl.y = std::min(r.y1, std::max(r.y0, int(cl.rawy)));
                cells_at_location.at(cl.x).at(cl.y).push_back(cell);
            }
            SpreaderRegion rl, rr;
            rl.id = int(regions.size());
            rl.x0 = r.x0;
            rl.y0 = r.y0;
            rl.x1 = dir ? r.x1 : best_tgt_cut;
            rl.y1 = dir ? best_tgt_cut : r.y1;
            rl.cells = left_cells_v;
            rl.bels = left_bels_v;
            rr.id = int(regions.size()) + 1;
            rr.x0 = dir ? r.x0 : (best_tgt_cut + 1);
            rr.y0 = dir ? (best_tgt_cut + 1) : r.y0;
            rr.x1 = r.x1;
            rr.y1 = r.y1;
            rr.cells = right_cells_v;
            rr.bels = right_bels_v;
            regions.push_back(rl);
            regions.push_back(rr);
            for (int x = rl.x0; x <= rl.x1; x++)
                for (int y = rl.y0; y <= rl.y1; y++)
                    groups.at(x).at(y) = rl.id;
            for (int x = rr.x0; x <= rr.x1; x++)
                for (int y = rr.y0; y <= rr.y1; y++)
                    groups.at(x).at(y) = rr.id;
            return std::make_pair(rl.id, rr.id);
        };
    };
    typedef decltype(CellInfo::udata) cell_udata_t;
    cell_udata_t dont_solve = std::numeric_limits<cell_udata_t>::max();
};
int HeAPPlacer::CutSpreader::seq = 0;

bool placer_heap(Context *ctx, PlacerHeapCfg cfg) { return HeAPPlacer(ctx, cfg).place(); }

namespace {
// A setting looked up by name, for the options this placer added: ctx->setting() and ctx->id() make the IdString,
// and ctx->setting() with a default also stores the default in ctx->settings, on every run without the option.
// A new IdString renumbers every one made after it.
template <typename T> T setting_by_name(const Context *ctx, const char *name, T default_value)
{
    for (auto &s : ctx->settings)
        if (s.first.str(ctx) == name)
            return boost::lexical_cast<T>(s.second.is_string ? s.second.as_string()
                                                             : std::to_string(s.second.as_int64()));
    return default_value;
}
} // namespace

PlacerHeapCfg::PlacerHeapCfg(Context *ctx)
{
    alpha = ctx->setting<float>("placerHeap/alpha");
    beta = ctx->setting<float>("placerHeap/beta");
    criticalityExponent = ctx->setting<int>("placerHeap/criticalityExponent");
    timingWeight = ctx->setting<int>("placerHeap/timingWeight");
    congestionSpread = ctx->setting<bool>("placerHeap/congestionSpread", false);
    legaliseEffort = setting_by_name<int>(ctx, "placerHeap/legaliseEffort", 8);
    congestionWeight = ctx->setting<float>("placerHeap/congestionWeight", 0.5f);
    parallelRefine = ctx->setting<bool>("placerHeap/parallelRefine", false);
    netShareWeight = ctx->setting<float>("placerHeap/netShareWeight", 0);
    disableCtrlSet = ctx->setting<bool>("placerHeap/noCtrlSet", false);

    timing_driven = ctx->setting<bool>("timing_driven");
    solverTolerance = 1e-5;
    placeAllAtOnce = false;
    chainRipup = false;
    seedFile = setting_by_name<std::string>(ctx, "placerHeap/seedFile", "");
    legaliseOnly = setting_by_name<bool>(ctx, "placerHeap/legaliseOnly", false);

    int timeout_divisor = ctx->setting<int>("placerHeap/cellPlacementTimeout", 8);
    if (timeout_divisor > 0) {
        // Set a conservative default. This is a rather large number and could probably
        // be shaved down, but for now it will keep the process from running indefinite.
        // In 64 bits: cells^2 overflows an int past ~46k cells, and the wrapped
        // (often negative) value made the limit the 10000 floor, whatever the divisor.
        // n is capped where n^2 would overflow 64 bits too, and the limit stays below
        // INT_MAX so the int attempt counter can exceed it before it would wrap.
        const int64_t n = std::min<int64_t>(int64_t(ctx->cells.size()), 3037000499LL);
        const int64_t limit = std::min<int64_t>(n * n / timeout_divisor, std::numeric_limits<int>::max() - 1);
        cell_placement_timeout = std::max(10000, int(limit));
    } else {
        cell_placement_timeout = 0;
    }

    hpwl_scale_x = 1;
    hpwl_scale_y = 1;
    spread_scale_x = 1;
    spread_scale_y = 1;
}

NEXTPNR_NAMESPACE_END
