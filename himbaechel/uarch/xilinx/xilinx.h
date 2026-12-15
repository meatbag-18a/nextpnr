/*
 *  nextpnr -- Next Generation Place and Route
 *
 *  Copyright (C) 2023  gatecat <gatecat@ds0.me>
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

#ifndef HIMBAECHEL_XILINX_H
#define HIMBAECHEL_XILINX_H

#include <iosfwd>
#include "extra_data.h"
#include "himbaechel_api.h"
#include "log.h"
#include "nextpnr.h"
#include "util.h"

#include "himbaechel_helpers.h"

NEXTPNR_NAMESPACE_BEGIN

struct XilinxCellTags
{
    union
    {
        struct
        {
            bool is_memory, is_srl;
            bool wclk_inv;
            int input_count, output_count;
            int memory_group;
            bool only_drives_carry;
            NetInfo *input_sigs[6], *output_sigs[2];
            NetInfo *address_msb[3];
            NetInfo *di1_net, *di2_net, *wclk, *we;
        } lut;
        struct
        {
            bool is_latch, is_clkinv, is_srinv, ffsync;
            bool is_paired;
            NetInfo *clk, *sr, *ce, *d;
            int32_t control_set;
        } ff;
        struct
        {
            NetInfo *out_sigs[8], *cout_sigs[8], *x_sigs[8];
        } carry;
        struct
        {
            NetInfo *sel, *out;
        } mux;
    };
};

struct SiteIndex
{
    SiteIndex() : tile(-1), site(-1) {};
    SiteIndex(int32_t tile, int32_t site) : tile(tile), site(site) {};

    int32_t tile;
    int32_t site;
    bool operator==(const SiteIndex &other) const { return tile == other.tile && site == other.site; }
    bool operator!=(const SiteIndex &other) const { return tile != other.tile || site != other.site; }
    bool operator<(const SiteIndex &other) const
    {
        return (tile < other.tile) || (tile == other.tile && site < other.site);
    }
    unsigned hash() const { return mkhash(tile, site); }
};

// Key into the hand-maintained pseudo-pip table in fasm.cc.  Shared with
// XilinxImpl::is_pip_unavail, which must not reject a pip the fasm writer can
// in fact emit.
struct PseudoPipKey
{
    IdString tileType;
    IdString dest;
    IdString source;

    bool operator==(const PseudoPipKey &b) const
    {
        return std::tie(this->tileType, this->dest, this->source) == std::tie(b.tileType, b.dest, b.source);
    }

    unsigned int hash() const { return mkhash(mkhash(tileType.hash(), source.hash()), dest.hash()); }
};

void xlnx_build_pseudo_pip_config(Context *ctx, dict<PseudoPipKey, std::vector<std::string>> &pp_config);

struct XilinxImpl : HimbaechelAPI
{

    struct LogicTileStatus
    {
        // z -> cell
        CellInfo *cells[128];

        // Eight-tile valid and dirty status
        struct EigthTileStatus
        {
            mutable bool valid = true, dirty = true;
        } eights[8];
        struct HalfTileStatus
        {
            mutable bool valid = true, dirty = true;
        } halfs[8];
    };

    struct BRAMTileStatus
    {
        CellInfo *cells[12] = {nullptr};
    };

    struct TileStatus
    {
        std::unique_ptr<LogicTileStatus> lts;
        std::unique_ptr<BRAMTileStatus> bts;
        std::vector<int> site_variant;
    };

    ~XilinxImpl();
    po::options_description getUArchOptions() override;
    void init_database(Arch *arch) override;

    void init(Context *ctx) override;
    void assign_cell_tags(); // the legality tags of every cell (tests call it directly)

    // Chipdb bel types that repeat their primitive name (RAMB18E1_RAMB18E1,
    // from prjxray's "<site type>_<bel name>" naming) bucket as the primitive,
    // so utilisation, reports and placer logs name the primitive.
    IdString getBelBucketForCellType(IdString cell_type) const override;
    IdString getBelBucketForBel(BelId bel) const override;

    // The chipdb records every sequential arc on the rising edge. The cell
    // still carries the clock inversion as a parameter (the bitstream writer
    // already programs that bit). Report the falling edge for that clock port
    // so a path between opposite edges gets half a period.
    TimingClockingInfo getPortClockingInfo(const CellInfo *cell, IdString port, int index) const override;
    bool clock_on_falling_edge(const CellInfo *cell, IdString clock_port) const;
    bool bram_clock_on_falling_edge(const CellInfo *cell, IdString clock_port) const;
    bool cell_param_is_one(const CellInfo *cell, const char *name) const;

    // Bels
    void notifyBelChange(BelId bel, CellInfo *cell) override;
    void update_logic_bel(BelId bel, CellInfo *cell);
    void update_bram_bel(BelId bel, CellInfo *cell);

    bool isBelLocationValid(BelId bel, bool explain_invalid = false) const override;
    bool getCellDelay(const CellInfo *cell, IdString fromPort, IdString toPort, DelayQuad &delay) const override;
    bool xc7_logic_tile_valid(IdString tileType, const LogicTileStatus &lts) const;
    void explain_invalid_logic_tile(BelId bel) const;
    // A tile is explained once: the final check of the placer asks every bel of it in turn
    mutable pool<int> explained_tiles;

    // Clusters: a RAMB36E1 cascade chain is placed bel by bel along the
    // chipdb's CASCADEOUT -> CASCADEIN wires; everything else is BaseArch's.
    bool getClusterPlacement(ClusterId cluster, BelId root_bel,
                             std::vector<std::pair<CellInfo *, BelId>> &placement) const override;
    Loc getClusterOffset(const CellInfo *cell) const override;
    BelId bram_cascade_next(BelId bel) const;

    // Pips
    // Lazily-built copy of fasm.cc's pseudo-pip table, so is_pip_unavail can
    // tell "no bits, and no hand-written fasm either" (a trap) from "no bits,
    // but fasm.cc emits it anyway" (fine).  Built once on first use.
    mutable dict<PseudoPipKey, std::vector<std::string>> pseudo_pip_config;
    mutable bool pseudo_pip_keys_valid = false;
    bool is_pip_unavail(PipId pip) const;
    // Does this design instantiate a BUFR?  The regional-clock datapath
    // (RCLK_BEFORE_DIV -> RCLK_OUT -> RCLK2RCLK -> CK_BUFRCLK) runs through a
    // BUFR, so those wires are a buffer's output rather than general routing.
    // Cached: is_pip_unavail is on the router's hot path.
    mutable bool design_has_bufr = false;
    mutable bool design_has_bufr_valid = false;
    // Both inline, as on main: the router asks for every pip it explores.  Without -o pr-reserve and -o pr-window
    // they are the one is_pip_unavail call; those options' rules are out of line (pr_window.cc).
    bool checkPipAvail(PipId pip) const override
    {
        if (is_pip_unavail(pip))
            return false;
        return !prw_has_reserved || !pr_reserve_pip_blocked(pip);
    }
    bool checkPipAvailForNet(PipId pip, const NetInfo *net) const override
    {
        if (!checkPipAvail(pip))
            return false;
        return !prw_active || net == nullptr || pr_window_pip_avail(pip, net);
    }

    // -o pr-window=x0,y0,x1,y1 with -o pr-cells=<prefix>: a reconfigurable
    // window of the tile grid (pr_window.cc).  The cells named by the prefix
    // are placed inside it and no other cell is; a pip inside it may only be
    // used by a net with a pin inside, so the static design never routes
    // through the window and the window's frames can be rewritten alone.
    bool prw_active = false;
    bool prw_has_reserved = false; // -o pr-reserve withheld a wire: checkPipAvail asks pr_reserve_pip_blocked
    int prw_x0 = 0, prw_y0 = 0, prw_x1 = -1, prw_y1 = -1;
    std::string prw_prefix;
    std::vector<uint8_t> prw_tile;               // tile index -> inside the window
    std::vector<int8_t> prw_net_class;           // net name index -> class, read-only while a router runs (-1: not indexed)
    pool<IdString> prw_cells;                    // the window cells: the prefix, and their whole clusters
    void init_pr_window();
    bool pr_window_cell(const CellInfo *ci) const;
    bool pr_window_net(const NetInfo *net) const;
    bool pr_window_pip_avail(PipId pip, const NetInfo *net) const; // the window rule, prw_active only
    bool pr_reserve_pip_blocked(PipId pip) const;                 // the pip leads onto or off a reserved wire
    int pr_window_net_class(const NetInfo *net) const; // 0 static, 1 crossing, 2 internal
    void pr_window_index_nets();                        // single-threaded, before each router entry
    void pr_window_reserve();                           // -o pr-reserve=<file>, a window build
    pool<WireId> prw_reserved_wires;
    bool checkWireAvail(WireId wire) const override { return prw_reserved_wires.empty() || !prw_reserved_wires.count(wire); }
    void pr_window_constrain_cells();
    void pr_window_report();

    // Flow management
    void parse_xdc(const std::string &filename);
    // set_clock_groups and set_false_path between clocks: read with the XDC, applied before placement, once packing has
    // made the clock buffers and the cells have their timing classes (apply_clock_exceptions, from prePlace): the timing
    // analysis does not time a path from a launch clock to a capture clock the XDC excludes.
    struct XdcClockSet
    {
        std::vector<IdString> nets; // the nets the clocks are defined on, or are named after, or the selector names
        bool with_generated = false; // -include_generated_clocks: also the clocks a PLL, an MMCM or a BUFR makes
        bool complement = false;     // every clock but these
    };
    struct XdcFalseClockPath
    {
        XdcClockSet from, to;
        bool between_groups; // set_clock_groups: a clock is never excluded from itself
        int line;
    };
    std::vector<XdcFalseClockPath> xdc_false_clock_paths;
    dict<std::string, std::vector<IdString>> xdc_clock_names; // create_clock -name
    void apply_clock_exceptions();
    void pack() override;
    void apply_loc_constraints(const pool<IdString> &only_types = {});
    std::string bel_name_from_site_form(const CellInfo *ci, const std::string &name) const;
    void resolve_user_bels();
    void check_user_bels() const;
    // cell -> (its BEL attribute as written, the himbaechel bel name), recorded before packing
    dict<IdString, std::pair<std::string, std::string>> user_bels;
    void prePlace() override;
    void preRoute() override;
    void apply_prerouted();
    void apply_preplaced(bool verbose = true);
    void apply_holdbufs();
    void close_routed_tiles();
    pool<int> frozen_tiles; // tiles holding -o preplaced cells: no other cell may go there
    void postPlace() override;
    void postRoute() override;
    // -o place-metrics=<file> (place_metrics.cc): a figure of merit for the placement, written after placing
    void place_metrics();
    // with -o arc-delays as well: each connection's predicted delay and slack at that point, by driver cell and sink
    // (cell, port), so a connection hold-fix has since put a buffer on is not matched to the original one
    dict<std::pair<IdString, std::pair<IdString, IdString>>, std::pair<delay_t, delay_t>> preroute_estimates;
    void postRouteArchInfo() override;
    void write_fasm(const std::string &filename);
    void write_fasm(std::ostream &out); // the walk itself, for a test to read back
    void write_placement(const std::string &filename);

    void configurePlacerHeap(PlacerHeapCfg &cfg) override;
    void configurePlacerStatic(PlacerStaticCfg &cfg) override;
    void configureRouter2(Router2Cfg &cfg) override;

    void fixup_placement();
    void fixup_routing();
    int lut_perm_remapped = 0; // permuted LUT inputs fixup_routing moved to their physical pin: timing is re-analysed after it when > 0
    // X_ORIG_PORT_A1 to A6 as this context's ids: getCellDelay looks a LUT's inputs up by them.
    IdString x_orig_port_ids[6];
    void fixup_hold();
    BelId place_hold_buffer(CellInfo *buf, Loc origin); // a bel for a hold-fix buffer near origin (tests call it directly)
    // After hold-fix has changed the design: the hold violations left fail the run, or warn with --timing-allow-fail
    void report_hold_left();
    // Set by hold-fix when it clears the verdict of the timing report after routing: postRoute then judges the hold
    // violations left, after its last timing analysis
    bool hold_left_to_judge = false;
    void route_clocks();
    IdString clock_source_port(const NetInfo *net) const;
    void name_clocks_after_ports();

    virtual std::string getDefaultRouter() const override { return "router2"; };

    // Misc utility functions
    const XlnxTileInstExtraDataPOD *tile_extra_data(int tile) const;
    IdString bel_tile_type(BelId bel) const;
    bool is_logic_tile(BelId bel) const;
    bool is_bram_tile(BelId bel) const;

    SiteIndex get_bel_site(BelId bel) const;
    SiteIndex rel_site(SiteIndex site, int dx, int dy) const;
    Loc rel_site_loc(SiteIndex site) const;
    IdString get_site_name(SiteIndex site) const;
    IdString bel_name_in_site(BelId bel) const;
    IdStringList get_site_bel_name(BelId bel) const;
    BelId get_site_bel(SiteIndex site, IdString bel_name) const;
    WireId lookup_wire(int tile, IdString wire_name) const;

    int hclk_for_iob(BelId pad) const;
    int hclk_for_ioi(int tile) const;

    std::string tile_name(int tile) const;
    // The die whose chipdb is loaded (xc7a35t is "xc7a50t", and so on)
    std::string chipdb_die;

    // A device on another device's die (init_database) offers only this many
    // LUTs, flip-flops, RAMB36-sized block RAMs and DSP48E1s; zero means the
    // whole die.  Placement may use any site of the die, as Vivado does: only
    // the counts are limited (part_resources.cc).
    struct PartLimits
    {
        int luts = 0;
        int ffs = 0;
        int bram36 = 0;
        int dsps = 0;
    };
    PartLimits part_limits;
    // Bels the device utilisation does not count (getBelHidden): the LUT5
    // half of every LUT, the IO sites the package does not bond, and what a
    // device on a bigger die does not offer.  Placement does not look at it.
    pool<BelId> uncounted_bels;
    void init_part_resources();
    bool getBelHidden(BelId bel) const override;
    BelId getBelUtilisationBel(BelId bel) const override;
    void check_part_limits() const;
    int luts_needed() const;

    std::vector<XilinxCellTags> cell_tags;
    const XilinxCellTags *get_tags(const CellInfo *cell) const
    {
        return cell ? &cell_tags.at(cell->flat_index) : nullptr;
    }

    std::vector<TileStatus> tile_status;

    bool cell_tags_set = false;

    // Improved delay predictions where sites are located far from their associated interconnect
    dict<WireId, Loc> source_locs, sink_locs;
    // Per tile: bit 0 = some wire of the tile is in source_locs, bit 1 = in sink_locs.  Lets estimateDelay skip
    // the lookup for the (nearly all) routing wires that cannot be there.  Rebuilt by find_source_sink_locs; empty
    // before it has run, in which case every lookup is made.
    std::vector<uint8_t> loc_tile_flags;
    bool may_have_loc(WireId w, uint8_t bit) const
    {
        return loc_tile_flags.empty() || (loc_tile_flags[w.tile] & bit);
    }
    Loc const *source_loc(WireId w) const
    {
        if (!may_have_loc(w, 1))
            return nullptr;
        auto fnd = source_locs.find(w);
        return fnd == source_locs.end() ? nullptr : &fnd->second;
    }
    Loc const *sink_loc(WireId w) const
    {
        if (!may_have_loc(w, 2))
            return nullptr;
        auto fnd = sink_locs.find(w);
        return fnd == sink_locs.end() ? nullptr : &fnd->second;
    }
    bool is_general_routing(WireId wire) const;
    void find_source_sink_locs();

    // Measured interconnect delay by tile offset; see delay_matrix.cc.
    std::vector<delay_t> dm_delay;
    int dm_window = 24;
    int dm_max_explore = 4000000;
    bool dm_valid = false;
    // Out-of-window connections are extrapolated from the measured window
    // edge at these marginal rates (ps per tile), derived from dm_delay
    // itself -- so a loaded matrix and a freshly built one price long
    // connections identically, and there is no arbitrary formula left in
    // the path.
    float dm_rate_x = 0.0f, dm_rate_y = 0.0f;
    size_t dm_index(int dx, int dy) const
    {
        return size_t((dy + dm_window) * (2 * dm_window + 1) + (dx + dm_window));
    }
    int measure_from(WireId src, int sx, int sy, std::vector<delay_t> &out) const;
    std::vector<std::pair<WireId, Loc>> pick_delay_sources(int count) const;
    void build_delay_matrix();
    delay_t delay_matrix_lookup(int dx, int dy) const;
    void compute_edge_rates();
    bool load_delay_matrix(const std::string &path);
    void save_delay_matrix(const std::string &path) const;

    // The global clock tree's insertion delay; see clock_tree.cc
    struct ClockTreeRates
    {
        const char *die;
        delay_t ps_per_region_row, ps_per_10_columns, bram_clock_pin_ps, flat_route_ps;
    };
    ClockTreeRates ct_rates{};
    bool ct_enabled = false;
    int ct_spine_x = -1;
    float ct_centre_y = 0;
    std::vector<int> ct_region_rows; // the centre (HROW) row of each clock region row
    pool<IdString> ct_bufg_bel_types;
    void init_clock_tree();
    bool clock_rates_measured() const;
    bool is_global_clock_bel(BelId bel) const;
    delay_t clock_tree_delay_at(int x, int y, bool bram_clock_pin) const;
    delay_t clock_tree_delay(BelId sink) const;
    delay_t predict_clock_tree_delay(BelId src_bel, BelId dst_bel) const;
    bool getArcDelayOverride(const NetInfo *net_info, const PortRef &sink, DelayQuad &delay) const override;

    // Block RAMs placed by read-mux group, then everything else around them;
    // see bram_place.cc
    bool is_movable_bram(const CellInfo *ci) const;
    bool place_brams_by_group();
    void replace_around_brams();
    void replicate_merged_ffs(); // replicate.cc
    void refine_sparse_bels(); // sparse_refine.cc

    delay_t predictDelay(BelId src_bel, IdString src_pin, BelId dst_bel, IdString dst_pin) const override;
    delay_t estimateDelay(WireId src, WireId dst) const override;
    BoundingBox getRouteBoundingBox(WireId src, WireId dst) const override;

  private:
    HimbaechelHelpers h;
    // Bel types (bel_type -> primitive name) whose chipdb name repeats the
    // primitive; lookups happen per cell on the placer's hot path.
    dict<IdString, IdString> primitive_bucket_for_bel_type;
    // DSP48E1 timing variants of a --timing-cal chipdb, by cell timing index (-1: the chipdb has none)
    bool chipdb_has_dsp_variants();
    bool dsp_variants_known = false;
    int dsp_variant_idx[3] = {-1, -1, -1};
    void index_control_sets();
};

NEXTPNR_NAMESPACE_END
#endif
