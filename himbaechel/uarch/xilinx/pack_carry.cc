/*
 *  nextpnr -- Next Generation Place and Route
 *
 *  Copyright (C) 2019-2023  Myrtle Shah <gatecat@ds0.me>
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

#include <algorithm>
#include <boost/optional.hpp>
#include <iterator>
#include <queue>
#include <unordered_set>
#include "chain_utils.h"
#include "design_utils.h"
#include "extra_data.h"
#include "log.h"
#include "nextpnr.h"
#include "pack.h"
#include "pins.h"

#define HIMBAECHEL_CONSTIDS "uarch/xilinx/constids.inc"
#include "himbaechel_constids.h"

NEXTPNR_NAMESPACE_BEGIN

bool XC7Packer::has_illegal_fanout(NetInfo *carry)
{
    // FIXME: sometimes we can feed out of the chain
    if (carry->users.entries() > 2)
        return true;
    CellInfo *muxcy = nullptr, *xorcy = nullptr;
    for (auto &usr : carry->users) {
        if (usr.cell->type == id_MUXCY) {
            if (muxcy != nullptr)
                return true;
            else if (usr.port != id_CI)
                return true;
            else
                muxcy = usr.cell;
        } else if (usr.cell->type == id_XORCY) {
            if (xorcy != nullptr)
                return true;
            else if (usr.port != id_CI)
                return true;
            else
                xorcy = usr.cell;
        } else {
            return true;
        }
    }
    if (muxcy && xorcy) {
        NetInfo *muxcy_s = muxcy->getPort(id_S);
        NetInfo *xorcy_li = xorcy->getPort(id_LI);
        if (muxcy_s != xorcy_li)
            return true;
    }
    return false;
}

void XilinxPacker::split_carry4s()
{
    std::vector<CellInfo *> carry4s;
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type != id_CARRY4)
            continue;
        carry4s.push_back(ci);
    }
    for (CellInfo *ci : carry4s) {
        NetInfo *cin = ci->getPort(id_CI);
        if (cin == nullptr || cin->name == ctx->id("$PACKER_GND_NET")) {
            cin = ci->getPort(id_CYINIT);
        }
        ci->disconnectPort(id_CI);
        ci->disconnectPort(id_CYINIT);

        for (int i = 0; i < 4; i++) {
            CellInfo *xorcy = create_cell(id_XORCY, ctx->idf("%s$split$xorcy%d", ci->name.c_str(ctx), i));
            CellInfo *muxcy = create_cell(id_MUXCY, ctx->idf("%s$split$muxcy%d", ci->name.c_str(ctx), i));
            muxcy->connectPort(id_CI, cin);
            xorcy->connectPort(id_CI, cin);
            ci->movePortTo(ctx->idf("DI[%d]", i), muxcy, id_DI);
            muxcy->connectPort(id_S, ci->getPort(ctx->id("S[" + std::to_string(i) + "]")));
            ci->movePortTo(ctx->idf("S[%d]", i), xorcy, id_LI);
            ci->movePortTo(ctx->idf("O[%d]", i), xorcy, id_O);
            NetInfo *co = ci->getPort(ctx->idf("CO[%d]", i));
            ci->disconnectPort(ctx->idf("CO[%d]", i));
            if (!co)
                co = create_internal_net(ci->name, stringf("$split$co%d", i), false);
            muxcy->connectPort(id_O, co);
            cin = co;
        }
        packed_cells.insert(ci->name);
    }
    flush_cells();
}

void XC7Packer::pack_carries()
{
    log_info("Packing carries..\n");
    split_carry4s();
    std::vector<CellInfo *> root_muxcys;
    // Find MUXCYs
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type != id_MUXCY)
            continue;
        NetInfo *ci_net = ci->getPort(id_CI);
        if (!ci_net || !ci_net->driver.cell || ci_net->driver.cell->type != id_MUXCY || has_illegal_fanout(ci_net)) {
            root_muxcys.push_back(ci);
        }
    }

    // Create chains from root MUXCYs
    pool<IdString> processed_muxcys;
    std::vector<CarryGroup> groups;
    int muxcy_count = 0, xorcy_count = 0;
    for (auto root : root_muxcys) {
        CarryGroup group;

        CellInfo *muxcy = root;
        NetInfo *mux_ci = nullptr;
        while (true) {

            group.muxcys.push_back(muxcy);
            ++muxcy_count;
            mux_ci = muxcy->getPort(id_CI);
            NetInfo *mux_s = muxcy->getPort(id_S);
            group.xorcys.push_back(nullptr);
            if (mux_s != nullptr) {
                for (auto &user : mux_s->users) {
                    if (user.cell->type == id_XORCY && user.port == id_LI) {
                        CellInfo *xorcy = user.cell;
                        NetInfo *xor_ci = xorcy->getPort(id_CI);
                        if (xor_ci == mux_ci) {
                            group.xorcys.back() = xorcy;
                            ++xorcy_count;
                            break;
                        }
                    }
                }
            }

            mux_ci = muxcy->getPort(id_O);
            if (mux_ci == nullptr)
                break;
            if (has_illegal_fanout(mux_ci))
                break;
            muxcy = nullptr;
            for (auto &user : mux_ci->users) {
                if (user.cell->type == id_MUXCY) {
                    muxcy = user.cell;
                    break;
                }
            }
            if (muxcy == nullptr)
                break;
        }
        if (mux_ci != nullptr) {
            if (mux_ci->users.entries() == 1 && (*mux_ci->users.begin()).cell->type == id_XORCY &&
                (*mux_ci->users.begin()).port == id_CI) {
                // Trailing XORCY at end, can pack into chain.
                CellInfo *xorcy = (*mux_ci->users.begin()).cell;
                CellInfo *dummy_muxcy = create_cell(id_MUXCY, ctx->idf("%s$legal_muxcy$", xorcy->name.c_str(ctx)));
                dummy_muxcy->connectPort(id_CI, mux_ci);
                dummy_muxcy->connectPort(id_S, xorcy->getPort(id_LI));
                group.muxcys.push_back(dummy_muxcy);
                group.xorcys.push_back(xorcy);
            } else if (mux_ci->users.entries() > 0) {
                // Users other than a MUXCY
                // Feed out with a zero-driving LUT and a XORCY
                // (creating a zero-driver using Vcc and an inverter for now...)
                CellInfo *zero_lut = create_lut(mux_ci->name.str(ctx) + "$feed$zero",
                                                {ctx->nets.at(ctx->id("$PACKER_VCC_NET")).get()}, nullptr, Property(1));
                CellInfo *feed_xorcy = create_cell(id_XORCY, ctx->id(mux_ci->name.str(ctx) + "$feed$xor"));
                CellInfo *dummy_muxcy = create_cell(id_MUXCY, ctx->id(mux_ci->name.str(ctx) + "$feed$muxcy"));

                CellInfo *last_muxcy = mux_ci->driver.cell;

                last_muxcy->disconnectPort(id_O);

                zero_lut->connectPorts(id_O, feed_xorcy, id_LI);
                zero_lut->connectPorts(id_O, dummy_muxcy, id_S);
                last_muxcy->connectPorts(id_O, feed_xorcy, id_CI);
                last_muxcy->connectPorts(id_O, dummy_muxcy, id_CI);

                feed_xorcy->connectPort(id_O, mux_ci);

                group.muxcys.push_back(dummy_muxcy);
                group.xorcys.push_back(feed_xorcy);
            }
        }

        groups.push_back(group);
    }
    flush_cells();

    log_info("   Grouped %d MUXCYs and %d XORCYs into %d chains.\n", muxcy_count, xorcy_count, int(root_muxcys.size()));

    // -o carry-trim=on: drop the positions at the end of a chain whose sum (O) and carry (CO)
    // nothing reads, now or further up the chain. yosys pads every $alu to a whole CARRY4
    // (arith_map.v: S = 0, DI = 0 above the result), and an adder whose top bits went unused
    // leaves positions too. Their S and DI are don't-cares, yet each took a LUT position: a GND
    // feed-through on S. Dropped, the CARRY4 keeps the bel but those S/DI pins stay unconnected,
    // so the LUTs of those positions are free for other logic (the 6LUT's O6 still drives the
    // unused S, which nothing downstream reads).
    const std::string trim_opt =
            ctx->args.options.count("carry-trim") ? ctx->args.options.at("carry-trim").as<std::string>() : "off";
    if (trim_opt != "on" && trim_opt != "off")
        log_error("-o carry-trim=%s: expected on or off\n", trim_opt.c_str());
    if (trim_opt == "on") {
        int dropped = 0, dropped_luts = 0;
        std::vector<CellInfo *> maybe_unread;
        for (auto &grp : groups) {
            const int n = int(grp.muxcys.size());
            auto next_in_chain = [&](int i, const PortRef &usr) {
                return i + 1 < n && usr.port == id_CI &&
                       (usr.cell == grp.muxcys.at(i + 1) || usr.cell == grp.xorcys.at(i + 1));
            };
            int last_live = -1;
            for (int i = 0; i < n; i++) {
                CellInfo *muxcy = grp.muxcys.at(i), *xorcy = grp.xorcys.at(i);
                NetInfo *o = xorcy ? xorcy->getPort(id_O) : nullptr;
                bool read = o != nullptr && o->users.entries() > 0;
                NetInfo *co = muxcy->getPort(id_O);
                if (co != nullptr)
                    for (auto &usr : co->users)
                        if (!next_in_chain(i, usr))
                            read = true;
                if (read)
                    last_live = i;
            }
            // a chain nothing reads at all is left as it was (-o sweep=on removes it)
            if (last_live < 0 || last_live == n - 1)
                continue;
            for (int i = last_live + 1; i < n; i++) {
                for (CellInfo *ci : {grp.muxcys.at(i), grp.xorcys.at(i)}) {
                    if (ci == nullptr)
                        continue;
                    for (auto &port : ci->ports) {
                        NetInfo *net = port.second.net;
                        if (net == nullptr)
                            continue;
                        if (port.second.type == PORT_IN && net->driver.cell != nullptr)
                            maybe_unread.push_back(net->driver.cell);
                    }
                    std::vector<IdString> ports;
                    for (auto &port : ci->ports)
                        ports.push_back(port.first);
                    for (IdString p : ports)
                        ci->disconnectPort(p);
                    packed_cells.insert(ci->name);
                }
                ++dropped;
            }
            grp.muxcys.resize(last_live + 1);
            grp.xorcys.resize(last_live + 1);
        }
        // LUTs that fed only the dropped S/DI pins (yosys rarely leaves any: nearly all are constants)
        const pool<IdString> plain_luts{id_LUT1, id_LUT2, id_LUT3, id_LUT4, id_LUT5, id_LUT6, id_INV};
        while (!maybe_unread.empty()) {
            CellInfo *ci = maybe_unread.back();
            maybe_unread.pop_back();
            if (!plain_luts.count(ci->type) || packed_cells.count(ci->name) || ci->attrs.count(ctx->id("KEEP")) ||
                ci->attrs.count(ctx->id("keep")))
                continue;
            NetInfo *o = ci->getPort(id_O);
            if (o == nullptr || o->users.entries() > 0)
                continue;
            std::vector<IdString> ports;
            for (auto &port : ci->ports) {
                ports.push_back(port.first);
                NetInfo *net = port.second.net;
                if (port.second.type == PORT_IN && net != nullptr && net->driver.cell != nullptr)
                    maybe_unread.push_back(net->driver.cell);
            }
            for (IdString p : ports)
                ci->disconnectPort(p);
            packed_cells.insert(ci->name);
            ++dropped_luts;
        }
        flush_cells();
        log_info("   Dropped %d carry positions whose outputs nothing reads (and %d LUTs that fed only those).\n",
                 dropped, dropped_luts);
    }

    // LUTs that can share a carry position with a second LUT. A LUT6 needs the whole LUT, so it can
    // drive S only when DI does not need the 5LUT (see is_lut below).
    pool<IdString> lut_types{id_LUT1, id_LUT2, id_LUT3, id_LUT4, id_LUT5};

    pool<IdString> folded_nets;
    int moved = 0, duplicated = 0, di_bypassed = 0;
    // -o carry-di-bypass=always (default): every DI that may take the slice bypass pin does.
    // =fit: a DI takes it only when the 5LUT cannot hold it beside S (a LUT6 on S, or more than
    // five inputs together). That keeps the site gain and the LUT6 S LUTs, but routes a DI that
    // the S LUT also reads, or a constant, through the 5LUT: no second slice pin, and AX-DX stay
    // free for the flip-flops' D bypass.
    const std::string di_bypass_opt = ctx->args.options.count("carry-di-bypass")
                                              ? ctx->args.options.at("carry-di-bypass").as<std::string>()
                                              : "always";
    if (di_bypass_opt != "fit" && di_bypass_opt != "always")
        log_error("-o carry-di-bypass=%s: expected fit or always\n", di_bypass_opt.c_str());
    const bool di_bypass_always = di_bypass_opt == "always";

    for (auto &grp : groups) {
        std::vector<CellInfo *> carry4s;
        for (int i = 0; i < int(grp.muxcys.size()); i++) {
            int z = i % 4;
            CellInfo *muxcy = grp.muxcys.at(i), *xorcy = grp.xorcys.at(i);
            if (z == 0)
                carry4s.push_back(create_cell(id_CARRY4, ctx->idf("%s$PACKED_CARRY4$", muxcy->name.c_str(ctx))));
            CellInfo *c4 = carry4s.back();
            CellInfo *root = carry4s.front();
            if (i == 0) {
                // Constrain initial CARRY4, forcing it to the CARRY4 of a logic tile
                c4->cluster = c4->name;
                c4->constr_abs_z = true;
                c4->constr_z = BEL_CARRY4;
            } else if (z == 0) {
                // Constrain relative to the root carry4
                c4->cluster = root->name;
                root->constr_children.push_back(c4);
                c4->constr_x = 0;
                // Looks no CARRY4 on the tile of which grid_y is a multiple of 26. Skip them
                c4->constr_y = -(i / 4 + i / (4 * 25));
                c4->constr_abs_z = true;
                c4->constr_z = BEL_CARRY4;
            }
            // Fold CI->CO connections into the CARRY4, except for those external ones every 8 units
            if (z == 0 && i == 0) {
                muxcy->movePortTo(id_CI, c4, id_CYINIT);
            } else if (z == 0 && i > 0) {
                muxcy->movePortTo(id_CI, c4, id_CI);
            } else {
                NetInfo *muxcy_ci = muxcy->getPort(id_CI);
                if (muxcy_ci)
                    folded_nets.insert(muxcy_ci->name);
                muxcy->disconnectPort(id_CI);
            }
            if (z == 3) {
                muxcy->movePortTo(id_O, c4, ctx->id("CO[3]"));
            } else {
                NetInfo *muxcy_o = muxcy->getPort(id_O);
                if (muxcy_o)
                    folded_nets.insert(muxcy_o->name);
                muxcy->disconnectPort(id_O);
            }
            // Replace connections into the MUXCY with external CARRY4 ports
            muxcy->movePortTo(id_S, c4, ctx->idf("S[%d]", z));
            muxcy->movePortTo(id_DI, c4, ctx->idf("DI[%d]", z));
            packed_cells.insert(muxcy->name);
            // Fold MUXCY->XORCY into the CARRY4, if there is a XORCY
            if (xorcy) {
                // Replace XORCY output with external CARRY4 output
                xorcy->movePortTo(id_O, c4, ctx->idf("O[%d]", z));
                // Disconnect internal XORCY connectivity
                xorcy->disconnectPort(id_LI);
                xorcy->disconnectPort(id_DI);
                packed_cells.insert(xorcy->name);
            }
            // Check legality of LUTs driving CARRY4, making them legal if they aren't already
            NetInfo *c4_s = c4->getPort(ctx->idf("S[%d]", z));
            NetInfo *c4_di = c4->getPort(ctx->idf("DI[%d]", z));
            // DI has two sources on silicon, picked by the [A-D]CY0 mux: the O5 of this
            // position's LUT, or the slice bypass pin [A-D]X. The bypass costs no LUT, so a DI
            // that is not driven by a LUT able to share this position comes in on the bypass
            // instead of through a 5LUT feed-through. The S LUT then has the whole LUT: it may
            // be a LUT6. The bypass pin is shared with the flip-flop D bypass, the F7/F8 select
            // and, at position A, PRECYINIT; the placer sees the claim through the carry's
            // x_sigs (assign_cell_tags). The chain root's position A is the exception: CYINIT
            // already holds AX there (a constant CYINIT is routed to AX as well), so DI[0] may
            // take AX only when it is the very same net.
            NetInfo *c4_cyinit = (i == 0) ? c4->getPort(id_CYINIT) : nullptr;
            const bool di_bypass_ok = c4_di != nullptr && (c4_cyinit == nullptr || c4_cyinit == c4_di);
            // The 5LUT stays empty when DI is absent or bypassed, so S may use all six inputs
            const bool s_may_be_lut6 = c4_di == nullptr || di_bypass_ok;
            auto lut_inputs = [&](CellInfo *lut, pool<IdString> &into) {
                for (int j = 0; j < 6; j++) {
                    NetInfo *ix = lut->getPort(ctx->idf("I%d", j));
                    if (ix)
                        into.insert(ix->name);
                }
            };
            auto is_lut = [&](CellInfo *cell, bool allow_lut6) {
                return cell != nullptr && (lut_types.count(cell->type) || (allow_lut6 && cell->type == id_LUT6));
            };
            // Candidate for the 6LUT: the LUT driving S. If S is its only load it is moved in
            // (when not clustered yet). If it has other loads: on a 7-series slice the O6 of
            // the LUT in position z drives the CARRY4 S input, the flip-flop D mux and the slice
            // output pin at once, so the LUT can sit in the carry site and its other loads leave
            // through O6. abc9 makes that sharing common (a counter's bit-0 inverter drives S[0]
            // and the bit-0 flip-flop). Move it in when it is not clustered yet; if an earlier S
            // already absorbed it, duplicate it: the copy drives only this S. Either replaces a
            // route-through.
            CellInfo *s_src = nullptr;
            bool s_shared = false, s_free = false;
            pool<IdString> s_in;
            if (c4_s && is_lut(c4_s->driver.cell, s_may_be_lut6)) {
                s_shared = c4_s->users.entries() != 1;
                s_free = c4_s->driver.cell->cluster == ClusterId();
                if (s_free || s_shared) {
                    s_src = c4_s->driver.cell;
                    lut_inputs(s_src, s_in);
                }
            }
            // Candidate for the 5LUT: the LUT driving DI, if DI is its only load
            CellInfo *di_src = nullptr;
            pool<IdString> di_in;
            if (c4_di && c4_di->users.entries() == 1 && is_lut(c4_di->driver.cell, false) &&
                c4_di->driver.cell->cluster == ClusterId()) {
                di_src = c4_di->driver.cell;
                lut_inputs(di_src, di_in);
            }
            // The pair shares A1-A5: at most five distinct nets, a feed-through counting its net
            const bool s_is_lut6 = s_src != nullptr && s_src->type == id_LUT6;
            auto fits_five = [&](const pool<IdString> &a, IdString extra) {
                pool<IdString> u = a;
                if (extra != IdString())
                    u.insert(extra);
                return u.size() <= 5;
            };
            bool use_s = false, use_di = false;
            if (s_src && di_src && !s_is_lut6) {
                pool<IdString> both = s_in;
                for (IdString ix : di_in)
                    both.insert(ix);
                use_di = both.size() <= 5;
            }
            if (s_src) {
                if (use_di || c4_di == nullptr || di_bypass_ok)
                    use_s = true;
                else // DI takes a feed-through in the 5LUT
                    use_s = !s_is_lut6 && fits_five(s_in, c4_di->name);
            } else if (di_src) {
                // S takes a feed-through in the 6LUT
                use_di = fits_five(di_in, c4_s ? c4_s->name : IdString());
            }
            bool di_bypass = c4_di != nullptr && !use_di && di_bypass_ok;
            if (di_bypass && !di_bypass_always) {
                // The bypass is taken only where the 5LUT cannot hold DI: beside a LUT6 on S, or
                // when S and DI need more than five inputs together. Elsewhere the 5LUT
                // feed-through is cheaper to route: a DI that is also an input of the S LUT (an
                // adder's operand) shares that LUT pin instead of needing a second pin, AX, into
                // the slice; and AX stays free for a flip-flop whose D comes from outside the slice.
                pool<IdString> s_side;
                if (use_s)
                    s_side = s_in;
                else if (c4_s)
                    s_side.insert(c4_s->name); // S feed-through
                const bool s_side_is_lut6 = use_s && s_is_lut6;
                if (!s_side_is_lut6 && fits_five(s_side, c4_di->name))
                    di_bypass = false;
            }
            CellInfo *s_lut = nullptr, *di_lut = nullptr;
            if (use_s && s_free) {
                s_lut = s_src;
                if (s_shared)
                    ++moved;
            } else if (use_s) {
                // shared and already clustered: duplicate
                CellInfo *dup = ctx->createCell(ctx->idf("%s$S_DUP%d", s_src->name.c_str(ctx), ++autoidx),
                                                s_src->type);
                NetInfo *dup_out = ctx->createNet(ctx->idf("%s$S_DUP%d", c4_s->name.c_str(ctx), ++autoidx));
                for (int j = 0; j < 6; j++) {
                    IdString ip = ctx->idf("I%d", j);
                    const bool source_has_input = s_src->ports.count(ip);
                    if (!source_has_input)
                        continue;
                    dup->addInput(ip);
                    dup->connectPort(ip, s_src->getPort(ip));
                }
                dup->addOutput(id_O);
                dup->connectPort(id_O, dup_out);
                dup->params = s_src->params;
                c4->disconnectPort(ctx->idf("S[%d]", z));
                c4->connectPort(ctx->idf("S[%d]", z), dup_out);
                s_lut = dup;
                ++duplicated;
            }
            if (use_di)
                di_lut = di_src;
            if (di_bypass)
                ++di_bypassed;
            // If LUTs are nullptr, that means we need a feedthrough lut
            if (!s_lut && c4_s) {
                PortRef pr;
                pr.cell = c4;
                pr.port = ctx->idf("S[%d]", z);
                auto s_feed = feed_through_lut(c4_s, {pr});
                s_lut = s_feed;
            }
            if (!di_lut && c4_di && !di_bypass) {
                PortRef pr;
                pr.cell = c4;
                pr.port = ctx->idf("DI[%d]", z);
                auto di_feed = feed_through_lut(c4_di, {pr});
                di_lut = di_feed;
            }
            // Constrain LUTs relative to root CARRY4
            if (s_lut) {
                root->constr_children.push_back(s_lut);
                s_lut->cluster = root->name;
                s_lut->constr_x = 0;
                s_lut->constr_y = -(i / 4 + i / (4 * 25));
                s_lut->constr_abs_z = true;
                s_lut->constr_z = (z << 4 | BEL_6LUT);
            }
            if (di_lut) {
                root->constr_children.push_back(di_lut);
                di_lut->cluster = root->name;
                di_lut->constr_x = 0;
                di_lut->constr_y = -(i / 4 + i / (4 * 25));
                di_lut->constr_abs_z = true;
                di_lut->constr_z = (z << 4 | BEL_5LUT);
            }
        }
    }
    flush_cells();
    if (moved > 0)
        log_info("   Moved %d shared LUTs driving carry S inputs into the carry site.\n", moved);
    if (duplicated > 0)
        log_info("   Duplicated %d shared LUTs driving carry S inputs.\n", duplicated);
    if (di_bypassed > 0)
        log_info("   Fed %d carry DI inputs from the slice bypass pins.\n", di_bypassed);

    for (auto net : folded_nets)
        ctx->nets.erase(net);

    // XORCYs and MUXCYs not part of any chain (and therefore not packed into a CARRY4) must now be blasted
    // to boring soft logic (LUT2 or LUT3 - these will become SLICE_LUTXs later in the flow.)
    int remaining_muxcy = 0, remaining_xorcy = 0;
    for (auto &cell : ctx->cells) {
        if (cell.second->type == id_MUXCY)
            ++remaining_muxcy;
        else if (cell.second->type == id_XORCY)
            ++remaining_xorcy;
    }
    dict<IdString, XFormRule> softlogic_rules;
    softlogic_rules[id_MUXCY].new_type = id_LUT3;
    softlogic_rules[id_MUXCY].port_xform[id_DI] = id_I0;
    softlogic_rules[id_MUXCY].port_xform[id_CI] = id_I1;
    softlogic_rules[id_MUXCY].port_xform[id_S] = id_I2;
    // DI 1010 1010
    // CI 1100 1100
    //  S 1111 0000
    //  O 1100 1010
    softlogic_rules[id_MUXCY].set_params.emplace_back(id_INIT, Property(0xCA));

    softlogic_rules[id_XORCY].new_type = id_LUT2;
    softlogic_rules[id_XORCY].port_xform[id_CI] = id_I0;
    softlogic_rules[id_XORCY].port_xform[id_LI] = id_I1;
    // CI 1100
    // LI 1010
    //  O 0110
    softlogic_rules[id_XORCY].set_params.emplace_back(id_INIT, Property(0x6));

    generic_xform(softlogic_rules, false);
    log_info("   Blasted %d non-chain MUXCYs and %d non-chain XORCYs to soft logic\n", remaining_muxcy,
             remaining_xorcy);

    // Finally, use generic_xform to remove the [] from bus ports; and set up the logical-physical mapping for
    // RapidWright
    dict<IdString, XFormRule> c4_rules;
    c4_rules[id_CARRY4].new_type = id_CARRY4;
    c4_rules[id_CARRY4].port_xform[id_CI] = id_CIN;

    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type != id_CARRY4)
            continue;
        xform_cell(c4_rules, ci);
    }
}

NEXTPNR_NAMESPACE_END