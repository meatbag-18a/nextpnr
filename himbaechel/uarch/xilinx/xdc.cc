/*
 *  nextpnr -- Next Generation Place and Route
 *
 *  Copyright (C) 2019-2023  gatecat <gatecat@ds0.me>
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
#include <boost/algorithm/string.hpp>
#include <cmath>
#include <fstream>
#include <limits>
#include <regex>

#include "extra_data.h"
#include "himbaechel_api.h"
#include "log.h"
#include "nextpnr.h"
#include "util.h"

#include "xilinx.h"

#define HIMBAECHEL_CONSTIDS "uarch/xilinx/constids.inc"
#include "himbaechel_constids.h"

NEXTPNR_NAMESPACE_BEGIN

void XilinxImpl::parse_xdc(const std::string &filename, bool clocks_only)
{
    auto in = open_ifstream_and_log_error(filename, "XDC file");
    log_info("Parsing XDC file...\n");
    std::string line;
    std::string linebuf;
    int lineno = 0;
    unsigned num_errors = 0;
    int missing_targets = 0;

    auto isempty = [](const std::string &str) {
        return std::all_of(str.begin(), str.end(), [](char c) { return std::isspace(c); });
    };
    auto strip_quotes = [&](const std::string &str) {
        if (str.at(0) == '"') {
            const bool is_closed = str.size() >= 2 && str.back() == '"';
            if (!is_closed)
                log_error("unbalanced quote in '%s' (on line %d)\n", str.c_str(), lineno);
            return str.substr(1, str.size() - 2);
        } else if (str.at(0) == '{') {
            const bool is_closed = str.size() >= 2 && str.back() == '}';
            if (!is_closed)
                log_error("unbalanced brace in '%s' (on line %d)\n", str.c_str(), lineno);
            return str.substr(1, str.size() - 2);
        } else {
            return str;
        }
    };
    // A word that starts with a quote runs to the next quote, spaces, braces and brackets included, as Tcl reads
    // it: LOCK_PINS "I0:A6 I1:A5" or -dict "IOSTANDARD LVDS_25 DIFF_TERM TRUE" was split at its spaces. A quote
    // inside a word, or inside braces or brackets, is an ordinary character, as before.
    auto split_to_args = [&](const std::string &str, bool group_brackets) {
        std::vector<std::string> split_args;
        std::string buffer;
        auto flush = [&]() {
            if (!buffer.empty())
                split_args.push_back(buffer);
            buffer.clear();
        };
        int brcount = 0;
        bool quoted = false;
        for (char c : str) {
            const bool inside_a_quoted_word = quoted;
            if (inside_a_quoted_word) {
                const bool closes_the_quote = c == '"';
                if (closes_the_quote)
                    quoted = false;
                buffer += c;
                continue;
            }
            const bool opens_a_quoted_word = group_brackets && c == '"' && brcount == 0 && buffer.empty();
            if (opens_a_quoted_word) {
                quoted = true;
                buffer += c;
                continue;
            }
            if ((c == '[' || c == '{') && group_brackets) {
                ++brcount;
            }
            if ((c == ']' || c == '}') && group_brackets) {
                --brcount;
                buffer += c;
                if (brcount == 0)
                    flush();
                continue;
            }
            if (std::isspace(c)) {
                if (brcount == 0) {
                    flush();
                    continue;
                }
            }
            buffer += c;
        }
        const bool quote_left_open = quoted;
        if (quote_left_open)
            log_error("unbalanced quote in '%s' (on line %d)\n", str.c_str(), lineno);
        flush();
        return split_args;
    };

    // Tcl words: {...} and "..." group, and brackets stay in a name such as g[3].q.
    // A brace or a quote that never closes used to become a missing target and
    // stay silent (`{a {b}` looked up a port named `{b`).
    auto tcl_words = [&](const std::string &str) {
        std::vector<std::string> words;
        std::string word;
        int depth = 0;
        bool quoted = false;
        for (char c : str) {
            // A quote and a brace are different characters. Brace tests use the
            // quote state from before this character, which is what a group
            // sees.
            const bool was_quoted = quoted;
            const bool quote_toggles = (c == '"') && (depth == 0);
            if (quote_toggles)
                quoted = !quoted;
            const bool brace_opens = (c == '{') && !was_quoted;
            if (brace_opens)
                depth++;
            const bool brace_closes = (c == '}') && !was_quoted;
            if (brace_closes) {
                const bool brace_closes_nothing = depth == 0;
                if (brace_closes_nothing)
                    log_error("unbalanced brace in '%s' (on line %d)\n", str.c_str(), lineno);
                depth--;
            }
            const bool separates_words = std::isspace(c) && (depth == 0) && !quoted;
            const bool word_continues = !separates_words;
            if (word_continues)
                word += c;
            const bool flush_pending_word = separates_words && !word.empty();
            if (flush_pending_word) {
                words.push_back(word);
                word.clear();
            }
        }
        const bool trailing_word = !word.empty();
        if (trailing_word)
            words.push_back(word);
        const bool quote_left_open = quoted;
        if (quote_left_open)
            log_error("unbalanced quote in '%s' (on line %d)\n", str.c_str(), lineno);
        const bool brace_left_open = depth != 0;
        if (brace_left_open)
            log_error("unbalanced brace in '%s' (on line %d)\n", str.c_str(), lineno);
        return words;
    };

    // One positional object name. A second positional word is what Vivado
    // reports as "Too many positional options"; report it the same way, with
    // the line. A word that starts with '-' is an option (-quiet,
    // -hierarchical, -filter <expr>, -of <expr>), not a name: board files use
    // those, and this reader does not evaluate a filter.
    auto positional_name = [&](const std::vector<std::string> &split) {
        std::string name;
        bool got_name = false;
        for (size_t i = 1; i < split.size(); i++) {
            const std::string &word = split.at(i);
            const bool is_option = !word.empty() && word.front() == '-';
            if (is_option) {
                const bool option_takes_a_value = word == "-filter" || word == "-of" || word == "-of_objects";
                const bool value_follows = option_takes_a_value && (i + 1) < split.size();
                if (value_follows)
                    i++;
                continue;
            }
            const bool already_have_a_name = got_name;
            if (already_have_a_name)
                log_error("too many positional options when parsing '%s' (on line %d)\n", word.c_str(), lineno);
            name = word;
            got_name = true;
        }
        return name;
    };

    // Vivado calls a one-bit vector port "a[0]", but the JSON frontend
    // collapses a width-1, offset-0 vector to the bare name "a", because
    // yosys' JSON carries nothing that tells `wire [0:0] a` apart from
    // `wire a`.  An XDC written against Vivado names therefore misses such
    // a port.  Strip a trailing "[0]" so the lookup can retry.
    //  (Port of nextpnr-xilinx b257be4d.)
    auto debus_zero = [](const std::string &str) {
        bool ends_with_bit_zero = str.size() > 3 && str.compare(str.size() - 3, 3, "[0]") == 0;
        if (ends_with_bit_zero)
            return str.substr(0, str.size() - 3);
        return std::string();
    };
    auto get_cells = [&](std::string str) {
        std::vector<CellInfo *> tgt_cells;
        if (str.empty() || str.front() != '[')
            log_error("failed to parse target (on line %d)\n", lineno);
        str = str.substr(1, str.size() - 2);
        // as in Vivado, {a b} or "a b" is one word that holds one name or a list of names
        auto split = tcl_words(str);
        if (split.size() < 1)
            log_error("failed to parse target (on line %d)\n", lineno);
        // get_ports names a top-level port, whose pad cell carries the property;
        // get_cells names a cell outright, which is how a design pins a hard
        // block -- an MMCM, a clock buffer, a transceiver -- to the site that
        // is known to work for it.
        bool is_supported_selector = split.front() == "get_ports" || split.front() == "get_cells";
        if (!is_supported_selector)
            log_error("targets other than 'get_ports' or 'get_cells' are not supported (on line %d)\n", lineno);
        if (split.size() < 2)
            log_error("failed to parse target (on line %d)\n", lineno);
        std::string target_word;
        if (split.front() == "get_cells") {
            int cursor = 1;
            while (cursor < int(split.size()) && !split.at(cursor).empty() && split.at(cursor).at(0) == '-') {
                if (split.at(cursor) == "-hier") {
                    ++cursor;
                    continue;
                }
                log_nonfatal_error("unsupported get_cells option '%s' (on line %d)\n", split.at(cursor).c_str(), lineno);
                num_errors++;
                return tgt_cells;
            }
            if (cursor >= int(split.size())) {
                log_nonfatal_error("failed to parse get_cells target (on line %d)\n", lineno);
                num_errors++;
                return tgt_cells;
            }
            bool single_name_follows_options = (cursor + 1) == int(split.size());
            if (!single_name_follows_options) {
                log_nonfatal_error("unsupported get_cells selector form '%s' (on line %d)\n", str.c_str(), lineno);
                num_errors++;
                return tgt_cells;
            }
            target_word = split.at(cursor);
        } else {
            target_word = positional_name(split);
            // Options and no name: the same as a filter this reader does not
            // evaluate. Nothing is selected, and that is not an error.
            const bool options_and_no_name = target_word.empty();
            if (options_and_no_name)
                return tgt_cells;
        }
        for (const std::string &target_name : tcl_words(strip_quotes(target_word))) {
            IdString cellname = ctx->id(target_name);
            if (!ctx->cells.count(cellname)) {
                std::string base = debus_zero(target_name);
                bool debussed_name_exists = !base.empty() && ctx->cells.count(ctx->id(base));
                if (debussed_name_exists)
                    cellname = ctx->id(base);
            }
            const bool cell_is_known = ctx->cells.count(cellname) != 0;
            if (cell_is_known) {
                CellInfo *cell = ctx->cells.at(cellname).get();
                // `{a a}` used to append the cell twice, and set_property then
                // reported "found multiple properties" for the one cell.
                const bool already_listed = std::find(tgt_cells.begin(), tgt_cells.end(), cell) != tgt_cells.end();
                const bool keep_this_one = !already_listed;
                if (keep_this_one)
                    tgt_cells.push_back(cell);
            } else {
                // A board-level XDC legitimately constrains every pin of the
                // board while a design uses a subset, so a miss is not an error:
                // stay silent like other arches do, and itemise only in verbose
                // mode.  (Port of nextpnr-xilinx 3da43687/555d326c.)
                missing_targets++;
                if (ctx->verbose)
                    log_info("%s: no cell named '%s' (on line %d) - this target is ignored\n", split.front().c_str(),
                             cellname.c_str(ctx), lineno);
            }
        }
        return tgt_cells;
    };

    auto get_nets = [&](std::string str) {
        std::vector<NetInfo *> tgt_nets;
        if (str.empty())
            return tgt_nets;
        if (str.front() != '[' || str.back() != ']')
            log_error("failed to parse target '%s' (on line %d)\n", str.c_str(), lineno);
        str = str.substr(1, str.size() - 2);
        auto split = tcl_words(str);
        if (split.size() < 1)
            log_error("failed to parse target (on line %d)\n", lineno);
        if (split.front() != "get_ports" && split.front() != "get_nets")
            log_error("targets other than 'get_ports' or 'get_nets' are not supported (on line %d)\n", lineno);
        if (split.size() < 2)
            log_error("failed to parse target (on line %d)\n", lineno);
        std::string target_word = positional_name(split);
        const bool options_and_no_name = target_word.empty();
        if (options_and_no_name)
            return tgt_nets;
        auto push_net = [&](NetInfo *net) {
            // Two names of one net (`{clk clk_alias}`, or `{clk clk}`) used to
            // append it twice, and create_clock then reported "found multiple
            // clock constraints" on that one net. Keep the first.
            const bool already_listed = std::find(tgt_nets.begin(), tgt_nets.end(), net) != tgt_nets.end();
            const bool keep_this_one = !already_listed;
            if (keep_this_one)
                tgt_nets.push_back(net);
        };
        for (std::string name : tcl_words(strip_quotes(target_word))) {
            IdString netname = ctx->id(name);
            NetInfo *maybe_net = ctx->getNetByAlias(netname);
            if (maybe_net == nullptr) {
                // Retry with a trailing "[0]" stripped (see debus_zero above).
                std::string base = debus_zero(name);
                if (!base.empty())
                    maybe_net = ctx->getNetByAlias(ctx->id(base));
            }
            if (maybe_net != nullptr) {
                push_net(maybe_net);
                continue;
            }
            // Also test the lowercase variant, for better interoperability with synthesis tools
            boost::algorithm::to_lower(name);
            netname = ctx->id(name);
            maybe_net = ctx->getNetByAlias(netname);
            if (maybe_net != nullptr)
                push_net(maybe_net);
            else {
                missing_targets++;
                if (ctx->verbose)
                    log_info("%s: no net or port named '%s' (on line %d) - this target is ignored\n",
                             split.front().c_str(), netname.c_str(ctx), lineno);
            }
        }
        return tgt_nets;
    };

    while (std::getline(in, line)) {
        ++lineno;
        // Trim comments, from # until end of the line
        size_t cstart = line.find('#');
        if (cstart != std::string::npos)
            line = line.substr(0, cstart);
        if (isempty(line))
            continue;
        // a ';' ends a Tcl command; the Digilent master XDCs end every line with one
        const size_t last = line.find_last_not_of(" \t\r");
        const bool ends_with_semicolon = line.at(last) == ';';
        if (ends_with_semicolon)
            line = line.substr(0, last);

        std::vector<std::string> arguments = split_to_args(line, true);
        if (arguments.empty())
            continue;
        std::string &cmd = arguments.front();
        // A reloaded design keeps the properties and multicycle tags as cell attributes in its JSON, but not the
        // clock periods: those are read again, and only those.
        if (clocks_only && cmd != "create_clock")
            continue;

        if (cmd == "set_property") {
            std::vector<std::pair<std::string, std::string>> arg_pairs;
            if (arguments.size() < 4) {
                log_nonfatal_error("expected at least four arguments to 'set_property' (on line %d)\n", lineno);
                num_errors++;
                goto nextline;
            } else if (arguments.at(1) == "-dict") {
                // a Tcl list: a value in braces or quotes is one word, spaces and all
                std::vector<std::string> dict_args = tcl_words(strip_quotes(arguments.at(2)));
                if ((dict_args.size() % 2) != 0) {
                    log_nonfatal_error("expected an even number of argument for dictionary (on line %d)\n", lineno);
                    num_errors++;
                    goto nextline;
                }
                arg_pairs.reserve(dict_args.size() / 2);
                for (int cursor = 0; cursor + 1 < int(dict_args.size()); cursor += 2) {
                    arg_pairs.emplace_back(std::move(dict_args.at(cursor)), std::move(dict_args.at(cursor + 1)));
                }
            } else {
                arg_pairs.emplace_back(std::move(arguments.at(1)), std::move(arguments.at(2)));
            }
            // Vivado reads {TRUE}, "TRUE" and TRUE as one value. Kept with its braces or quotes, a value
            // read as another one: DIFF_TERM {TRUE} as false, PACKAGE_PIN "E3" as a package pin named "E3".
            for (auto &pair : arg_pairs)
                pair.second = strip_quotes(pair.second);
            // Warning : ug835 has lowercase example, so probably supporting lowercase too is needed
            if (arg_pairs.size() == 1 && arg_pairs.front().first == "INTERNAL_VREF") { // get_iobanks not supported
                log_warning("INTERNAL_VREF isn't supported, ignoring (on line %d)\n", lineno);
                continue;
            }
            if (arguments.at(3).size() > 2 && arguments.at(3) == "[current_design]") {
                log_warning("[current_design] isn't supported, ignoring (on line %d)\n", lineno);
                continue;
            }
            // All remaining arguments are supposed to designate cells
            std::vector<CellInfo *> dest;
            for (int cursor = 3; cursor < int(arguments.size()); cursor++) {
                // A property on get_nets or get_pins (MARK_DEBUG, CLOCK_DEDICATED_ROUTE: an XDC
                // shared with Vivado has many) is skipped with a warning, as an unsupported
                // command is. Vivado applies neither LOC nor BEL on get_pins, nor PACKAGE_PIN on
                // get_nets. Not IS_INVERTED, which Vivado applies on get_pins: skipping it would
                // build another circuit.
                const std::string &target = arguments.at(cursor);
                const bool target_is_a_command = target.size() >= 2 && target.front() == '[' && target.back() == ']';
                const std::vector<std::string> target_words = target_is_a_command
                                                                      ? tcl_words(target.substr(1, target.size() - 2))
                                                                      : std::vector<std::string>();
                const bool targets_get_nets_or_get_pins =
                        !target_words.empty() &&
                        (target_words.front() == "get_nets" || target_words.front() == "get_pins");
                if (targets_get_nets_or_get_pins) {
                    std::string names;
                    for (const auto &pair : arg_pairs) {
                        const std::string property = boost::algorithm::to_upper_copy(pair.first);
                        const bool skipping_it_changes_the_logic = property == "IS_INVERTED";
                        if (skipping_it_changes_the_logic)
                            log_error("set_property %s on %s is not supported: set the cell's IS_*_INVERTED "
                                      "parameter instead (on line %d)\n",
                                      pair.first.c_str(), target.c_str(), lineno);
                        names += (names.empty() ? "" : " ") + pair.first;
                    }
                    log_warning("ignoring set_property %s on %s: only get_ports and get_cells targets are supported "
                                "(on line %d)\n",
                                names.c_str(), target.c_str(), lineno);
                    continue;
                }
                std::vector<CellInfo *> dest_loc = get_cells(target);
                // misses are reported (verbose-only) inside get_cells now
                dest.insert(dest.end(), dest_loc.begin(), dest_loc.end());
            }
            auto normalize_pull_value = [](const std::string &raw) { return boost::algorithm::to_upper_copy(raw); };
            for (auto c : dest) {
                for (const auto &pair : arg_pairs) {
                    if (ctx->debug)
                        log_info("applying property '%s' = '%s' to cell '%s' (on line %d)\n", pair.first.c_str(),
                                 pair.second.c_str(), c->name.c_str(ctx), lineno);
                    // Vivado's PULLUP/PULLDOWN/KEEPER TRUE (UG912) select the pull resistor of the
                    // pad, as PULLTYPE does: the bitstream writer reads PULLTYPE only, and without
                    // this an open-drain bus that relies on the pull-up (I2C) floats.
                    const std::string property = boost::algorithm::to_upper_copy(pair.first);
                    const bool is_pull_property =
                            property == "PULLUP" || property == "PULLDOWN" || property == "KEEPER";
                    if (is_pull_property) {
                        const std::string value = normalize_pull_value(pair.second);
                        const bool enabled = value == "TRUE" || value == "1";
                        const bool disabled = value == "FALSE" || value == "0";
                        const bool invalid_pull_value = !enabled && !disabled;
                        if (invalid_pull_value) {
                            log_nonfatal_error("set_property %s expects TRUE or FALSE, not '%s' (on line %d)\n",
                                               pair.first.c_str(), pair.second.c_str(), lineno);
                            num_errors++;
                            continue;
                        }
                        if (disabled)
                            continue;
                        auto pulltype = c->attrs.find(id_PULLTYPE);
                        const bool other_pull = pulltype != c->attrs.end() &&
                                                normalize_pull_value(pulltype->second.as_string()) != property;
                        if (other_pull) {
                            log_nonfatal_error("cell '%s' has PULLTYPE %s, and set_property %s TRUE (on line %d)\n",
                                               c->name.c_str(ctx), pulltype->second.as_string().c_str(),
                                               pair.first.c_str(), lineno);
                            num_errors++;
                            continue;
                        }
                        c->attrs[id_PULLTYPE] = property;
                        continue;
                    }
                    const bool is_pulltype = property == "PULLTYPE";
                    IdString id_prop = is_pulltype ? id_PULLTYPE : ctx->id(pair.first);
                    const std::string prop_value = is_pulltype ? normalize_pull_value(pair.second) : pair.second;
                    auto existing = c->attrs.find(id_prop);
                    const bool has_existing_prop = existing != c->attrs.end();
                    if (has_existing_prop) {
                        // PULLTYPE set again to the pull a PULLUP/PULLDOWN/KEEPER TRUE already selected.
                        const bool same_pulltype =
                                is_pulltype && normalize_pull_value(existing->second.as_string()) == prop_value;
                        if (!same_pulltype) {
                            log_nonfatal_error("found multiple properties '%s' for cell '%s' (on line %d)\n",
                                               pair.first.c_str(), c->name.c_str(ctx), lineno);
                            num_errors++;
                            continue;
                        }
                    }
                    c->attrs[id_prop] = prop_value;
                    if (pair.first == "PACKAGE_PIN")
                        c->attrs[id_LOC] = std::string(pair.second);
                }
            }
        } else if (cmd == "create_clock") {
            double period = 0;
            bool got_period = false;
            int cursor = 1;
            for (cursor = 1; cursor < int(arguments.size()); cursor++) {
                std::string opt = arguments.at(cursor);
                if (opt == "-add") {
                    log_warning("ignoring unsupported XDC option '%s' (on line %d)\n", opt.c_str(), lineno);
                } else if (opt == "-name" || opt == "-waveform") {
                    log_warning("ignoring unsupported XDC option '%s' (on line %d)\n", opt.c_str(), lineno);
                    cursor++;
                } else if (opt == "-period") {
                    const bool has_value = cursor + 1 < int(arguments.size());
                    if (!has_value)
                        log_error("create_clock -period without a value (on line %d)\n", lineno);
                    cursor++;
                    try {
                        period = std::stod(arguments.at(cursor));
                    } catch (const std::logic_error &) {
                        log_error("create_clock -period '%s' is not a number (on line %d)\n",
                                  arguments.at(cursor).c_str(), lineno);
                    }
                    // As in Vivado, the period is more than 0 ns: the timing analysis has no use for another one (and
                    // std::stod also reads "nan" and "inf")
                    const bool is_positive = std::isfinite(period) && period > 0;
                    const bool is_not_positive = !is_positive;
                    if (is_not_positive)
                        log_error("create_clock -period '%s' is not a positive number (on line %d)\n",
                                  arguments.at(cursor).c_str(), lineno);
                    got_period = true;
                } else
                    break;
            }
            if (!got_period) {
                log_nonfatal_error("found create_clock without period (on line %d)\n", lineno);
                num_errors++;
                goto nextline;
            }
            // All remaining arguments are supposed to designate ports/nets
            std::vector<NetInfo *> dest;
            if (cursor >= int(arguments.size())) {
                // virtual clock (no target ports/nets): not supported; skip it
                // instead of silently constraining nothing
                log_warning("ignoring virtual clock (unsupported, on line %d)\n", lineno);
                goto nextline;
            }
            for (; cursor < (int)arguments.size(); cursor++) {
                std::vector<NetInfo *> dest_loc = get_nets(arguments.at(cursor));
                if (dest_loc.empty())
                    log_warning("create_clock: target %s matched nothing, so the %.3f ns constraint "
                                "was NOT applied (on line %d). The clock domain keeps the default "
                                "target and will be reported as meeting timing at that default.\n",
                                arguments.at(cursor).c_str(), period, lineno);
                dest.insert(dest.end(), dest_loc.begin(), dest_loc.end());
            }
            for (auto n : dest) {
                if (ctx->debug)
                    log_info("applying clock period constraint on net '%s' (on line %d)\n", n->name.c_str(ctx), lineno);
                if (n->clkconstr.get() != nullptr) {
                    log_nonfatal_error("found multiple clock constraints on net '%s' (on line %d)\n",
                                       n->name.c_str(ctx), lineno);
                    num_errors++;
                }
                n->clkconstr = std::unique_ptr<ClockConstraint>(new ClockConstraint);
                n->clkconstr->period = DelayPair(ctx->getDelayFromNS(period));
                n->clkconstr->high = DelayPair(ctx->getDelayFromNS(period / 2));
                n->clkconstr->low = DelayPair(ctx->getDelayFromNS(period / 2));
            }
        } else if (cmd == "set_multicycle_path") {
            // set_multicycle_path [-setup|-hold] [-end] <N> -to <sel>: the -to cells carry N (NEXTPNR_MCP_SETUP)
            // for the timing analysis. <sel> is a list of cell names, or [get_cells ...] with names or
            // -filter {NAME =~ <glob>} or {NAME == <name>}. get_pins and get_nets are not taken: the tag relaxes
            // every input of a cell, and Vivado does not apply a net in -to.
            //  (Port of nextpnr-xilinx 813bb715.)
            auto glob_match = [](const std::string &name, const std::string &pat) {
                // simple '*' wildcard match
                size_t n = 0, p = 0, star = std::string::npos, mark = 0;
                while (n < name.size()) {
                    bool pattern_remaining = p < pat.size();
                    bool pattern_char_matches = pattern_remaining && (pat[p] == name[n] || pat[p] == '?');
                    bool pattern_at_star = pattern_remaining && pat[p] == '*';
                    bool can_backtrack_to_star = star != std::string::npos;
                    if (pattern_char_matches) {
                        ++n;
                        ++p;
                    } else if (pattern_at_star) {
                        star = p++;
                        mark = n;
                    } else if (can_backtrack_to_star) {
                        p = star + 1;
                        n = ++mark;
                    } else
                        return false;
                }
                while (p < pat.size() && pat[p] == '*')
                    ++p;
                return p == pat.size();
            };
            // The cells a name or glob selects; an exact name (NAME ==) is never a glob
            auto add_matches = [&](const std::string &pattern, const bool is_exact, std::vector<CellInfo *> &cells) {
                const bool is_glob = !is_exact && pattern.find_first_of("*?") != std::string::npos;
                if (!is_glob) {
                    IdString name = ctx->id(pattern);
                    if (!ctx->cells.count(name) && !debus_zero(pattern).empty())
                        name = ctx->id(debus_zero(pattern));
                    if (ctx->cells.count(name))
                        cells.push_back(ctx->cells.at(name).get());
                    return;
                }
                for (auto &cell : ctx->cells) {
                    // the JSON frontend's constant drivers, e.g. "g[0].q.CE$const$VCC$12", are not paths
                    const bool is_constant_driver = cell.second->type.in(id_GND, id_VCC);
                    if (!is_constant_driver && glob_match(cell.first.str(ctx), pattern))
                        cells.push_back(cell.second.get());
                }
            };
            // The cells of a -to selector; false, with a warning, for a form this reader does not take
            auto select_cells = [&](const std::string &sel, std::vector<CellInfo *> &cells) {
                const bool is_command = sel.size() >= 2 && sel.front() == '[' && sel.back() == ']';
                std::vector<std::string> words =
                        tcl_words(is_command ? sel.substr(1, sel.size() - 2) : strip_quotes(sel));
                std::string kind = "get_cells";
                int cursor = 0;
                if (is_command) {
                    kind = words.empty() ? std::string() : words.front();
                    const bool is_supported_command = kind == "get_cells";
                    if (!is_supported_command) {
                        log_warning("ignoring set_multicycle_path with unsupported selector '%s' (on line %d)\n",
                                    sel.c_str(), lineno);
                        return false;
                    }
                    cursor = 1;
                }
                // -filter narrows the named objects, as in Vivado; without names it selects from all of them
                std::vector<CellInfo *> named, filtered;
                bool has_names = false, has_filter = false;
                for (; cursor < int(words.size()); cursor++) {
                    const std::string &w = words.at(cursor);
                    const bool names_are_flat = w == "-hier" || w == "-hierarchical" || w == "-quiet";
                    if (names_are_flat)
                        continue;
                    const bool is_filter = w == "-filter" && cursor + 1 < int(words.size());
                    if (is_filter) {
                        // only NAME =~ <glob> and NAME == <name>
                        std::vector<std::string> expr = tcl_words(strip_quotes(words.at(++cursor)));
                        const bool is_name_filter =
                                expr.size() == 3 && expr.at(0) == "NAME" && (expr.at(1) == "=~" || expr.at(1) == "==");
                        if (!is_name_filter) {
                            log_warning("ignoring set_multicycle_path with unsupported -filter '%s', only "
                                        "NAME =~ <glob> or NAME == <name> (on line %d)\n",
                                        words.at(cursor).c_str(), lineno);
                            return false;
                        }
                        // NAME == compares the whole name, as in Vivado: a '*' there is not a wildcard
                        const bool is_exact = expr.at(1) == "==";
                        add_matches(strip_quotes(expr.at(2)), is_exact, filtered);
                        has_filter = true;
                        continue;
                    }
                    const bool is_other_option = w.front() == '-';
                    if (is_other_option) {
                        log_warning("ignoring set_multicycle_path with unsupported %s option '%s' (on line %d)\n",
                                    kind.c_str(), w.c_str(), lineno);
                        return false;
                    }
                    for (const std::string &name : tcl_words(strip_quotes(w)))
                        add_matches(name, false, named);
                    has_names = true;
                }
                if (has_names && has_filter) {
                    pool<IdString> passes_filter;
                    for (CellInfo *cell : filtered)
                        passes_filter.insert(cell->name);
                    for (CellInfo *cell : named)
                        if (passes_filter.count(cell->name))
                            cells.push_back(cell);
                } else {
                    cells.insert(cells.end(), named.begin(), named.end());
                    cells.insert(cells.end(), filtered.begin(), filtered.end());
                }
                return true;
            };
            int cycles = 0;
            bool is_hold = false;
            std::string to_sel;
            for (int c = 1; c < int(arguments.size()); c++) {
                const std::string &a = arguments.at(c);
                const bool has_value = c + 1 < int(arguments.size());
                // an N that does not fit an int is not taken (Vivado refuses 2^32 and more)
                const bool is_cycle_count = !a.empty() && a.size() <= 10 &&
                                            std::all_of(a.begin(), a.end(), ::isdigit) &&
                                            std::strtoll(a.c_str(), nullptr, 10) <= std::numeric_limits<int>::max();
                // -end: the capture edge moves N-1 capture periods. -start counts launch periods, which the
                // timing hook does not know, so it is left to the unsupported-argument warning below.
                const bool has_no_effect_here = a == "-setup" || a == "-end";
                if (has_no_effect_here)
                    continue;
                if (a == "-hold")
                    is_hold = true;
                else if (a == "-from") {
                    log_warning("ignoring unsupported XDC option '-from' in set_multicycle_path (on line %d)\n", lineno);
                    goto nextline;
                } else if (a == "-to" && has_value)
                    to_sel = arguments.at(++c);
                else if (is_cycle_count)
                    cycles = std::stoi(a);
                else {
                    log_warning("ignoring set_multicycle_path with unsupported argument '%s' (on line %d)\n", a.c_str(),
                                lineno);
                    goto nextline;
                }
            }
            if (is_hold) {
                log_info("set_multicycle_path -hold: hold stays checked on the launch edge (on line %d)\n", lineno);
                goto nextline;
            }
            const bool is_incomplete = cycles < 1 || to_sel.empty();
            if (is_incomplete) {
                log_warning("ignoring set_multicycle_path without N of 1 or more, or without -to (on line %d)\n",
                            lineno);
                goto nextline;
            }
            std::vector<CellInfo *> to_cells;
            if (!select_cells(to_sel, to_cells))
                goto nextline;
            pool<IdString> tagged;
            for (CellInfo *cell : to_cells)
                if (tagged.insert(cell->name).second)
                    cell->attrs[id_NEXTPNR_MCP_SETUP] = std::to_string(cycles);
            if (tagged.empty())
                log_warning("set_multicycle_path: the -to list matches no cells (on line %d)\n", lineno);
            else
                log_info("set_multicycle_path: setup multicycle %d tagged on %d cells (on line %d)\n", cycles,
                         int(tagged.size()), lineno);
        } else {
            log_warning("ignoring unsupported XDC command '%s' (on line %d)\n", cmd.c_str(), lineno);
        }

    nextline:; // Phony statement to have something legal after the label
    }
    if (!isempty(linebuf)) {
        log_nonfatal_error("unexpected end of XDC file\n");
        num_errors++;
    }
    bool report_missing_targets = missing_targets > 0 && ctx->verbose;
    if (report_missing_targets)
        log_info("%d XDC constraint target(s) reference ports or nets that are not in this design and were "
                 "ignored (a board-level XDC normally constrains more pins than a design uses)\n",
                 missing_targets);
    if (num_errors > 0) {
        log_error("Stopping the program after %u errors found in XDC file\n", num_errors);
    }
}

NEXTPNR_NAMESPACE_END
