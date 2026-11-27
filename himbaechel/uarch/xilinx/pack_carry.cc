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
    int muxcy_count = 0, xorcy_count = 0, trimmed_positions = 0;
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

        // Drop the padding at the end of the chain: positions above the last one whose
        // sum (XORCY O) or carry-out (a MUXCY O load outside the chain) is used.  yosys
        // pads every chain to a multiple of four with constant S/DI, and packing those
        // would pin constant feed-through LUTs into LUT sites nothing reads.  The site's
        // LUTs at dropped positions stay free for other logic: whatever their O6/O5
        // drive into S/DI only reaches carry outputs above the last used one.
        const int n = int(group.muxcys.size());
        int last_used = -1;
        for (int i = 0; i < n; i++) {
            CellInfo *mx = group.muxcys.at(i), *xr = group.xorcys.at(i);
            bool used = false;
            NetInfo *xo = xr ? xr->getPort(id_O) : nullptr;
            if (xo != nullptr && xo->users.entries() > 0)
                used = true;
            NetInfo *mo = mx->getPort(id_O);
            if (mo != nullptr) {
                for (auto &usr : mo->users) {
                    const bool next_in_chain =
                            i + 1 < n && usr.port == id_CI &&
                            (usr.cell == group.muxcys.at(i + 1) || usr.cell == group.xorcys.at(i + 1));
                    if (!next_in_chain)
                        used = true;
                }
            }
            if (used)
                last_used = i;
        }
        if (last_used >= 0 && last_used < n - 1) {
            for (int i = last_used + 1; i < n; i++) {
                CellInfo *mx = group.muxcys.at(i), *xr = group.xorcys.at(i);
                for (IdString port : {id_CI, id_S, id_DI, id_O})
                    mx->disconnectPort(port);
                packed_cells.insert(mx->name);
                if (xr) {
                    for (IdString port : {id_CI, id_LI, id_O})
                        xr->disconnectPort(port);
                    packed_cells.insert(xr->name);
                }
            }
            trimmed_positions += n - 1 - last_used;
            group.muxcys.resize(last_used + 1);
            group.xorcys.resize(last_used + 1);
        }

        groups.push_back(group);
    }
    flush_cells();

    log_info("   Grouped %d MUXCYs and %d XORCYs into %d chains.\n", muxcy_count, xorcy_count, int(root_muxcys.size()));
    if (trimmed_positions > 0)
        log_info("   Dropped %d unused carry positions at chain ends.\n", trimmed_positions);

    // N.B. LUT6 is not a valid type here, as CARRY requires dual outputs
    pool<IdString> lut_types{id_LUT1, id_LUT2, id_LUT3, id_LUT4, id_LUT5};
    // A LUT6 fits on S when DI does not take O5
    pool<IdString> s_lut_types{id_LUT1, id_LUT2, id_LUT3, id_LUT4, id_LUT5, id_LUT6};

    pool<IdString> folded_nets;
    int moved = 0, duplicated = 0, di_bypassed = 0, const_cyinit = 0;
    int di_bypass_mask = 0;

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
                // A constant carry-in comes from the PRECYINIT mux's own 0/1 inputs, not
                // through AX: unconnected is 0 (the mux's all-clear state), 1 is a fasm bit.
                NetInfo *cyinit = c4->getPort(id_CYINIT);
                const bool cyinit_gnd = cyinit && cyinit->name == ctx->id("$PACKER_GND_NET");
                const bool cyinit_vcc = cyinit && cyinit->name == ctx->id("$PACKER_VCC_NET");
                if (cyinit_gnd || cyinit_vcc) {
                    c4->disconnectPort(id_CYINIT);
                    if (cyinit_vcc)
                        c4->attrs[ctx->id("X_CYINIT_VCC")] = Property(1, 1);
                    ++const_cyinit;
                }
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
            auto collect_inputs = [&](CellInfo *lut, pool<IdString> &into) {
                for (int j = 0; j < 6; j++) {
                    NetInfo *ix = lut->getPort(ctx->idf("I%d", j));
                    if (ix)
                        into.insert(ix->name);
                }
            };
            // S comes from the position's O6. DI comes from its O5, which makes the LUT6 a
            // fractured pair sharing at most five inputs with S, or from the position's
            // bypass pin (AX..DX through the xCY0 mux), which leaves the whole LUT6 to S.
            CellInfo *s_drv = nullptr, *di_drv = nullptr;
            pool<IdString> s_drv_inputs, di_drv_inputs;
            if (c4_s && c4_s->driver.cell != nullptr && s_lut_types.count(c4_s->driver.cell->type)) {
                s_drv = c4_s->driver.cell;
                collect_inputs(s_drv, s_drv_inputs);
            }
            if (c4_di && c4_di->users.entries() == 1 && c4_di->driver.cell != nullptr &&
                lut_types.count(c4_di->driver.cell->type)) {
                di_drv = c4_di->driver.cell;
                collect_inputs(di_drv, di_drv_inputs);
            }
            const bool s_drv_is_lut6 = s_drv && s_drv->type == id_LUT6;
            // A DI feed-through on O5 costs no input when its net already enters the LUT6
            // for S (yosys maps a + b to S = a ^ b, DI = a): this is what Vivado does.
            const bool di_shares_s_pin =
                    c4_di != nullptr && (s_drv ? s_drv_inputs.count(c4_di->name) > 0 : c4_di == c4_s);
            pool<IdString> pair_inputs = s_drv_inputs;
            for (IdString ix : di_drv_inputs)
                pair_inputs.insert(ix);
            // Inputs of a fractured S/DI pair, counting one per feed-through
            const int pair_input_count =
                    int(pair_inputs.size()) + (s_drv ? 0 : 1) + (di_drv || di_shares_s_pin ? 0 : 1);
            const bool pair_fits = !s_drv_is_lut6 && pair_input_count <= 5;
            // AX is also the CYINIT source of a chain's first CARRY4
            NetInfo *c4_cyinit = c4->getPort(id_CYINIT);
            const bool x_pin_free = z != 0 || c4_cyinit == nullptr || c4_cyinit == c4_di;
            // An output of this very CARRY4 would leave the site and re-enter it; keep the
            // LUT for those. Other carries sit in other slices.
            auto in_this_carry4 = [&](const CellInfo *cell) {
                if (cell == c4)
                    return true;
                const int first = i - z, last = std::min(i - z + 4, int(grp.muxcys.size()));
                for (int k = first; k < last; k++)
                    if (cell == grp.muxcys.at(k) || cell == grp.xorcys.at(k))
                        return true;
                return false;
            };
            const bool di_from_carry = c4_di && c4_di->driver.cell != nullptr && in_this_carry4(c4_di->driver.cell);
            // Take DI from the bypass pin when O5 would need a feed-through LUT with an input
            // of its own, or when the DI LUT does not fit beside the S LUT. Its driver, if a
            // LUT, stays outside.
            const bool di_on_o5 = pair_fits && (di_drv != nullptr || di_shares_s_pin);
            const bool di_via_x = c4_di != nullptr && x_pin_free && !di_from_carry && !di_on_o5;

            // On a 7-series slice the O6 of the LUT in position z drives the CARRY4 S
            // input, the flip-flop D mux (AFFMUX) and the slice output pin at once.
            // The single-load check below is a packer simplification, not a silicon
            // limit: the LUT can sit in the carry site and its other loads leave
            // through O6. abc9, always on in synth_xilinx since yosys 0.69, makes
            // that sharing common: a counter's bit-0 inverter drives S[0] and the
            // bit-0 flip-flop. Move the LUT in when it is not clustered yet. If an
            // earlier S already absorbed it, duplicate instead: the copy drives only
            // this S and the original keeps its other loads. Either replaces the
            // route-through.
            auto take_shared_s = [&](CellInfo *src) -> CellInfo * {
                if (src->cluster == ClusterId()) {
                    ++moved;
                    return src;
                }
                CellInfo *dup =
                        ctx->createCell(ctx->idf("%s$S_DUP%d", src->name.c_str(ctx), ++autoidx), src->type);
                NetInfo *dup_out = ctx->createNet(ctx->idf("%s$S_DUP%d", c4_s->name.c_str(ctx), ++autoidx));
                for (int j = 0; j < 6; j++) {
                    IdString ip = ctx->idf("I%d", j);
                    const bool source_has_input = src->ports.count(ip);
                    if (!source_has_input)
                        continue;
                    dup->addInput(ip);
                    dup->connectPort(ip, src->getPort(ip));
                }
                dup->addOutput(id_O);
                dup->connectPort(id_O, dup_out);
                dup->params = src->params;
                c4->disconnectPort(ctx->idf("S[%d]", z));
                c4->connectPort(ctx->idf("S[%d]", z), dup_out);
                ++duplicated;
                return dup;
            };

            CellInfo *s_lut = nullptr, *di_lut = nullptr;
            if (di_via_x || c4_di == nullptr) {
                // O5 stays unused, so the S LUT may take all six inputs
                if (s_drv)
                    s_lut = c4_s->users.entries() == 1 ? s_drv : take_shared_s(s_drv);
                if (di_via_x) {
                    di_bypass_mask |= (1 << z);
                    ++di_bypassed;
                }
            } else {
                // S and DI share the position's LUT6 as O6 and O5: at most five distinct
                // inputs, a feed-through counting its one input unless the other LUT has it
                pool<IdString> s_in, di_in;
                CellInfo *s_dup_source = nullptr;
                if (s_drv && !s_drv_is_lut6) {
                    if (c4_s->users.entries() == 1) {
                        s_lut = s_drv;
                        s_in = s_drv_inputs;
                    } else {
                        s_dup_source = s_drv;
                    }
                }
                if (di_drv) {
                    di_lut = di_drv;
                    di_in = di_drv_inputs;
                }
                auto pair_pins = [&](const pool<IdString> &s_pins, bool s_fed_through) {
                    pool<IdString> pins = s_pins;
                    for (IdString ix : di_in)
                        pins.insert(ix);
                    if (s_fed_through && c4_s)
                        pins.insert(c4_s->name);
                    if (!di_lut && c4_di)
                        pins.insert(c4_di->name);
                    return int(pins.size());
                };
                // Only when the inputs fit beside the DI LUT or its feed-through
                if (s_dup_source && pair_pins(s_drv_inputs, false) <= 5) {
                    s_lut = take_shared_s(s_dup_source);
                    s_in = s_drv_inputs;
                }
                if (pair_pins(s_in, s_lut == nullptr) > 5) {
                    // Must use feedthrough for at least one LUT
                    di_lut = nullptr;
                    di_in.clear();
                    if (pair_pins(s_in, s_lut == nullptr) > 5) {
                        s_lut = nullptr;
                        s_in.clear();
                    }
                }
            }
            // If LUTs are nullptr, that means we need a feedthrough lut
            if (!s_lut && c4_s) {
                PortRef pr;
                pr.cell = c4;
                pr.port = ctx->idf("S[%d]", z);
                auto s_feed = feed_through_lut(c4_s, {pr});
                s_lut = s_feed;
            }
            if (!di_lut && c4_di && !di_via_x) {
                PortRef pr;
                pr.cell = c4;
                pr.port = ctx->idf("DI[%d]", z);
                auto di_feed = feed_through_lut(c4_di, {pr});
                di_lut = di_feed;
            }
            if (z == 3 || i == int(grp.muxcys.size()) - 1) {
                if (di_bypass_mask != 0)
                    c4->attrs[ctx->id("X_DI_BYPASS")] = Property(di_bypass_mask, 4);
                di_bypass_mask = 0;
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
        log_info("   Routed %d carry DI inputs through the slice bypass pins.\n", di_bypassed);
    if (const_cyinit > 0)
        log_info("   Took %d constant carry-ins from the PRECYINIT mux.\n", const_cyinit);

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