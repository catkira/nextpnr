/*
 *  nextpnr -- Next Generation Place and Route
 *
 *  Copyright (C) 2022-23  gatecat <gatecat@ds0.me>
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
 *
 */

#ifndef PLACER_STATIC_H
#define PLACER_STATIC_H
#include "log.h"
#include "nextpnr.h"

#include <optional>

NEXTPNR_NAMESPACE_BEGIN

struct StaticRect
{
    StaticRect() : w(0), h(0) {};
    StaticRect(float w, float h) : w(w), h(h) {};
    float w, h;
    float area() const { return w * h; }
};

struct StaticCellGroupCfg
{
    // name of the group for debugging purposes
    IdString name;
    // bel buckets in this group
    pool<BelBucketId> bel_buckets;
    // cell & bel types in this group and the (normalised) area of that cell/bel type
    dict<IdString, StaticRect> cell_area, bel_area;
    // these cells (generally auxilliary CLB cells like RAMW; carry; MUX) are considered to have zero area when part of
    // a macro with other non-zero-area cells
    pool<IdString> zero_area_cells;
    // size of spacers to insert
    StaticRect spacer_rect{0.5, 0.5};
};

struct PlacerStaticCfg
{
    PlacerStaticCfg(Context *ctx);

    // These cell types will be randomly locked to prevent singular matrices
    pool<IdString> ioBufTypes;
    // Nets driven by these cell types will be ignored
    pool<IdString> glbBufTypes;
    int hpwl_scale_x = 1;
    int hpwl_scale_y = 1;
    bool timing_driven = false;
    // Optional: legalise (and refine) the logic from the global placement's positions
    // (bel grid coordinates of cells outside macros and of macro roots) instead of the
    // built-in greedy legaliser and placer1 refinement
    std::function<bool(const dict<IdString, std::pair<float, float>> &)> legalise_logic;
    // Global placement ends at this logic overlap (or twice it, after 50 iterations without progress)
    float logic_overlap_target = 0.1;
    bool overlap_target_given = false; // on the command line, rather than the default
    // Optional routability map (x y factor per bel-grid tile): logic cells are inflated by it once
    // the overlap falls below 30%
    std::string inflate_map;
    // Or by the routing demand estimated from the placement (RUDY), up to 1 + rudy_inflate
    float rudy_inflate = 0;
    bool rudy_inflate_given = false;
    // Dark nodes (fixed charge where a group has no bels) for logic groups as well, and overlap
    // measured against each tile's own capacity
    bool dark_logic = false;
    // Legalise the logic with HeAP's legaliser and refine it with HeAP's refinement
    // (Arch::place sets legalise_logic for this)
    bool heap_legalise = false;
    // for calculating timing estimates based on distance
    // estimate = c + mx*dx + my * dy
    delay_t timing_c = 100, timing_mx = 100, timing_my = 100;
    // groups of cells that should be placed together.
    // groups < logic_groups are logic like LUTs and FFs, further groups for BRAM/DSP/misc
    std::vector<StaticCellGroupCfg> cell_groups;
    int logic_groups = 2;

    // this is an optional callback to override the area of a cell e.g. based on configuration
    std::function<std::optional<StaticRect>(Context *, const CellInfo *)> get_cell_area_override =
            [](Context *, const CellInfo *) { return std::optional<StaticRect>{}; };

    // override the default delay estimation formula (we can't use predictDelay because we don't have concrete bels)
    std::function<delay_t(Context *, const PlacerStaticCfg &, Loc, IdString, Loc, IdString)> predict_delay;
};

extern bool placer_static(Context *ctx, PlacerStaticCfg cfg);
NEXTPNR_NAMESPACE_END
#endif