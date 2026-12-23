#!/usr/bin/env python3
"""
Checks on the finished layout that the SRAM macros get their power, shape by shape.

    pip install klayout
    python tools/check_sram_power.py runs/wokwi/final <PDK>/ihp-sg13cmos5l

OpenROAD's IR-drop step cannot do it for these macros with LibreLane 3.1.0rc1. The
macro's LEF marks the gap between its VDD! and VDDARRAY! columns as blocked on
Metal4, our VPWR stripes cross that gap, and the step calls this a short (PSM-0043)
and stops. This script looks at the real metal in the GDS instead:

  1. every VPWR stripe over a macro touches VDD! and VDDARRAY! metal only, every
     VGND stripe VSS! metal only, and nothing else;
  2. where a stripe crosses a blocked area outside the macro's pins, the macro has no metal.
"""
import glob
import re
import sys

import klayout.db as kdb

SUPPLY = {"VPWR": {"VDD!", "VDDARRAY!"}, "VGND": {"VSS!"}}
METAL4 = (50, 0)
TOL = 30                                        # nm


def lef_pins(path):
    pins = {}
    for name, body in re.findall(r"\n\s*PIN (\S+)(.*?)END \1", open(path).read(), re.S):
        at = body.find("LAYER Metal4")
        if at >= 0:
            pins[name] = [tuple(map(float, r.split())) for r in re.findall(r"RECT ([\d.\- ]+);", body[at:])]
    return pins


def stripes(path):
    text = open(path).read()
    text = text[text.index("SPECIALNETS"):text.index("END SPECIALNETS")]
    return {block.split()[0]: sorted({(int(x) - int(w) // 2, int(x) + int(w) // 2) for w, x in
                                      re.findall(r"Metal4 (\d+) \+ SHAPE STRIPE \( (\d+) \d+ \)", block)})
            for block in re.split(r"\n\s*- ", text)[1:]}


def main(final, pdk):
    layout = kdb.Layout()
    layout.read(glob.glob(f"{final}/gds/*.gds")[0])
    assert layout.dbu == 0.001
    layer = layout.layer(*METAL4)
    nets, errors, macros = stripes(glob.glob(f"{final}/def/*.def")[0]), 0, 0
    for inst in layout.top_cell().each_inst():
        name, box = inst.cell.name, inst.bbox()
        if not name.startswith("RM_IHPSG13"):
            continue
        macros += 1
        pins = lef_pins(glob.glob(f"{pdk}/**/{name}.lef", recursive=True)[0])
        metal = kdb.Region(inst.cell.begin_shapes_rec(layer)).transformed(inst.trans).merged()
        for net, xs in nets.items():
            over = [(a, b) for a, b in xs if b > box.left and a < box.right]
            touched, wrong, open_ = {}, 0, 0
            for a, b in over:
                hits = set()
                for poly in metal.interacting(kdb.Region(kdb.Box(a, box.bottom, b, box.top))).each():
                    q = poly.bbox()
                    pin = {p for p, rects in pins.items() for r in rects
                           if abs(box.left + r[0] * 1000 - q.left) < TOL and abs(box.left + r[2] * 1000 - q.right) < TOL}
                    hits |= pin
                    wrong += not pin or not pin <= SUPPLY[net]
                open_ += not hits
                for p in hits:
                    touched[p] = touched.get(p, 0) + 1
            missing = SUPPLY[net] - set(touched)
            bad = bool(wrong or open_ or missing)
            errors += bad
            print(f"{'BAD' if bad else 'ok '} {name} at x = {box.left / 1000:.2f} um: {len(over)} {net} stripes reach "
                  + ", ".join(f"{p} ({n})" for p, n in sorted(touched.items()))
                  + f"; {wrong} touch other metal, {open_} touch nothing")
    assert macros, "no SRAM found"
    print("SRAM power: " + ("ERRORS" if errors else f"all {macros} macros connected, no shorts"))
    return errors


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:3]) != 0)
