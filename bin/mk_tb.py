#!/usr/bin/env python3
"""Write an AC testbench for an extracted amplifier layout.

The port order magic emits depends on where the labels sit, and the names differ
between the ALIGN examples (VDD/VSS/ID) and the AnalogGym ones (VDDA/GNDA and a
bias net called VB1, NET1, NET013, ...), so the connection order is built from
the extracted .subckt line rather than assumed. Everything that is not a supply,
an input or the output is taken to be the bias port; there is exactly one on
every amplifier in the suite.

The measurement is the same unity-gain-feedback AC sweep used to compare against
ALIGN: a 1 TH inductor closes the loop at DC so the operating point is set by
feedback, and a 1 TF capacitor injects the signal, so the same deck gives both
the bias point and the small-signal response.
"""
import argparse
import os
import re
import sys

GROUND = ('GNDA', 'VSS', 'GND', 'AVSS')
SUPPLY = ('VDDA', 'VDD', 'AVDD')

DECK = """* {top} -- post-layout AC, unity-gain feedback
* the mismatch switches have to exist before the models are read: AnalogGym's
* corner files reference them inside every model expression and abort without them
.param mc_mm_switch=0
.param mc_pr_switch=0
{modelline}
.include {netlist}
.PARAM vdd_v = {vdd}
.PARAM vcm = {vcm}
.PARAM ib = {ibias}
.PARAM cl = {cload}
V1 vdd 0 'vdd_v'
V2 vss 0 0
Vindc opin 0 'vcm'
Vin signal_in 0 dc 'vcm' ac 1
Lfb vout vout_dc 1T
Cin vout_dc signal_in 1T
Xop {conn} {top}
{bias}
Cl vout 0 'cl'
.meas ac dcgain find vdb(vout) at=0.1
.meas ac ugf when vdb(vout)=0
.meas ac ph find vp(vout) when vdb(vout)=0
.control
ac dec 10 0.1 10G
quit
.endc
.end
"""


def ports(netlist, top):
    for line in open(netlist, errors='ignore'):
        m = re.match(rf'\.subckt\s+{re.escape(top)}\s+(.*)', line, re.I)
        if m:
            return m.group(1).split()
    sys.exit(f'{top} has no .subckt line in {netlist}')


def classify(ps):
    """port -> testbench node, plus the one bias port."""
    node, bias = {}, None
    for p in ps:
        u = p.upper()
        if u in GROUND:
            node[p] = 'vss'
        elif u in SUPPLY:
            node[p] = 'vdd'
        elif u == 'VINP':
            node[p] = 'opin'          # non-inverting input takes the DC level
        elif u == 'VINN':
            node[p] = 'vout_dc'       # inverting input closes the loop
        elif u == 'VOUT':
            node[p] = 'vout'
        else:
            if bias:
                return None, f'more than one unclassified port: {bias}, {p}'
            bias = p
            node[p] = 'ibn'
    missing = [n for n in ('vss', 'vdd', 'opin', 'vout_dc', 'vout')
               if n not in node.values()]
    if missing:
        return None, f'no port maps to {missing} (got {ps})'
    return (node, bias), None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--netlist', required=True, help='extracted SPICE')
    ap.add_argument('--top', required=True)
    ap.add_argument('-o', '--out', required=True)
    ap.add_argument('--models',
                    default='/cad/share/pdk/sky130B/libs.tech/combined/sky130.lib.spice')
    ap.add_argument('--corner', default='tt')
    ap.add_argument('--models-style', choices=['lib', 'include'], default='lib',
                    help="lib picks a corner out of a .lib file (sky130B's "
                         "combined model); include pulls in a corner file "
                         "directly, which is how AnalogGym ships its models")
    ap.add_argument('--vdd', default='1.8')
    ap.add_argument('--vcm', default='0.9')
    ap.add_argument('--ibias', default='10u')
    ap.add_argument('--cload', default='1p')
    ap.add_argument('--bias-from', choices=['vdd', 'vss', 'none'], default='vdd',
                    help="vdd sources the bias current into the port (an NMOS "
                         "mirror diode), vss sinks it (a PMOS mirror)")
    a = ap.parse_args()

    ps = ports(a.netlist, a.top)
    got, why = classify(ps)
    if not got:
        sys.exit(f'{a.top}: {why}')
    node, bias = got
    if bias is None:
        biasline = '* no bias port'
    elif a.bias_from == 'vdd':
        biasline = "Ibias vdd ibn 'ib'"
    elif a.bias_from == 'vss':
        biasline = "Ibias ibn vss 'ib'"
    else:
        biasline = "Vbias ibn 0 'vcm'"
    with open(a.out, 'w') as f:
        modelline = ('.lib %s %s' % (a.models, a.corner) if a.models_style == 'lib'
                     else '.include %s' % a.models)
        f.write(DECK.format(top=a.top, modelline=modelline,
                            netlist=os.path.abspath(a.netlist), vdd=a.vdd,
                            vcm=a.vcm, ibias=a.ibias, cload=a.cload,
                            conn=' '.join(node[p] for p in ps), bias=biasline))
    print(f'{a.out}: ports {ps}'
          + (f', bias {bias} from {a.bias_from}' if bias else ''))


if __name__ == '__main__':
    main()
