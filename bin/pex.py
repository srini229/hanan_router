#!/usr/bin/env python3
"""Extract a GDS with parasitic capacitance and write a matching AC testbench.

`ext2spice lvs` gives a device-only netlist: two layouts of the same circuit
extract to identical netlists and simulate identically, which checks
connectivity but says nothing about the routing. Dropping the capacitance
threshold to zero keeps every coupling and ground cap the extractor found, so
the wires a router laid down actually show up in the result.

The port order magic emits depends on where the labels sit, so the testbench is
written from the extracted .subckt line rather than assumed.
"""
import argparse, os, re, subprocess, sys

TB = """* {tag}
.lib {models} tt
.include {netlist}
.PARAM vdd_v = 1.8
.PARAM vcm = 0.9
.PARAM ib = 10u
.PARAM cl = 1p
V1 vdd 0 'vdd_v'
V2 vss 0 0
Vindc opin 0 'vcm'
Vin signal_in 0 dc 'vcm' ac 1
Lfb vout vout_dc 1T
Cin vout_dc signal_in 1T
Xop {conn} {subckt}
Ibias vdd idn 'ib'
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

# unity-gain feedback: the inverting input is driven by the output through Lfb
NODE = {'ID': 'idn', 'VDD': 'vdd', 'VSS': 'vss', 'VOUT': 'vout',
        'VINP': 'opin', 'VINN': 'vout_dc'}


def default_pdk(env=os.environ):
    """The sky130A folder: under $PDK_ROOT when that is set, else where the
    course image keeps it."""
    return os.path.join(env.get('PDK_ROOT', '/cad/share/pdk'), 'sky130A')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--gds', required=True)
    ap.add_argument('--top', required=True)
    ap.add_argument('--work', required=True)
    ap.add_argument('--pdk', default=default_pdk(),
                    help='the sky130A folder (default: $PDK_ROOT/sky130A, here %(default)s)')
    ap.add_argument('--models', default='/cad/share/pdk/sky130B/libs.tech/combined/sky130.lib.spice')
    ap.add_argument('--cthresh', default='0')
    a = ap.parse_args()

    os.makedirs(a.work, exist_ok=True)
    gds = os.path.abspath(a.gds)
    with open(os.path.join(a.work, 'pex.tcl'), 'w') as f:
        f.write(f'gds read {gds}\nload {a.top}\nselect top cell\nport makeall\n'
                f'extract all\next2spice lvs\next2spice cthresh {a.cthresh}\n'
                f'ext2spice -o {a.top}.spice\nquit -noprompt\n')
    subprocess.call(['magic', '-dnull', '-noconsole', '-T',
                     os.path.join(a.pdk, 'libs.tech/magic/sky130A.tech'), 'pex.tcl'],
                    cwd=a.work, stdout=open(os.path.join(a.work, 'magic.log'), 'w'),
                    stderr=subprocess.STDOUT)
    sp = os.path.join(a.work, f'{a.top}.spice')
    if not os.path.exists(sp):
        sys.exit(f'extraction produced nothing; see {a.work}/magic.log')

    ports = None
    for line in open(sp):
        m = re.match(rf'\.subckt {a.top}\s+(.*)', line)
        if m:
            ports = m.group(1).split()
            break
    if not ports:
        sys.exit(f'{a.top} has no .subckt line in {sp}')
    missing = [p for p in ports if p not in NODE]
    if missing:
        sys.exit(f'extracted ports not in the testbench map: {missing} (got {ports})')

    caps = sum(1 for l in open(sp) if re.match(r'C\d|^C.*fF', l) or l.startswith('C'))
    devs = sum(1 for l in open(sp) if 'sky130_fd_pr' in l)
    tb = os.path.join(a.work, 'tb.cir')
    open(tb, 'w').write(TB.format(tag=a.tag if hasattr(a, 'tag') else a.top,
                                  models=a.models, netlist=os.path.abspath(sp),
                                  conn=' '.join(NODE[p] for p in ports), subckt=a.top))
    print(f'{a.work}: {devs} device(s), {caps} parasitic cap(s), ports {ports}')

    out = subprocess.run(['ngspice', '-b', 'tb.cir'], cwd=a.work,
                         capture_output=True, text=True)
    for l in (out.stdout + out.stderr).splitlines():
        if re.search(r'dcgain|ugf|^ph |singular|aborted', l, re.I):
            print('   ', l.strip())


if __name__ == '__main__':
    main()
