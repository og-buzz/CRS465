"""Build the C500 GPIO wiring sheet (HTML) from the manual's own pin table."""
import html
import pathlib
import re
import sys

# The manual's text is not in the repo: scripts/fetch-manuals.sh puts it in docs/text/.
SRC = pathlib.Path(__file__).resolve().parent.parent / "text" / "C500CControllerUserGuide.txt"
lines = open(SRC).read().split("\n")[1927:2006]
rows = []
for line in lines:
    m = re.match(r"\s*(\d+)\s+\((\d+)\)\s+(\S+)", line)
    if m:
        rows.append((int(m.group(1)), int(m.group(2)), m.group(3)))
assert sorted(r[0] for r in rows) == list(range(1, 51))
assert sorted(r[1] for r in rows) == list(range(1, 51))


def describe(sig):
    if sig == "+24":
        return "+24 V", "supply", "+24 V from inside the controller (optional source)"
    if sig == "IPW":
        return "IPW", "supply", "Isolated power in, 24 to 40 V DC, external"
    if sig == "IRT":
        return "IRT", "supply", "Return for IPW (external supply)"
    if sig == "Gnd":
        return "GND", "supply", "Ground return for the internal +24 V"
    if sig == "RLY":
        return "RLY", "relay", "Relay common, all four relays; front-panel fuse 2 A"
    if sig == "Shield":
        return "Shield", "other", "Cable shield"
    if sig == "N/C":
        return "N/C", "other", "Not connected"
    if sig.startswith("Analogln"):
        n = sig[-1]
        return f"AnalogIn{n}", "analog", f"Analog input {n}"
    m = re.fullmatch(r"GPI(\d+)", sig)
    if m:
        return sig, "input", f"Input #{int(m.group(1)) + 1} (opto)"
    m = re.fullmatch(r"GPO(\d+)", sig)
    if m:
        return sig, "output", f"Output #{int(m.group(1)) + 1} (opto, 50 mA max)"
    m = re.fullmatch(r"GPO(\d+)(NC|NO)", sig)
    if m:
        kind = "normally closed" if m.group(2) == "NC" else "normally open"
        return sig, "relay", f"Output #{m.group(1)} relay, {kind} (3 A)"
    raise ValueError(sig)


rows.sort()
table_rows = []
for std, ctrl, sig in rows:
    name, kind, desc = describe(sig)
    table_rows.append(
        f'<tr class="{kind}"><td class="t">{std}</td><td class="c">({ctrl})</td>'
        f'<td class="s">{html.escape(name)}</td><td class="d">{html.escape(desc)}</td>'
        f'<td class="f"></td></tr>'
    )

HEAD = """<tr><th class="t">Term.<br><span>D-sub pin</span></th><th class="c">CRS<br><span>pin</span></th>
<th class="s">Signal</th><th class="d">What the manual says it is</th><th class="f">Function in this cell (fill in)</th></tr>"""

page1 = "\n".join(table_rows[:25])
page2 = "\n".join(table_rows[25:])

doc = f"""<!doctype html>
<html><head><meta charset="utf-8"><title>C500 GPIO wiring sheet</title>
<style>
@page {{ size: letter; margin: 0.4in 0.45in; }}
* {{ box-sizing: border-box; }}
body {{ font-family: "DejaVu Sans", Arial, sans-serif; color: #111; margin: 0; font-size: 9.5pt; }}
h1 {{ font-size: 15pt; margin: 0 0 2pt 0; }}
.sub {{ color: #444; margin: 0 0 6pt 0; font-size: 9pt; }}
.facts {{ display: grid; grid-template-columns: 1fr 1fr; gap: 2pt 14pt; margin: 0 0 8pt 0; font-size: 8.6pt; line-height: 1.3; }}
.facts div {{ padding-left: 8pt; text-indent: -8pt; }}
.facts b {{ font-weight: 700; }}
table {{ width: 100%; border-collapse: collapse; table-layout: fixed; }}
th, td {{ border: 0.8pt solid #555; padding: 0 5pt; vertical-align: middle; }}
th {{ background: #222; color: #fff; font-size: 8.5pt; text-align: left; height: 24pt; line-height: 1.15; }}
th span {{ font-weight: 400; font-size: 7.5pt; color: #ddd; }}
td {{ height: 22.5pt; }}
td.t {{ font-size: 14pt; font-weight: 700; text-align: center; }}
td.c {{ text-align: center; color: #333; }}
td.s {{ font-family: "DejaVu Sans Mono", monospace; font-size: 9pt; font-weight: 700; }}
td.d {{ font-size: 8.5pt; line-height: 1.2; }}
th.t, th.c {{ text-align: center; }}
col.t {{ width: 8%; }} col.c {{ width: 6%; }} col.s {{ width: 13%; }} col.d {{ width: 36%; }} col.f {{ width: 37%; }}
tr.input td.s, tr.input td.t {{ background: #e6f0fb; }}
tr.output td.s, tr.output td.t {{ background: #e9f6e9; }}
tr.relay td.s, tr.relay td.t {{ background: #fdf0dc; }}
tr.supply td.s, tr.supply td.t {{ background: #f6e3e3; }}
tr.analog td.s, tr.analog td.t {{ background: #efe8f8; }}
tr.other td.s, tr.other td.t {{ background: #eeeeee; }}
.page {{ page-break-after: always; }}
.page:last-child {{ page-break-after: auto; }}
.foot {{ margin-top: 6pt; font-size: 7.8pt; color: #333; line-height: 1.3; }}
.head2 {{ font-size: 11pt; font-weight: 700; margin: 0 0 6pt 0; }}
.fill {{ margin-top: 8pt; font-size: 8.6pt; }}
.fill span {{ display: inline-block; border-bottom: 0.8pt solid #555; width: 2.1in; margin-right: 14pt; }}
</style></head><body>

<div class="page">
<h1>C500 controller GPIO port: wiring sheet</h1>
<div class="sub">CRS A465 cell. Port on the controller: female DD-50S (50-pin D-sub, rows of 17, 16, 17).
Breakout: Phoenix Contact FLKM-D50 SUB/S/MKKDS (item 2304584), male D-sub pin strip. Sheet made 2026-11-29.</div>
<div class="facts">
<div>&bull; <b>Terminal</b> is the standard D-sub pin number. Check that the breakout's terminal marks are D-sub pin numbers before wiring.</div>
<div>&bull; <b>CRS pin</b> (in brackets) is the controller's own ribbon-cable numbering, as the manual prints it. The two schemes differ.</div>
<div>&bull; <b>Inputs</b>: 16, optically isolated, powered from IPW (external 24 to 40 V, return IRT) or from the internal +24 V.</div>
<div>&bull; <b>Outputs</b>: 12 opto outputs, 50 mA each; 4 relays with NC and NO contacts, 3 A, sharing RLY, fused 2 A on the front panel.</div>
</div>
<table>
<colgroup><col class="t"><col class="c"><col class="s"><col class="d"><col class="f"></colgroup>
<thead>{HEAD}</thead>
<tbody>
{page1}
</tbody></table>
</div>

<div class="page">
<div class="head2">C500 controller GPIO port: terminals 26 to 50</div>
<table>
<colgroup><col class="t"><col class="c"><col class="s"><col class="d"><col class="f"></colgroup>
<thead>{HEAD}</thead>
<tbody>
{page2}
</tbody></table>
<div class="fill"><span>&nbsp;</span>Supply used for the inputs (IPW, or internal +24 V)<br><br>
<span>&nbsp;</span>Wired by / date</div>
<div class="foot">Source: CRS C500C Controller User Guide (UMI-33-CON), pages 47 to 50: Table 6 and Figure 20, the circuit
diagram, which also gives the 2 A 250 V front-panel fuse on the relay common. Signal names are as the manual prints them;
it calls the opto outputs GPO0 to GPO11 (#1 to #12) and the relays GPO13 to GPO16 (#13 to #16), with no GPO12.
This cell's controller is a C500, not a C500C, and no C500 manual has been found: confirm the connector has 50 pins in
rows of 17, 16 and 17 before wiring.</div>
</div>

</body></html>
"""
open(sys.argv[1], "w").write(doc)
print("rows", len(rows))
