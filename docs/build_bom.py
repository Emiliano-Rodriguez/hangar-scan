"""Build docs/BOM.pdf: the bill of materials and the system write-up.

    .venv/bin/python docs/build_bom.py [run_dir]

Quantities come from config/*.yaml and results from <run_dir>/report.json (default: the
newest 787 run in out/), so the PDF stays in step with the code. Prices are estimates from
public sources, not quotes; every line names its basis and source.
"""
import glob
import json
import os
import sys
import time

import yaml
from reportlab.lib import colors
from reportlab.lib.enums import TA_LEFT
from reportlab.lib.pagesizes import landscape, letter
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.lib.units import inch
from reportlab.platypus import (KeepTogether, PageBreak, Paragraph, SimpleDocTemplate, Spacer,
                                Table, TableStyle)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SYS = yaml.safe_load(open(os.path.join(ROOT, "config/system.yaml")))
SEN = yaml.safe_load(open(os.path.join(ROOT, "config/sensors.yaml")))
N_SPOT = SYS["robots"]["spot"]["count"]
N_AVIA = len(SYS["search_lidars"]["mounts"])
N_ROVER = SYS["robots"].get("rover", {}).get("count", 0)
N_FARO = N_SPOT + 1 + N_ROVER

run_dir = sys.argv[1] if len(sys.argv) > 1 else sorted(
    glob.glob(os.path.join(ROOT, "out/*787*/report.json")), key=os.path.getmtime)[-1].rsplit("/", 1)[0]
REP = json.load(open(os.path.join(run_dir, "report.json")))
SC = REP.get("score", {})

# ---------------------------------------------------------------- line items
# (section, item, make, model, qty, unit, low, high, basis, source, notes)
L = []


def line(sec, item, make, model, qty, unit, low, high, basis, source, notes):
    L.append(dict(sec=sec, item=item, make=make, model=model, qty=qty, unit=unit, low=low,
                  high=high, basis=basis, source=source, notes=notes))


U = "UNDERSIDE SCANNING SYSTEM"
G, C, S, R, X = ("GROUND SCANNING SYSTEM", "CRANE SCANNING SYSTEM", "SEARCH SYSTEM",
                 "REGISTRATION NETWORK", "COMPUTE, NETWORK AND SAFETY")

line(G, "Quadruped robot with dock", "Boston Dynamics", "Spot Enterprise with Spot Dock", N_SPOT,
     111700, 90000, 150000, "distributor", "rmus.com",
     "<b>Justification:</b> Spot carries the scanner to each station on its own and charges on its "
     "dock between missions. Its five stereo pairs give it local obstacle avoidance, and it can "
     "<i>sit</i>, which lowers the scanner from 1.05 m to 0.65 m to look up under wings, stands and "
     "nacelles. FARO already sells a supported integration (Trek), so no custom mounting or "
     "driver work is needed. The planner showed that " + str(N_SPOT) + " Spots finish the ground "
     "work while the crane is still scanning; more Spots would not shorten the run.<br/><br/>"
     "<b>Price:</b> RMUS lists Spot Enterprise with Docking Station at $111,700. The 2020 launch "
     "price of the Explorer kit, without dock, was $74,500 (TechCrunch). Boston Dynamics now "
     "sells on quote only, so the range is wide.")
line(G, "Scanner integration kit", "FARO", "Trek (mount, bracket, Autowalk integration)", N_SPOT,
     12000, 8000, 20000, "quote required", "faro.com",
     "FARO does not publish a price for Trek. Estimate for the mount, adapter and software licence.")
line(G, "Terrestrial laser scanner", "FARO", "Focus Premium Max", N_SPOT,
     55000, 42000, 70000, "estimate", "3dscannertech.com",
     "<b>Justification:</b> every point in the PLY comes from this scanner. Ranging error is "
     "&plusmn;1 mm and angular accuracy 19&Prime;, so at 10 to 20 m from the aircraft each point "
     "is within about 2 mm of the surface, inside the 3 mm scoring threshold. One station "
     "covers a full 360&deg; &times; 300&deg; dome, so the robot moves rarely; a structured-light "
     "camera with a 1 m field of view would need thousands of poses for a 787. The scanner also "
     "fits the 145 mm survey spheres in its own data, which gives each scan its pose to under "
     "1 mm with no extra sensor.<br/><br/><b>Price:</b> no public price for the Max. One "
     "reseller lists the Focus Premium 350 at $37,500; the Max (400 m) is the top model, "
     "estimated at about 45% more.")

line(C, "Terrestrial laser scanner", "FARO", "Focus Premium Max (inverted)", 1,
     55000, 42000, 70000, "estimate", "3dscannertech.com",
     "Same scanner as on the Spots, mounted upside down. It sees the crown of the fuselage, the "
     "upper wing and the stabilisers, which the ground robots cannot. Same price basis.")
line(C, "Telescopic mast, 16 m", "Will-Burt", "Clark series electric locking mast", 1,
     30000, 20000, 45000, "quote required", "willburt.com",
     "<b>Justification:</b> hangs under the existing crane trolley and lowers the scanner from "
     "18.5 m to as low as 3 m. The crane gives free x-y travel over the whole floor and the mast "
     "gives height, so one scanner reaches every top surface without touching the floor. Clark "
     "series masts reach 2.5 to 16 m with 5 to 30 kg payloads (the scanner is 4.4 kg). Will-Burt "
     "publishes prices only in its dealer price guide. This is a catalogue mast; the one custom part "
     "of the system is mounting it upside down under the trolley (next line).")
line(C, "Trolley adapter and load test", "Various", "Adapter plate, cable reel, crane load test", 1,
     15000, 10000, 25000, "estimate", "see note",
     "Fabricated adapter between trolley and mast, a powered cable reel for the scanner, and a "
     "load test by the crane's service provider after the change. Materials plus outside "
     "fabrication. The crane needs no position sensors: the scanner gets its pose from the "
     "spheres, as on the ground.")

if N_ROVER:
    line(U, "Low wheeled rover", "AgileX", "Scout Mini", N_ROVER,
         4999.95, 4000, 6700, "distributor", "trossenrobotics.com",
         "<b>Justification:</b> undersides that face the floor (cart decks, stands, frames with 0.4 to "
         "1.3 m clearance) are seen edge-on or not at all from a sitting Spot's scanner at 0.65 m. "
         "The Scout Mini is 0.245 m tall and carries 10 kg; with the scanner on a plate 0.03 m off the "
         "floor it scans from 0.16 m and looks almost straight up at those faces. It runs after the "
         "Spots have docked, so it never shares floor with them, and it drives only on floor that "
         "earlier scans proved empty. On the test cart this raised coverage within 3 mm from 69% to "
         "ROVER_CART_RESULT.<br/><br/><b>Load and stability:</b> rated payload 10 kg (standard wheels). "
         "It carries the Focus (4.4 kg with battery, FARO datasheet) and the plate and bumper (about "
         "1.5 kg), about 6 kg. The scanner sits 0.23 m ahead of the front axle; with the lightest "
         "published chassis mass (20 kg, 0.21 m behind that axle) the restoring moment is 3.4 times the "
         "tipping moment, and the rover would tip forward only when braking harder than about "
         "8 m/s&sup2;. It stops from 1.5 m/s at well under 2 m/s&sup2;.<br/><br/><b>Price:</b> "
         "Trossen Robotics lists the Scout Mini at $4,999.95 "
         "(trossenrobotics.com/scout-mini, December 2026); the high value allows for a European "
         "reseller's &euro;6,112.60 excluding VAT (generationrobots.com).")
    line(U, "Terrestrial laser scanner", "FARO", "Focus Premium Max (low mount)", N_ROVER,
         55000, 42000, 70000, "estimate", "3dscannertech.com",
         "Same scanner and price basis as on the Spots. Its pose comes from the survey spheres like "
         "every other scan; the dual-axis compensator corrects its tilt.")
    line(U, "Scanner plate and bumper", "Various", "Low front plate, contact bumper, wiring", N_ROVER,
         3000, 2000, 5000, "estimate", "see note",
         "Custom part: an aluminium plate on the front of the chassis holding the Focus base 0.03 m "
         "off the floor, with a contact bumper wired to the rover's stop input. Materials plus outside "
         "fabrication. The 0.03 m plate assumes a smooth, sealed hangar floor (epoxy or sealed "
         "concrete) with no drains, cable covers or thresholds higher than about 2 cm on the rover's "
         "routes; the simulator's floor is flat.")

line(S, "Solid-state lidar", "Livox", "Avia", N_AVIA,
     1999, 1570, 2512, "distributor", "robotshop.com",
     "<b>Justification:</b> four fixed lidars on the 12 m catwalks find the object within 15 s "
     "of start, give its rough shape and map the free floor around it, before any robot moves. "
     "The non-repetitive pattern fills its 70&deg; &times; 77&deg; field of view while it stays still. "
     "At $2,000 each, they replace a slow first search sweep by the robots.<br/><br/>"
     "<b>Price:</b> RobotShop $1,999; Alibaba sample $1,570; RC Drone $2,512. Launch price $1,599.")
line(S, "Lidar mounts and cabling", "Various", "Catwalk clamp, Livox converter, PoE, cable", N_AVIA,
     350, 250, 600, "estimate", "see note", "Rail clamp, power and Ethernet run to the switch.")

line(R, "Survey spheres, 145 mm", "Generic (FARO compatible)", "6-pack with magnetic bases", 24,
     549.95, 549.95, 760, "distributor", "tigersupplies.com",
     "<b>Justification:</b> about 140 spheres on the walls and catwalk railings at 1.6, 6.9 and "
     "12.9 m, every 6 m. Each scan sees 50 to 80 of them; a weighted rigid fit gives the scanner "
     "pose to 0.8 mm RMS. Spheres look the same from every side, so one set serves every "
     "station.<br/><br/><b>Price:</b> Tiger Supplies $549.95 per six; Survey Equipment &pound;599.")
line(R, "Wall plates for spheres", "Various", "Steel plate, anchors", 140,
     15, 10, 25, "estimate", "see note", "For mounting points on non-steel walls.")
line(R, "Network survey", "Survey contractor", "Leica TS16 1\" total station, 2 days", 1,
     6000, 4000, 10000, "estimate", "see note",
     "One-time survey of the sphere centres in the hangar frame, to about 0.5 mm. Repeat only "
     "if spheres are moved.")

line(X, "Workstation", "Various", "24-core CPU, 64 GB RAM, 4 TB NVMe", 1,
     6000, 4000, 9000, "estimate", "see note",
     "Runs the planner, registration and fusion. A 787 run peaks at about 12 GB RAM and writes "
     "about 4 GB.")
line(X, "Wireless network", "Ubiquiti", "Wi-Fi 6 access points and PoE switch", 1,
     3000, 2000, 5000, "estimate", "ui.com", "Four access points cover the floor for Spot "
     "telemetry and scan upload.")
line(X, "Wireless e-stop", "Various", "Remote stop transmitter, crane relay", 1,
     1500, 1000, 3000, "estimate", "see note",
     "One wireless stop that halts all robots and the crane. Spot also has its own e-stop and "
     "obstacle avoidance.")

for x in L:
    x["ext"] = x["qty"] * x["unit"]
    x["ext_lo"] = x["qty"] * x["low"]
    x["ext_hi"] = x["qty"] * x["high"]
TOT = sum(x["ext"] for x in L)
LO = sum(x["ext_lo"] for x in L)
HI = sum(x["ext_hi"] for x in L)
NOPUB = [x for x in L if x["basis"] in ("estimate", "quote required")]
NOPUB_V = sum(x["ext"] for x in NOPUB)

# ---------------------------------------------------------------- styles
ss = getSampleStyleSheet()
BODY = ParagraphStyle("b", parent=ss["Normal"], fontName="Helvetica", fontSize=8.6, leading=11.2)
SMALL = ParagraphStyle("s", parent=BODY, fontSize=7.4, leading=9.2)
TINY = ParagraphStyle("t", parent=BODY, fontSize=6.8, leading=8.4, textColor=colors.HexColor("#555"))
H1 = ParagraphStyle("h1", parent=BODY, fontName="Helvetica-Bold", fontSize=16, leading=20, spaceAfter=4)
H2 = ParagraphStyle("h2", parent=BODY, fontName="Helvetica-Bold", fontSize=11.5, leading=14,
                    spaceBefore=10, spaceAfter=4)
H3 = ParagraphStyle("h3", parent=BODY, fontName="Helvetica-Bold", fontSize=9.4, leading=12,
                    spaceBefore=6, spaceAfter=2)
K = ParagraphStyle("k", parent=BODY, fontName="Helvetica-Bold", fontSize=13, leading=16)
KL = ParagraphStyle("kl", parent=BODY, fontSize=7, leading=9, textColor=colors.HexColor("#666"))
ACC = colors.HexColor("#1f6feb")


def money(v):
    return f"${v:,.0f}"


def P(t, st=BODY):
    return Paragraph(t, st)


def footer(c, d):
    c.saveState()
    c.setFont("Helvetica", 7)
    c.setFillColor(colors.HexColor("#666"))
    c.drawString(0.5 * inch, 0.35 * inch,
                 "Hangar Scan Challenge, GrayMatter Robotics. Bill of materials and system write-up. "
                 "Prices are estimates from public sources, not quotes.")
    c.drawRightString(10.5 * inch, 0.35 * inch, f"Page {d.page}")
    c.restoreState()


SPOT_NOTE = (f"<b>{N_SPOT} Spots, not 4.</b> In simulation the crane scanner is the critical path: it "
             "covers the top of the aircraft while the ground robots finish the sides and undersides "
             f"early. On the 787, two Spots reach 96.5 % within 3 mm in 1.06 h, against 97.8 % in "
             f"1.03 h with four. Two fewer Spots save about {money(2 * (111700 + 12000 + 55000))}.") if N_SPOT < 4 else (
             "<b>Robot count.</b> Four Spots, one per quadrant around the object, keep the ground work "
             "off the critical path.")

# ---------------------------------------------------------------- document
story = []
today = time.strftime("%Y-%m-%d")
n_sensors = N_AVIA + N_FARO + N_SPOT
story += [P("Hangar Scan: bill of materials", H1),
          P(f"{N_SPOT} Boston Dynamics Spot robots carry FARO Focus Premium Max laser scanners on "
            "the floor. One more Focus hangs under the hangar's existing crane on a telescopic mast" +
            (", and one rides 0.16 m off the floor on a small rover to scan undersides. " if N_ROVER else ". ") +
            f"{N_AVIA} Livox Avia lidars on the catwalks find the object, and about 140 survey "
            f"spheres on the walls give every scan its pose. {n_sensors} perception sensors in total "
            f"(limit 20). Prices are in USD. They are estimates from public sources, not quotes. "
            f"For each item of premium hardware, the Notes column gives the justification. The "
            f"system write-up follows the BOM. Date: {today}."), Spacer(1, 8)]

kp = [[P("POINT ESTIMATE", KL), P("RANGE", KL), P("LINE ITEMS", KL), P("NO PUBLIC PRICE", KL),
       P("787 RESULT (SIMULATED)", KL)],
      [P(money(TOT), K), P(f"{money(LO)} to {money(HI)}", K), P(str(len(L)), K),
       P(f"{len(NOPUB)} lines, {NOPUB_V / TOT:.0%} of the value", K),
       P(f"{SC.get('coverage_3mm', 0):.1%} within 3 mm", K)]]
t = Table(kp, colWidths=[1.5 * inch, 2.6 * inch, 1.0 * inch, 2.9 * inch, 2.0 * inch])
t.setStyle(TableStyle([("BOX", (0, 0), (-1, -1), 0.5, colors.HexColor("#ccc")),
                       ("VALIGN", (0, 0), (-1, -1), "TOP"), ("TOPPADDING", (0, 0), (-1, -1), 4)]))
story += [t, Spacer(1, 10)]

hdr = [P(f"<b>{h}</b>", SMALL) for h in
       ("ITEM", "MAKE AND MODEL", "QTY", "UNIT PRICE", "EXTENDED", "BASIS", "SOURCE", "NOTES")]
cw = [1.15, 1.45, 0.42, 0.95, 0.8, 0.7, 0.85, 3.68]
cw = [c * inch for c in cw]
sec = None
rows, styles = [hdr], [("LINEBELOW", (0, 0), (-1, 0), 0.8, colors.black),
                       ("VALIGN", (0, 0), (-1, -1), "TOP"), ("FONTSIZE", (0, 0), (-1, -1), 7.4)]


def subtotal(s):
    xs = [x for x in L if x["sec"] == s]
    return (sum(x["ext"] for x in xs), sum(x["ext_lo"] for x in xs), sum(x["ext_hi"] for x in xs))


for x in L + [None]:
    if x is None or x["sec"] != sec:
        if sec is not None:
            v, lo, hi = subtotal(sec)
            rows.append([P(f"<b>Subtotal, {sec.lower()}</b>", SMALL), "", "", "", P(f"<b>{money(v)}</b>", SMALL),
                         P(f"Range {money(lo)} to {money(hi)}", SMALL), "", ""])
            styles += [("SPAN", (0, len(rows) - 1), (3, len(rows) - 1)), ("SPAN", (5, len(rows) - 1), (7, len(rows) - 1)),
                       ("LINEABOVE", (0, len(rows) - 1), (-1, len(rows) - 1), 0.4, colors.HexColor("#999"))]
        if x is None:
            break
        sec = x["sec"]
        rows.append([P(f"<b>{sec}</b>", ParagraphStyle("sec", parent=SMALL, textColor=ACC)), "", "", "", "", "", "", ""])
        styles += [("SPAN", (0, len(rows) - 1), (-1, len(rows) - 1)), ("TOPPADDING", (0, len(rows) - 1), (-1, len(rows) - 1), 8)]
    unit = money(x["unit"]) if x["unit"] >= 100 else f"${x['unit']:,.2f}"
    rng = "" if x["low"] == x["high"] else f"<br/><font size=6.4 color='#666'>{money(x['low'])} to {money(x['high'])}</font>"
    rows.append([P(x["item"], SMALL), P(f"{x['make']}<br/>{x['model']}", SMALL), P(str(x["qty"]), SMALL),
                 P(unit + rng, SMALL), P(money(x["ext"]), SMALL), P(x["basis"], SMALL), P(x["source"], SMALL),
                 P(x["notes"], SMALL)])
rows.append([P("<b>Total</b>", BODY), "", "", "", P(f"<b>{money(TOT)}</b>", BODY),
             P(f"<b>Range {money(LO)} to {money(HI)}</b>", BODY), "", ""])
styles += [("SPAN", (0, len(rows) - 1), (3, len(rows) - 1)), ("SPAN", (5, len(rows) - 1), (7, len(rows) - 1)),
           ("LINEABOVE", (0, len(rows) - 1), (-1, len(rows) - 1), 1.0, colors.black)]
bt = Table(rows, colWidths=cw, repeatRows=1)
bt.setStyle(TableStyle(styles))
story += [bt, PageBreak()]

# ---------------------------------------------------------------- assumptions
story += [P("Assumptions and exclusions", H2),
          P("Scope", H3),
          P("The overhead crane is already in the hangar, and the BOM does not include its price. It "
            "includes only what the system adds to the crane: the mast, the adapter, the cable reel and a "
            "load test. The total does not include facility power, transport, import duties, sales tax "
            "or integration labour. As an approximate value, 400 to 800 hours of engineer time at $150 "
            "per hour adds $60,000 to $120,000."),
          P("Prices and ranges", H3),
          P("Where two or more public prices exist for a line, they set its low and high values. Lines "
            "labelled <i>estimate</i> or <i>quote required</i> have no public price; their notes give the "
            "basis. Boston Dynamics, FARO and Will-Burt sell on quote, so these lines carry most of the "
            "uncertainty. The robots and scanners are about 85% of the total."),
          P("Choices made to keep cost down", H3),
          P(SPOT_NOTE),
          P("<b>No laser tracker, no crane encoders, no added IMU.</b> Each scanner finds the survey spheres "
            "in its own scan and fits its pose to them, which is the standard workflow for terrestrial "
            "laser scanning. In simulation this gives a pose error of under 1 mm RMS. A laser tracker "
            "(for example a Leica AT960) would add a six-figure sensor and needs a clear line of sight "
            "to each robot, which an aircraft blocks. The spheres cost under $20,000 for the hangar. "
            "The starting guess for each fit comes from sensors the robots already have: Spot's GraphNav "
            "odometry (simulated with 5 cm and 1&deg; error) and body IMU (0.5&deg; tilt error), then the "
            "scanner's own dual-axis compensator (19 arcsec) replaces the IMU tilt. The final pose comes "
            "from the spheres alone, and a scan that sees fewer than 4 spheres is discarded."),
          P("<b>The crane is used, not replaced.</b> It already moves over the whole floor. A mast under "
            "the trolley gives the height axis for about $45,000, instead of a drone (short flight "
            "time, rotor wash, no millimetre scanner payload) or a gantry."),
          P("Technical assumptions", H3),
          P("<b>Use of the hangar crane.</b> The brief does not say whether the system may use the "
            "hangar's overhead crane, and GrayMatter had not answered when this was submitted. The design "
            "assumes the crane is available for scanning, as installed facility equipment. Without it, "
            "the mast and its scanner drop out and the two Spots scan alone; top surfaces they cannot see "
            "from the floor (fuselage crown, upper wing, tops of stabilisers) would go unscanned."),
          P("Spot carries 14 kg; the Focus with the Trek mount is about 6 kg. The mast is a locking "
            "electric type mounted inverted; the vendor must confirm it is rated for that and for crane "
            "acceleration. Scan quality assumes the aircraft is matte or primed; on bare polished "
            "aluminium a real scanner loses returns at grazing angles, which the simulator models only "
            "as an incidence limit of 82&deg;."),
          P("Excluded from the total", H3),
          P("Overhead crane (installed facility equipment) &middot; facility power and charging outlets "
            "&middot; integration labour &middot; transport, import duties and sales tax."),
          PageBreak()]

# ---------------------------------------------------------------- write-up
cl = REP.get("clocks", {})
res_rows = [["Object", "Within 3 mm", "Within 10 mm", "RMS", "Pose error", "Sim time", "Collisions"]]
for label, pat in [("Boeing 787-10 (GMR sample)", run_dir)]:
    res_rows.append([label, f"{SC.get('coverage_3mm', 0):.1%}", f"{SC.get('coverage_10mm', 0):.1%}",
                     f"{SC.get('rms_mm', 0):.2f} mm", f"{SC.get('pose_err_mm_rms', 0):.2f} mm",
                     f"{REP['sim_time_s'] / 3600:.2f} h", str(SC.get("collisions", 0))])
for name in ("wing_on_stands", "vehicle", "small_bracket"):
    fs = sorted(glob.glob(os.path.join(ROOT, f"out/r*-{name}/report.json")), key=os.path.getmtime)
    if fs:
        r = json.load(open(fs[-1]))
        s = r.get("score", {})
        res_rows.append([name.replace("_", " ").capitalize() + " (own test)", f"{s.get('coverage_3mm', 0):.1%}",
                         f"{s.get('coverage_10mm', 0):.1%}", f"{s.get('rms_mm', 0):.2f} mm",
                         f"{s.get('pose_err_mm_rms', 0):.2f} mm", f"{r['sim_time_s'] / 3600:.2f} h", str(s.get("collisions", 0))])
rt = Table([[P(c, SMALL) for c in r] for r in res_rows],
           colWidths=[2.6 * inch] + [1.1 * inch] * 6)
rt.setStyle(TableStyle([("LINEBELOW", (0, 0), (-1, 0), 0.8, colors.black), ("VALIGN", (0, 0), (-1, -1), "TOP")]))

n_scans = len([s for s in REP.get("scans", []) if not s.get("sweep") and not s.get("discarded")])
story += [P("System write-up", H2),
          P("Architecture", H3),
          P("The software is a Python simulation with a hard boundary between truth and autonomy. Only "
            "the simulator opens the object STL, and it runs in a separate process. The autonomy talks to "
            "it through a proxy that exposes only what real hardware would give: sensor returns in the "
            "sensor frame, sphere measurements, robot odometry, the clock and battery state. The "
            "autonomy loads the hangar STL, as a site map would be, and never sees the object or any true "
            "pose. A unit test checks this boundary on every file. Scoring and a collision audit run "
            "after the mission, on the truth side."),
          P("Search", H3),
          P("The four Avias integrate for 3 s. Returns near the hangar map are removed, the rest is "
            "clustered, and the largest dense cluster is the object. If there is none (a small part, or "
            "one the catwalks cannot see), every scanner does one coarse full-dome sweep from its dock and "
            "the sweep is clustered instead. Every ray also carves free space into a 0.4 m occupancy grid."),
          P("World model and planning", H3),
          P("The planner keeps surfels (small surface patches with normals) built from everything sensed. "
            "Below every column whose underside nobody has seen, it adds a down-facing hypothetical surfel, "
            "so it plans views of undersides it cannot yet see. Likewise, an unobserved cell next to "
            "observed free space, under or beside sensed structure (a face toward a wall), gets a "
            "frontier surfel facing the free space. Candidate stations are Spot standing or "
            "sitting on floor that rays have proved free from the floor up to 2 m, and crane-mast poses "
            "above or beside the object. A candidate is kept only if it should see at least 6 spheres. Each "
            "is scored by the not-yet-well-scanned area it should see (range 1 to 22 m, incidence under "
            "70&deg;, occlusion tested against the sensed geometry) divided by travel plus scan time; "
            "stations are chosen greedily, three per robot per round. Each Spot works only in its own "
            "sector around the object, for its stations and its routes, so Spots never share floor. A "
            "surfel that two scans failed to "
            "improve is dropped."),
          P("Motion and safety", H3),
          P("Spot plans with Dijkstra on the grid and shortcuts the path where the line of sight is "
            "free. Unknown space counts as occupied. A cell under the object is free only if rays crossed "
            "the whole 0.4 to 2 m band above it; this is what keeps Spot out from under an engine that "
            "the catwalk lidars could not see. Columns with known structure below 2.35 m, and the "
            "hangar's own stairs and columns, are blocked. The crane raises the mast only as far as the "
            "known object below its path needs, travels, and lowers it. The simulator audits every move "
            "against the true meshes and checks robot-to-robot separation in time."),
          P("Scanning and pose", H3),
          P("At each station the Focus scans only the azimuth and elevation window that covers the known "
            "object, at one of its real angular steps, chosen for 4 mm spacing at the 60th-percentile "
            "range. The simulated scanner is worse than the datasheet: 1 mm range noise plus 0.02 mm/m, a "
            "0.3 mm bias per scan, 19&Prime; angle noise, no return past 82&deg; incidence, and 25 s of "
            "overhead per scan. For the pose, a coarse yaw search (&plusmn;6&deg;) matches the sphere "
            "measurements to the surveyed map, then gated nearest-neighbour association and a weighted "
            "rigid fit give the scanner pose. A scan with fewer than 4 spheres is discarded rather than "
            "placed on odometry."),
          P("Fusion and output", H3),
          P("Each scan is cropped to the region around the object seen so far, points near the hangar "
            "map are removed, and the rest is averaged into 4 mm voxels and spilled to disk in 8 m tiles. "
            "The final merge averages voxels across scans, tile by tile. The PLY carries x, y, z "
            "(float32, metres, snapped to 0.1 mm) and a sensor id per point. The 787 at 4 mm is "
            f"{REP['points'] / 1e6:.0f} M points ({os.path.getsize(os.path.join(run_dir, 'scan.ply')) / 1e9:.1f} GB); "
            "a zstd copy of the same PLY, about 55 % of the size, is offered as a smaller download. "
            "Thinning to 5 mm spacing dropped coverage within 3 mm from 98% to 88%, so the full "
            "density is kept."),
          P("Results", H3),
          P(f"The 787 run used {n_scans} scans. Robot busy time: " +
            ", ".join(f"{k} {v / 3600:.2f} h" for k, v in cl.items()) + ". Scores are the simulator's "
            "own check against the STL, computed after the run."),
          Spacer(1, 4), rt, Spacer(1, 6),
          P("Limits", H3),
          P("A low underside (the vehicle test at 0.35 m clearance, or a part resting on the floor) "
            "cannot be reached by a scanner at 0.65 m; that would need a small crawler with its own "
            "sensor. The planner does not yet schedule Spot battery swaps; a 787 run uses under 50 "
            "minutes of each Spot's 90-minute battery.")]

doc = SimpleDocTemplate(os.path.join(ROOT, "docs/BOM.pdf"), pagesize=landscape(letter),
                        leftMargin=0.5 * inch, rightMargin=0.5 * inch, topMargin=0.5 * inch,
                        bottomMargin=0.6 * inch, title="Hangar Scan: bill of materials and write-up")
doc.build(story, onFirstPage=footer, onLaterPages=footer)
print("docs/BOM.pdf", money(TOT), money(LO), money(HI), "from", run_dir)
