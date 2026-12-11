// =====================================================================
//  Base connector-panel cover for the KUKA LBR iiwa7   (parametric)
//  sinthlab-kuka-stack / base_port_cover
//
//  A dome over the connector panel on the back of the robot base (X651 Han, X76
//  push-pull, and the second Han beside them). It drops straight down over the plugs
//  (the bottom is open; the cables lie on the floor under it). Two side brackets reach
//  forward along the outside of the base, turn into the pockets that hold the two rear
//  foundation studs, and rest on the existing nuts; a printed knob (or an M8 nut) on top
//  holds each one.
//  Behind the plugs the dome narrows into a collar that clamps split corrugated loom.
//
//      side view                                   top view (from above, rear at the bottom)
//                 ___________                         stud in pocket
//      panel |   /  dome     \___                    o<-tongue-+
//      face  |  |  (plugs)       \____  collar   ====|======== | arm along the base side
//            |  |                  ___|=====         |  dome   +--- plate on dome wall
//      ------+--+-----------------+---+-----         |          \____
//         ^ bracket ear on nut   neck  saddle        |           ____|===== loom
//
//  Coordinates: x across the panel (0 = panel centre, + = right as seen from behind),
//  y rearward from the panel face (y = 0 on the panel, + away from the robot),
//  z up from the mounting surface.
//
//  Parts (export one at a time):
//     hood_v1  the straight dome only, cut where the neck starts: the version fitted on the robot
//              (2026-12-11). Same print setup as the hood, 122 mm tall.
//     hood     dome + neck + upper half of the collar. Prints on its open back (the
//              panel-side rim on the bed), no supports. 228 mm tall as printed.
//     saddle   lower half of the collar; sits under the loom, 4 screws down through the
//              hood's collar tabs into it. Taking it off frees the cables so the hood lifts away
//              without unplugging anything.
//     bracket_l / bracket_r   stud brackets. Each bolts to a dome side wall (2 screws into
//              printed pilot holes, through slots that adjust +-5 mm along y and +-3 mm in
//              height) and has a slot for the stud (+-4 mm across, +-2.5 mm fore-aft). Print flat
//              on the ear. First print (2026-12-10) sat toed in; with stud_y moved forward the second fits.
//              PRINT THESE FIRST: offer each up to its stud on the robot before the long
//              hood print, and adjust stud_x / stud_y / skirt_x until the tongue drops onto
//              the nut without touching the casting.
//
//     washer   printed washer for the slotted holes; print 8.
//     stud_knob   thumb knob for each stud (print 2), straight onto the tongue. Its hole is
//              undersize: twist it onto the M8 stud and the steel thread cuts its own thread
//              (~8 mm of engagement: the stud has ~13 mm above its nut, the tongue takes 5).
//     stud_washer   only if you use a steel M8 nut instead of the knob (print 2).
//
//  Hardware: only socket-head machine screws from the lab drawer, threading straight into
//  printed pilot holes (no inserts, no nuts):
//     4x M4, 23 mm overall (~19 mm thread) : brackets -> dome pads, 2 per side.
//        washer 2 + bracket plate 5 leaves 12 mm of thread in a 12 mm pad + wall.
//     4x M5, 20 mm overall (~15 mm thread) : hood collar tabs -> saddle.
//        washer 2 + tab 5 leaves 8 mm of thread in the saddle (pilot is 18 mm deep).
//  Every clearance hole and slot takes up to M5, so the brackets print the same for any size.
//  Print the pads and saddle with 6 walls so the screws bite into solid plastic.
//
//  Status (2026-12-11): brackets and hood v1 fitted on the robot. The v1 hood print failed
//  where the dome starts to narrow, so v1 is the straight dome only, cut clean at its open end,
//  with no neck, collar or saddle. The fit is good. Planned v2: neck + collar as a separate short
//  piece that screws to the dome's open end, sized once the loom is bought.
//
//  Numbers marked EST come from photos (2026-12-10). Re-render after any change:
//       openscad --backend=manifold --export-format binstl -D 'part="hood_v1"' -o stl/hood_v1.stl base_port_cover.scad
// =====================================================================

part = "assembly"; // [assembly, hood, hood_v1, saddle, bracket_l, bracket_r, washer, stud_washer, stud_knob, section]

/* [Robot base] */
panel_w_bot  = 160;  // width of the flat rear face at the floor (trapezoid, ghost only) [mm] EST
panel_w_top  = 110;  // width of the flat rear face at the top screws (ghost only) [mm] EST
panel_h      = 165;  // height of the flat rear face (ghost only) [mm] EST
stud_x       = 65;   // |x| of each rear foundation stud; measured 130 between the FRONT pair [mm] EST
stud_y       = -57;  // stud axis relative to the panel face; ~5 cm to the nut's near face, and the first
                     // bracket print (y = -50) sat ~15 deg toed in, reaching forward for the stud [mm]
stud_d       = 8;    // stud thread: M8 (13 mm nut) [mm]
nut_af       = 13;   // existing nut across flats [mm]
nut_top_z    = 24;   // top of the existing nut + washer; the ear rests here [mm] EST (measured ~25)
stud_top_z   = 37;   // stud tip; ~13 mm of thread above the nut [mm] EST
pocket_w     = 26;   // width of the pocket the stud sits in; the tongue must fit through it [mm] EST
skirt_x      = 84;   // |x| of the casting's outer surface beside the pocket, at nut height [mm] EST

/* [Plugs (with the cables connected)] */
plug_x0      = -60;  // leftmost point: X76 at -53, plus room for its tethered cap [mm]
plug_x1      = 58;   // rightmost point: the right-hand Han's lever [mm]
plug_top_z   = 80;   // top of the X651 Han's lever [mm]
plug_reach   = 112;  // end of the right-hand Han's cable gland behind the panel face [mm]

/* [Conduit: split corrugated loom] */
loom_od      = 42.5; // loom outer diameter over the ribs (NW36 = 42.5); not bought yet [mm]
loom_rib_h   = 2.5;  // depth of the loom's corrugation grooves [mm] EST
loom_pitch   = 6.0;  // corrugation pitch [mm] EST
collar_len   = 36;   // length of loom gripped by the collar [mm]
collar_x     = 8;    // collar centre; shifted right toward the stiff Han cable to ease its bend [mm]

/* [Shell] */
wall         = 3.0;  // shell wall thickness [mm]; 3 mm PETG = 5-6 perimeters at 0.2/0.42
clr          = 10;   // clearance from the shell to any plug, all round [mm]
dome_r       = 45;   // radius of the dome's rounded top edges [mm]
neck_len     = 80;   // length of the taper from the dome to the collar [mm]
rim_gap      = 1.0;  // gap between the rim and the panel face (stick-on foam strip fills it) [mm]

/* [Fasteners] */
brk_screw_d  = 4;    // bracket screws: M4, 23 mm overall [mm]
sad_screw_d  = 5;    // saddle screws: M5, 20 mm overall [mm]
function pilot(d) = d * 0.85;  // pilot the screw cuts its own thread into (M4 3.4, M5 4.25) [mm]
clear_d      = 5.5;  // clearance holes and slots: take anything up to M5 [mm]
washer_od    = 14;   // printed washer outer diameter; covers the slots [mm]
washer_t     = 2;    // printed washer thickness [mm]
knob_d       = 26;   // stud knob outer diameter [mm]
knob_h       = 9;    // stud knob height; the stud has ~8 mm of thread above the tongue [mm]
knob_hole    = 7.0;  // undersize hole the M8 stud threads itself into [mm]
ear_t        = 5;    // ear thickness on the nut; ear + knob must fit the 13 mm of thread [mm]
arm_w        = 14;   // width of the arm that runs along the base side [mm]
tongue_w     = 20;   // width of the tongue into the pocket (< pocket_w) [mm]
brk_t        = 5;    // thickness of the bracket plate against the dome wall [mm]
brk_h        = 34;   // height of the bracket plate above the ear [mm]
adj_y        = 5;    // bracket slot travel along y, each way [mm]
adj_z        = 3;    // bracket slot travel in height, each way [mm]
stud_adj_x   = 4;    // stud slot travel across, each way [mm]
stud_adj_y   = 2.5;  // stud slot travel fore-aft, each way (tongue_w leaves 2.75 mm each side) [mm]

$fn = 72;

// ---------- derived ----------
plug_cx  = (plug_x0 + plug_x1) / 2;            // dome centred on the plug group
W_in     = (plug_x1 - plug_x0) + 2 * clr;      // inner width
H_in     = plug_top_z + clr;                   // inner height
L_dome   = plug_reach + clr;                   // straight dome length from the panel
W_out    = W_in + 2 * wall;
H_out    = H_in + wall;
r_in     = loom_od / 2 + 0.4;                  // collar bore over the loom ribs
r_out    = r_in + wall;
saddle_t = 3;                                  // saddle floor under the loom
z_out    = saddle_t + r_in;                    // collar axis height
tab_w    = 14;                                 // collar screw tabs, each side
y_neck   = L_dome;
y_col    = L_dome + neck_len;
y_end    = y_col + collar_len;
brk_y    = [16, 46];                           // bracket screw positions along each side wall
brk_z    = nut_top_z + ear_t + brk_h / 2;      // bracket screw height (mid slot)
pad_r    = 7;
pad_t    = 9;                                  // screw pads stand this far out of the wall (pad + wall = 12 mm, the M4's full reach)
arm_x    = skirt_x + 2 + arm_w / 2;            // arm centreline, clear of the casting

function wall_x(s) = plug_cx + s * W_out / 2;  // dome outer side wall

// ---------- 2D section: flat bottom at z0, rounded top corners of radius r ----------
module sec2d(w, h, r, z0 = 0) {
    rr = min(r, w / 2 - 0.01, h - z0 - 0.01);
    hull() {
        translate([-w / 2, z0]) square([w, 0.01]);
        for (s = [-1, 1]) translate([s * (w / 2 - rr), h - rr]) circle(rr);
    }
}
// thin slab of that section standing at y, centred on x = cx
module slab(y, w, h, r, z0 = 0, cx = plug_cx) {
    translate([cx, y + 0.005, 0]) rotate([90, 0, 0]) linear_extrude(0.01) sec2d(w, h, r, z0);
}

// ---------- hood ----------
module hood_outer() {
    hull() { slab(rim_gap, W_out, H_out, dome_r);  slab(y_neck, W_out, H_out, dome_r); }
    hull() { slab(y_neck, W_out, H_out, dome_r);   slab(y_col, 2 * r_out, z_out + r_out, r_out, 0, collar_x); }
    // screw pads, teardrop-shaped with the point toward the rim: printed rim-down, their
    // undersides then slope at 45 deg instead of jutting out flat
    for (s = [-1, 1], y = brk_y)
        translate([wall_x(s) - s, y, brk_z]) rotate([0, s * 90, 0]) hull() {
            cylinder(r = pad_r, h = pad_t + 1);
            translate([0, -pad_r * sqrt(2), 0]) cylinder(r = 0.01, h = pad_t + 1);
        }
}
module hood_inner() {
    hull() { slab(-1, W_in, H_in, dome_r - wall, -1); slab(y_neck, W_in, H_in, dome_r - wall, -1); }
    hull() { slab(y_neck, W_in, H_in, dome_r - wall, -1); slab(y_col + 0.01, 2 * r_in, z_out + r_in, r_in, -1, collar_x); }
    for (s = [-1, 1], y = brk_y)
        translate([wall_x(s) + s * (pad_t + 0.01), y, brk_z]) rotate([0, -s * 90, 0]) cylinder(d = pilot(brk_screw_d), h = pad_t + wall + 0.02);
}
// full collar (both halves) with loom ribs; split at z_out into hood and saddle
module collar_full() {
    difference() {
        union() {
            hull() { slab(y_col, 2 * r_out, z_out + r_out, r_out, 0, collar_x); slab(y_end, 2 * r_out, z_out + r_out, r_out, 0, collar_x); }
            translate([collar_x - r_out - tab_w, y_col, 0]) cube([2 * (r_out + tab_w), collar_len, z_out + 5]);
            // 45 deg gussets under the hood's tabs, so they don't start as a flat 14 mm ledge
            // when the hood prints rim-down (collar up)
            for (s = [-1, 1]) hull() {
                translate([collar_x + (s > 0 ? r_out : -r_out - tab_w), y_col, z_out]) cube([tab_w, 0.01, 5]);
                translate([collar_x + s * r_out - 0.5, y_col - tab_w, z_out]) cube([1, 0.01, 5]);
            }
        }
        translate([collar_x, y_col - 1, z_out]) rotate([-90, 0, 0]) cylinder(r = r_in, h = collar_len + 2);
        for (s = [-1, 1], y = [y_col + 9, y_end - 9])
            translate([collar_x + s * (r_out + tab_w / 2), y, -1]) cylinder(d = clear_d, h = 50);
    }
    for (y = [y_col + loom_pitch : loom_pitch : y_end - loom_pitch / 2])
        translate([collar_x, y, z_out]) rotate([-90, 0, 0])
            difference() { cylinder(r = r_in + 0.5, h = loom_pitch / 2.5, center = true);
                           cylinder(r = r_in - loom_rib_h + 0.5, h = 5, center = true); }
}
// collar with the screw holes left solid (the saddle gets pilots, not clearance holes)
module collar_full_solid_tabs() {
    union() {
        collar_full();
        for (s = [-1, 1], y = [y_col + 9, y_end - 9])
            translate([collar_x + s * (r_out + tab_w / 2), y, 0]) cylinder(d = clear_d + 0.2, h = z_out);
    }
}
module hood() {
    difference() { hood_outer(); hood_inner(); }
    intersection() { collar_full(); translate([-500, 0, z_out]) cube([1000, 1000, 500]); }
}
module saddle() {
    difference() {
        intersection() { collar_full_solid_tabs(); translate([-500, 0, -1]) cube([1000, 1000, z_out + 1]); }
        for (s = [-1, 1], y = [y_col + 9, y_end - 9])
            translate([collar_x + s * (r_out + tab_w / 2), y, saddle_t]) cylinder(d = pilot(sad_screw_d), h = z_out);
    }
}

// ---------- stud bracket (s = +1 right, -1 left, seen from behind) ----------
// plate on the dome wall -> ear steps out behind the panel -> arm runs forward along the
// outside of the casting -> tongue turns in through the pocket onto the nut.
module bracket(s = 1) {
    px  = wall_x(s) + s * pad_t;                     // plate inner face (on the pads)
    pts = [[px + s * brk_t / 2, brk_y[0]],           // plate foot
           [s * arm_x, 6],                           // step out, still behind the panel
           [s * arm_x, stud_y],                      // forward along the base side
           [s * stud_x, stud_y]];                    // tongue end on the stud
    difference() {
        union() {
            translate([s > 0 ? px : px - brk_t, brk_y[0] - 10, nut_top_z]) cube([brk_t, brk_y[1] - brk_y[0] + 20, ear_t + brk_h]);
            translate([0, 0, nut_top_z]) linear_extrude(ear_t) {
                hull() { translate([s > 0 ? px : px - brk_t, brk_y[0] - 10]) square([brk_t, brk_y[1] - brk_y[0] + 20]);
                         translate(pts[1]) circle(d = arm_w); }
                hull() { translate(pts[1]) circle(d = arm_w); translate(pts[2]) circle(d = arm_w); }
                hull() { translate(pts[2]) circle(d = tongue_w); translate([s * (stud_x - 2), stud_y]) circle(d = tongue_w); }
            }
            // gusset between plate and ear
            hull() {
                translate([s > 0 ? px : px - brk_t, brk_y[0] - 10, nut_top_z]) cube([brk_t, 4, ear_t + brk_h * 0.7]);
                translate([s * arm_x - arm_w / 2, 4, nut_top_z]) cube([arm_w, 4, ear_t]);
            }
        }
        // stud slot, travel across (x) and fore-aft (y)
        translate([0, 0, nut_top_z - 1]) linear_extrude(ear_t + 2)
            hull() for (dx = [-stud_adj_x, stud_adj_x], dy = [-stud_adj_y, stud_adj_y]) translate([s * stud_x + dx, stud_y + dy]) circle(d = stud_d + 1.5);
        // screw slots, travel along y and z
        for (y = brk_y) hull() for (dy = [-adj_y, adj_y], dz = [-adj_z, adj_z])
            translate([px - 10, y + dy, brk_z + dz]) rotate([0, 90, 0]) cylinder(d = clear_d, h = 20);
    }
}

// ---------- printed hardware ----------
module washer()      difference() { cylinder(d = washer_od, h = washer_t); translate([0, 0, -1]) cylinder(d = clear_d, h = washer_t + 2); }
module stud_washer() difference() { cylinder(d = 24, h = 2.5); translate([0, 0, -1]) cylinder(d = stud_d + 1, h = 5); }
module stud_knob() {
    difference() {
        union() {
            cylinder(d = knob_d - 4, h = knob_h);
            for (a = [0 : 45 : 359]) rotate(a) translate([knob_d / 2 - 3, 0, 0]) cylinder(d = 6, h = knob_h);   // grip lobes
        }
        translate([0, 0, -1]) cylinder(d = knob_hole, h = knob_h + 2);
        translate([0, 0, -0.01]) cylinder(d1 = knob_hole + 1.5, d2 = knob_hole, h = 0.75);                  // lead-in chamfer
    }
}

// ---------- ghost robot (preview only) ----------
module ghost() {
    // base body behind the flat rear face (trapezoid seen from behind)
    %translate([0, 0, 0]) rotate([90, 0, 0]) linear_extrude(30)
        polygon([[-panel_w_bot / 2, 0], [panel_w_bot / 2, 0], [panel_w_top / 2, panel_h], [-panel_w_top / 2, panel_h]]);
    // casting skirt at nut height, with the stud pockets cut into it
    %difference() {
        translate([-skirt_x, -120, 0]) cube([2 * skirt_x, 120, nut_top_z + 30]);
        for (s = [-1, 1]) translate([s * stud_x, stud_y, nut_top_z - 10]) hull() {
            cylinder(d = pocket_w, h = 60); translate([s * 40, 0, 0]) cylinder(d = pocket_w, h = 60); }
    }
    for (s = [-1, 1]) {
        color("silver") translate([s * stud_x, stud_y, 0]) cylinder(d = stud_d, h = stud_top_z);
        color("dimgray") translate([s * stud_x, stud_y, nut_top_z - 6.5]) cylinder(d = nut_af / cos(30), h = 6.5, $fn = 6);
    }
    // plugs (from the 2026-12-10 photos): X76 push-pull, X651 Han, right-hand Han
    color("orange") translate([-42, 0, 34]) rotate([-90, 0, 0]) cylinder(d = 19, h = 60);
    color("silver") translate([-33, 0, 43]) cube([43, 96, 34]);
    color("silver") translate([20, 0, 5])  cube([38, 112, 42]);
}

module assembly() {
    ghost();
    color("SteelBlue", 0.9) hood();
    color("SkyBlue") saddle();
    color("Goldenrod") { bracket(1); bracket(-1); }
}

if (part == "assembly")  assembly();
if (part == "hood")      hood();
if (part == "hood_v1")   intersection() { hood(); translate([-500, -10, -10]) cube([1000, L_dome + 10, 500]); }   // straight dome only, as fitted 2026-12-11
if (part == "saddle")    saddle();
if (part == "bracket_l") bracket(-1);
if (part == "bracket_r") bracket(1);
if (part == "washer")      washer();
if (part == "stud_washer") stud_washer();
if (part == "stud_knob")   stud_knob();
if (part == "section")   difference() { assembly(); translate([plug_cx, -300, -10]) cube([400, 700, 400]); }
