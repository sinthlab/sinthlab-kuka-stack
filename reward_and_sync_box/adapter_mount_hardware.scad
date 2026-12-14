// Hardware for the adapter shoe in rack_slide_carriers.scad, in mm.
// The washers fit ordinary M3 screws. The printed screw and nut use a
// matched 0.9 mm pitch for bench fitting.
use <rack_printed_fasteners.scad>
use <rack_shelf_mount.scad>

part = "set"; // set | bridge_washer | round_washer | tab_screw | tab_nut
$fn = 64;

washer_height = 2;
washer_bore = 3.6;
screw_length = 13;
thread_xy_scale = 0.69;
thread_z_scale = 0.75;

module backing_washer(round = false) {
    difference() {
        linear_extrude(washer_height)
            if (round) circle(d = 18);
            // The long axis runs parallel to the underside ribs.
            else rounded_rectangle([15.6, 24], 2);
        translate([0, 0, -.1])
            cylinder(d = washer_bore, h = washer_height + .2);
    }
}

module tab_screw() {
    // The 2.90 mm major diameter fits the M3-sized adapter tabs.
    scale([thread_xy_scale, thread_xy_scale, thread_z_scale])
        screw(head_d = 7.5, head_h = 2.9, sides = 6,
              length = screw_length / thread_z_scale);
}

module tab_nut() {
    // Retain approximately the same absolute thread clearance as the
    // larger printed fasteners after applying the scale.
    scale([thread_xy_scale, thread_xy_scale, thread_z_scale])
        nut(across_flats = 5.5 / thread_xy_scale, sides = 6,
            radial_clearance = 0.20, flank_clearance = 0.10);
}

if (part == "set") {
    for (x = [-16, 16]) {
        translate([x, -25, 0]) backing_washer();
        translate([x, 5, 0]) backing_washer(round = true);
        translate([x, 23, 0]) tab_screw();
        translate([x, 36, 0]) tab_nut();
    }
}
else if (part == "bridge_washer") backing_washer();
else if (part == "round_washer") backing_washer(round = true);
else if (part == "tab_screw") tab_screw();
else if (part == "tab_nut") tab_nut();
else assert(false, str("Unknown adapter mounting part: ", part));
