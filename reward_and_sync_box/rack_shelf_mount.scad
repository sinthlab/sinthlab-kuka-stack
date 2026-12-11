// Fixed steel rack shelf mount for the printed reward box and ICUSB422IS.
// All dimensions in mm. STLs export in their print orientations.
part = "adapter_caddy"; // adapter_caddy | adapter_fit_gauge | box_corner | box_hold_down

// Existing printed enclosure and lid from reward_and_sync_box.scad.
box_height_with_lid = 87.5;
box_riser = 5;
lid_gap = 1.2;

// Estimated from the tape photos. The four obrounds accommodate variation in
// both axes, and allow use of one accessible hole on each metal mounting tab.
tab_pitch = 101;
tab_row_pitch = 23;
tab_slot = [9.6, 12.6];
shelf_bolt_clearance = 4.8;
shelf_caddy_bolt_pitch = 140;
adapter_deck = 4.8;
adapter_underclearance = 7;

$fn = 48;

// Rounded slot with the supplied overall length and width along x and y.
module obround(length, width) {
    if (length >= width)
        hull() for (x = [-(length - width) / 2, (length - width) / 2])
            translate([x, 0]) circle(d = width);
    else
        rotate(90) obround(width, length);
}

module rounded_rectangle(size, radius) {
    hull()
        for (x = [-(size[0] / 2 - radius), size[0] / 2 - radius],
             y = [-(size[1] / 2 - radius), size[1] / 2 - radius])
            translate([x, y]) circle(r = radius);
}

module adapter_tab_slots() {
    for (x = [-tab_pitch / 2, tab_pitch / 2], y = [-tab_row_pitch / 2, tab_row_pitch / 2])
        translate([x, y]) obround(tab_slot[0], tab_slot[1]);
}

module adapter_caddy() {
    // Keep the shelf feet out of the adapter's underside washer space.
    assert(shelf_caddy_bolt_pitch >= tab_pitch + 38);
    // Bed-facing side is the mating face for the adapter. The nut-clearance
    // space between the rails is open on the top while printing.
    difference() {
        union() {
            linear_extrude(adapter_deck)
                union() {
                    rounded_rectangle([shelf_caddy_bolt_pitch + 16, 52], 5);
                    // Clamp the cable jackets independently. RS-422 at -Y.
                    translate([-22, -44]) rounded_rectangle([34, 44], 4);
                    translate([0, 49]) rounded_rectangle([34, 53], 4);
                }
            translate([0, 0, adapter_deck - .05])
                linear_extrude(adapter_underclearance + .05)
                    union() {
                        for (x = [-shelf_caddy_bolt_pitch / 2, shelf_caddy_bolt_pitch / 2])
                            translate([x, 0]) rounded_rectangle([12, 49], 3);
                        for (x = [-29, 29])
                            translate([x, 0]) rounded_rectangle([8, 49], 2);
                    }
        }
        translate([0, 0, -.1])
            linear_extrude(adapter_deck + adapter_underclearance + .2)
                union() {
                    adapter_tab_slots();
                    for (x = [-shelf_caddy_bolt_pitch / 2, shelf_caddy_bolt_pitch / 2])
                        translate([x, 0]) obround(shelf_bolt_clearance, 19);
                    for (location = [[-22, -53], [-22, -62], [0, 57], [0, 68]],
                         dx = [-9, 9])
                        translate([location[0] + dx, location[1]])
                            obround(3.3, 6);
                }
    }
}

module adapter_fit_gauge() {
    // Use this to try screws and check tab seating with the actual converter.
    // The row positions and slot outlines match the full caddy.
    linear_extrude(2.8)
        difference() {
            union() {
                square([106, 7], center = true);
                for (x = [-tab_pitch / 2, tab_pitch / 2])
                    translate([x, 0]) rounded_rectangle([21, 44], 3);
            }
            adapter_tab_slots();
        }
}

module box_corner() {
    // The enclosure occupies the positive x/y quadrant when seated.
    // Four copies can rotate in 90-degree steps for the four corners.
    difference() {
        union() {
            translate([-7, -7, 0])
                linear_extrude(box_riser) rounded_rectangle([42, 42], 3);
            translate([-4, -4, box_riser - .05]) cube([17, 4, 10]);
            translate([-4, -4, box_riser - .05]) cube([4, 17, 10]);
        }
        translate([-14, -14, -.1])
            linear_extrude(box_riser + .2)
                rotate(45) obround(15, shelf_bolt_clearance);
    }
}

module box_hold_down() {
    underside = box_riser + box_height_with_lid + lid_gap;
    width = 23;
    // Section drawn directly in print x/y. Printing on the side puts
    // continuous perimeter paths along the foot, upright and hook.
    difference() {
        linear_extrude(width)
            polygon([[-35, 0], [-1, 0], [-1, underside], [9, underside],
                     [9, underside + 4], [6, underside + 6], [-4, underside + 6],
                     [-9, underside + 1], [-9, 37], [-15, 6], [-33, 6], [-35, 4]]);
        // Narrow horizontal bridge over the bolt slot in the print orientation.
        translate([-25, -.1, width / 2])
            rotate([-90, 0, 0]) linear_extrude(6.2)
                obround(12, shelf_bolt_clearance);
    }
}

if (part == "adapter_caddy") adapter_caddy();
else if (part == "adapter_fit_gauge") adapter_fit_gauge();
else if (part == "box_corner") box_corner();
else if (part == "box_hold_down") box_hold_down();
else assert(false, str("Unknown rack shelf part: ", part));
