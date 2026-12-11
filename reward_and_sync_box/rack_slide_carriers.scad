// Independent slide-in carriers for an undrilled shelf. Millimetres.
// Installed frame: x inward from the rack hole, y rearward, z above the shelf.
// STL exports are rotated into their print orientations.
use <rack_shelf_mount.scad>

part = "rack_fit_gauge"; // rack_fit_gauge | left_guide | right_guide | adapter_shoe | box_shoe | left_tongue | right_tongue
$fn = 48;
eps = 0.03;

// Photo-based starting geometry. The vertical rail slot lets the installer
// align the guide to the shelf using two nearby, compatible rack screws.
guide_x = 36;
rail_slot_d = 7.2;
rail_slot_ends = [2, 36];
guide_height = 8;
tongue_floor = 8.55;
tongue_cap = 22;
shoe_boss_top = 16.8;
lock_y = 18;
mount_y = [44, 74];
mount_x = 60;
m4_clear = 4.6;
square_nut_width = 7.5;
square_nut_height = 3.5;

box_width = 180;
box_depth = 170;
box_x = 71;
box_y = 29;

module bore_z(x, y, lo, hi, d) {
    translate([x, y, lo]) cylinder(d = d, h = hi - lo);
}

module rack_plate() {
    difference() {
        translate([-9, -7, -5]) cube([20, 7, 48]);
        hull()
            for (z = rail_slot_ends)
                translate([0, 1, z]) rotate([90, 0, 0])
                    cylinder(d = rail_slot_d, h = 9);
    }
}

module guide_channel(short = false) {
    length = short ? 38 : 92;
    difference() {
        union() {
            rack_plate();
            // Low arm under the channel keeps the front entry unobstructed.
            translate([10, -7, 4]) cube([guide_x + 12 - 10, 21, 4]);
            translate([guide_x - 11, -7, 4]) cube([22, length + 7, 4]);
            for (dx = [-11, 7])
                translate([guide_x + dx, -7, guide_height - eps])
                    cube([4, length + 7, 7 + eps]);
            // The M4 square nut slides into this block from the front.
            translate([guide_x - 6, -7, 0.5]) cube([12, 33, 7.6]);
        }
        bore_z(guide_x, lock_y, -1, 9, m4_clear);
        translate([guide_x - square_nut_width/2, -8, 2.4])
            cube([square_nut_width, lock_y + 12, square_nut_height]);
    }
}

module printable_guide(right = false, short = false) {
    // The front face is the bed-facing face. Rack holes are vertical in print.
    translate([0, 0, 7]) rotate([90, 0, 0])
        if (right) mirror([1, 0, 0]) guide_channel(short);
        else guide_channel(short);
}

module tongue_installed(short = false) {
    y_end = short ? 40 : 91;
    difference() {
        union() {
            translate([guide_x - 6.35, 5, tongue_floor])
                cube([12.7, y_end - 5, tongue_cap - tongue_floor]);
            if (!short)
                translate([guide_x, 32, shoe_boss_top])
                    cube([mount_x + 6 - guide_x, 54, tongue_cap - shoe_boss_top]);
        }
        // The slot provides limited front/back adjustment before locking.
        translate([guide_x, lock_y, tongue_floor - 1])
            linear_extrude(tongue_cap - tongue_floor + 2)
                obround(m4_clear, 14);
        if (!short)
            for (y = mount_y) bore_z(mount_x, y, shoe_boss_top - 1, tongue_cap + 1, m4_clear);
    }
}

module print_tongue(short = false, right = false) {
    translate([0, 0, tongue_cap]) rotate([0, 180, 0])
        if (right) mirror([1, 0, 0]) tongue_installed(short);
        else tongue_installed(short);
}

module shoe_fastener_cuts() {
    for (y = mount_y) {
        bore_z(mount_x, y, -1, shoe_boss_top + 1, m4_clear);
        translate([mount_x, y, -.1]) linear_extrude(5.1)
            circle(d = 8.5, $fn = 6);
    }
}

module shoe_boss() {
    translate([51, 34, 0]) cube([15, 51, shoe_boss_top]);
}

module adapter_shoe_installed() {
    xc = 129;
    yc = 101;
    t = 4.8;
    difference() {
        union() {
            translate([xc, yc, shoe_boss_top-t])
                linear_extrude(t) rounded_rectangle([132, 151], 6);
            for (x = [xc - 27, xc + 27])
                translate([x - 3, yc - 66, 0]) cube([6, 132, shoe_boss_top-t+eps]);
            translate([61, 33, 0]) cube([6, 130, shoe_boss_top]);
            shoe_boss();
        }
        translate([xc, yc, shoe_boss_top-t-1])
            linear_extrude(t+2) adapter_tab_slots();
        for (location = [[xc-24, yc-54], [xc-24, yc-64], [xc, yc+49], [xc, yc+60]],
             dx = [-9, 9])
            translate([location[0]+dx, location[1], shoe_boss_top-t-1])
                linear_extrude(t+2) obround(3.3, 6);
        shoe_fastener_cuts();
    }
}

module box_shoe_installed() {
    t = 5;
    box_bottom = 10;
    fit = 0.6;
    strap_y = 122;
    width_with_flange = 215;
    difference() {
        union() {
            translate([50 + width_with_flange/2, 114, 0])
                linear_extrude(t) rounded_rectangle([width_with_flange, 194], 5);
            shoe_boss();
            for (x = [box_x - fit, box_x + box_width - 15 + fit],
                 y = [box_y-fit, box_y+box_depth-15+fit])
                translate([x, y, t-eps]) cube([15, 15, box_bottom-t+eps]);
            // Low corner stops leave the connector faces and labels accessible.
            for (x = [box_x - fit - 4, box_x + box_width + fit]) {
                for (y = [box_y, box_y+box_depth-15])
                    translate([x, y, t-eps]) cube([4, 15, 12]);
            }
            for (x = [box_x, box_x+box_width-13],
                 y = [box_y-fit-4, box_y+box_depth+fit])
                translate([x, y, t-eps]) cube([13, 4, 11]);
        }
        shoe_fastener_cuts();
        // Strap runs below the thin deck in a shallow relief and over the lid.
        translate([57, strap_y-9, -1]) cube([207, 18, 3.4]);
        for (x = [59, 259])
            translate([x, strap_y, -1]) linear_extrude(t+2) obround(4.5, 17);
    }
}

module print_box_shoe() {
    mirror([1, 0, 0]) box_shoe_installed();
}

if (part == "rack_fit_gauge") {
    printable_guide(short = true);
    translate([69, 0, 0]) print_tongue(short = true);
} else if (part == "left_guide") printable_guide();
else if (part == "right_guide") printable_guide(right = true);
else if (part == "left_tongue") print_tongue();
else if (part == "right_tongue") print_tongue(right = true);
else if (part == "adapter_shoe")
    translate([0, 0, shoe_boss_top]) rotate([0, 180, 0]) adapter_shoe_installed();
else if (part == "box_shoe") print_box_shoe();
else assert(false, str("Unknown slide carrier part: ", part));
