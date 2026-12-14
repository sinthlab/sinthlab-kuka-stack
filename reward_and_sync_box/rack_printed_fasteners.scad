// Matched PETG fasteners for unloaded bench assembly of rack_slide_carriers.scad.
// The 1.2 mm pitch is for this printed set. It is not an ISO M4 thread.
// Units are millimetres. Every part is exported in its print orientation.
part = "shoe_screw"; // shoe_screw | lock_screw | hex_nut | square_nut

pitch = 1.2;
screw_length = 20;
major_radius = 2.10;   // The shaft goes through the carrier's 4.6 mm bores.
root_radius = 1.63;
nut_height = 3.25;
nut_radial_clearance = 0.14;
nut_flank_clearance = 0.075;
thread_sides = 40;
samples_per_pitch = 18;
eps = 0.02;

function clamp(value, lo, hi) = max(lo, min(hi, value));
function tooth_radius(z, angle, radial, flank) =
    let(
        phase = (z / pitch - angle / 360 + 0.5),
        distance = abs(phase - floor(phase) - 0.5),
        amount = clamp((0.41 + flank / pitch - distance) / 0.29, 0, 1)
    )
    root_radius + radial + amount * (major_radius - root_radius);

function thread_vertex(z, angle, length, radial, flank, lead_tip) =
    let(
        radius = tooth_radius(z, angle, radial, flank),
        lead_limit = min(major_radius, 1.40 + 0.70 * (length - z)),
        r = lead_tip ? min(radius, lead_limit) : radius
    )
    [r * cos(angle), r * sin(angle), z];

module helical_body(length, radial = 0, flank = 0, lead_tip = false) {
    rings = ceil(length / pitch * samples_per_pitch);
    // OpenSCAD expects clockwise winding when each face is seen from outside.
    points = [
        for (i = [0:rings], j = [0:thread_sides-1])
            thread_vertex(i * length / rings, j * 360 / thread_sides,
                          length, radial, flank, lead_tip)
    ];
    faces = concat(
        [[for (j = [0:thread_sides-1]) j]],
        [for (i = [0:rings-1], j = [0:thread_sides-1])
            let(
                a = i * thread_sides + j,
                b = i * thread_sides + (j + 1) % thread_sides,
                c = b + thread_sides,
                d = a + thread_sides
            )
            each [[a, c, b], [a, d, c]]
        ],
        [[for (j = [thread_sides-1:-1:0]) rings * thread_sides + j]]
    );
    polyhedron(points, faces, convexity = 24);
}

module screw(head_d, head_h, sides, length = screw_length) {
    union() {
        cylinder(d1 = head_d - 0.6, d2 = head_d, h = 0.30, $fn = sides);
        translate([0, 0, 0.30 - eps])
            cylinder(d = head_d, h = head_h - 0.30 + eps, $fn = sides);
        // This smooth collar reinforces the transition from head to threads.
        translate([0, 0, head_h - eps])
            cylinder(d = 4.05, h = 0.95, $fn = thread_sides);
        translate([0, 0, head_h - eps])
            helical_body(length + eps, lead_tip = true);
    }
}

module nut(across_flats, sides,
           radial_clearance = nut_radial_clearance,
           flank_clearance = nut_flank_clearance) {
    d = across_flats / cos(180 / sides);
    chamfer = 0.25;
    difference() {
        union() {
            cylinder(d1 = d - 0.65, d2 = d, h = chamfer, $fn = sides);
            translate([0, 0, chamfer - eps])
                cylinder(d = d, h = nut_height - 2 * chamfer + 2 * eps, $fn = sides);
            translate([0, 0, nut_height - chamfer])
                cylinder(d1 = d, d2 = d - 0.65, h = chamfer, $fn = sides);
        }
        translate([0, 0, -eps])
            helical_body(nut_height + 2 * eps,
                         radial = radial_clearance, flank = flank_clearance);
        // Start the screw from either side of the shallow pocket.
        translate([0, 0, -eps])
            cylinder(d1 = 4.75, d2 = 3.52, h = 0.46, $fn = thread_sides);
        translate([0, 0, nut_height - 0.44])
            cylinder(d1 = 3.52, d2 = 4.75, h = 0.46, $fn = thread_sides);
    }
}

if (part == "shoe_screw") screw(9.0, 3.1, 6);
else if (part == "lock_screw") screw(12.5, 4.5, 12);
else if (part == "hex_nut") nut(7.0, 6);
else if (part == "square_nut") rotate([0, 0, 45]) nut(7.0, 4);
else assert(false, str("Unknown fastener part: ", part));
