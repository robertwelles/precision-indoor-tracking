// =====================================================================
// Wall mount for MakerFab ESP32-S3 UWB 3000 board
// =====================================================================
// Style: rectangular back plate against the wall, four pegs that the
//        PCB mounting holes slip over, a vertical support lip along the
//        bottom edge, and a keyhole slot in the back for painting-style
//        hanging on a single screw/nail.
//
// Units: works in MILLIMETERS. Your inch inputs are converted below.
// Use:   open in OpenSCAD -> F6 render -> Export as STL.
// Print: back plate flat on the bed, pegs pointing up. No supports.
//        3-4 perimeters, >=25% infill for sturdy pegs.
// =====================================================================

// ---------- your measured inputs (in inches) ------------------------
inch = 25.4;

hole_spacing_length_in = 2 + 21/32;  // 2 21/32"  center-to-center, long axis
hole_spacing_width_in  = 1 +  4/32;  // 1  4/32"  center-to-center, short axis

peg_radius_in    = 2/32;             // peg radius = 2/32"
peg_depth_in     = 0.3;              // how far pegs stick out
support_depth_in = 0.3;              // vertical support lip stick-out

// ---------- converted to mm -----------------------------------------
hole_L = hole_spacing_length_in * inch;   // ~67.47 mm
hole_W = hole_spacing_width_in  * inch;   // ~28.58 mm
peg_r  = peg_radius_in    * inch;         // ~1.588 mm  (dia ~3.18 mm)
peg_h  = peg_depth_in     * inch;         // ~7.62 mm
lip_h  = support_depth_in * inch;         // ~7.62 mm

// ---------- design parameters (tweak to taste) ----------------------
margin     = 6;      // border of plate around the peg rectangle (mm)
plate_t    = 5;      // back plate thickness (mm)
peg_tip    = 0.8;    // chamfer at peg tip for easy insertion (mm)
peg_fillet = 0.6;    // fillet where peg meets plate (mm)
lip_t      = 3;      // thickness of the bottom support lip (mm)
corner_r   = 2;      // plate corner rounding (mm)

// round hanging hole (hangs on a nail/screw). Make it bigger than the
// screw shank but smaller than the head so the head holds it on.
hang_hole_d = 9;     // hanging hole diameter (mm)

lip_clearance = 16;  // extra gap between the bottom pegs and the support lip (mm)
hanger_ext    = 26;  // extra plate height ABOVE the top pegs to house the keyhole,
                     // so the hook clears the mounted PCB (mm)

$fn = 96;            // curve smoothness

// ---------- derived --------------------------------------------------
// VERTICAL (portrait) orientation: long hole axis runs up the wall,
// short axis runs across. Keyhole stays at the top, lip at the bottom.
// Pegs stay centered on the origin; the plate is extended DOWNWARD by
// lip_clearance so the support lip sits well below the bottom pegs.
plate_L = hole_W + 2*margin;                  // horizontal (X)  (short axis)
top_y     =  hole_L/2 + margin + hanger_ext;  // plate top edge (hanging tab above pegs)
bottom_y  = -hole_L/2 - margin - lip_clearance; // plate bottom edge (below lip gap)
plate_W  = top_y - bottom_y;                   // total vertical height
plate_cy = (top_y + bottom_y)/2;               // plate center in Y
peg_xs  = [-hole_W/2, hole_W/2];
peg_ys  = [-hole_L/2, hole_L/2];
embed   = 1;                                   // how far pegs/lip sink into the plate to fuse (mm)

// =====================================================================
// MODULES
// =====================================================================
module plate() {
    translate([0,plate_cy,plate_t/2])
        minkowski() {
            cube([plate_L-2*corner_r, plate_W-2*corner_r, plate_t/2], center=true);
            cylinder(r=corner_r, h=plate_t/4, center=true);
        }
}

module peg() {
    // sink a stub into the plate (z = plate_t - embed) so the peg fuses
    // with the plate instead of just touching its top face.
    translate([0,0,plate_t - embed]) union() {
        // main post (embedded stub + exposed length) + chamfered tip
        cylinder(h = embed + peg_h - peg_tip, r = peg_r);
        translate([0,0,embed + peg_h - peg_tip])
            cylinder(h = peg_tip, r1 = peg_r, r2 = peg_r*0.6);
        // fillet ring sitting on the plate surface
        translate([0,0,embed])
            rotate_extrude()
                translate([peg_r,0])
                    difference() {
                        square([peg_fillet, peg_fillet]);
                        translate([peg_fillet, peg_fillet]) circle(r=peg_fillet);
                    }
    }
}

// vertical support lip along the bottom width-end edge. Inset from the
// rounded corners and sunk into the plate so it fuses cleanly.
module lip() {
    translate([-plate_L/2 + corner_r, bottom_y, plate_t - embed])
        cube([plate_L - 2*corner_r, lip_t, lip_h + embed]);
}

// simple round hanging hole through the top tab (hangs on a nail/screw;
// hole is larger than the shank but smaller than the head so the head
// retains it).
module keyhole_cut() {
    hole_y = (hole_L/2 + top_y)/2;   // centered in the top tab, above the pegs
    translate([0, hole_y, -0.01])
        cylinder(h = plate_t + 0.02, d = hang_hole_d);
}

// =====================================================================
// ASSEMBLY
// =====================================================================
module mount() {
    difference() {
        union() {
            plate();
            for (x = peg_xs) for (y = peg_ys) translate([x, y, 0]) peg();
            lip();
        }
        keyhole_cut();
    }
}

// Render a single mount when this file is opened directly. Another file
// that `include`s this one to array multiple mounts defines `mount_array`
// to suppress this single render.
if (is_undef(mount_array)) mount();
