// ============================================================================
//  T13 Orion - Micromouse chassis v1 (ENCS4380, milestone M2)
//  Parametric OpenSCAD model. Units: mm.
//
//  Axes: x = right, y = forward (the way the mouse faces), z = up.
//  Origin: on the floor, exactly below the middle of the wheel axle.
//
//  Two printed parts:
//    part = "base"  -> base plate, motor tunnels, battery bay, sensor brackets,
//                      skids, deck pillars, team name
//    part = "deck"  -> second floor (full size) for the ESP32, motor driver,
//                      regulator, buttons, LED and buzzer
//    part = "assembly" -> both parts plus grey "ghost" parts (not printed)
//
//  BEFORE PRINTING: measure YOUR parts with a caliper and change the values
//  in "1. Parts" below. Everything else follows from them.
// ============================================================================

part = "assembly";          // "base", "deck" or "assembly"
$fn = 48;

// ---------------------------------------------------------------- 1. Parts
// (typical values for the recommended parts - MEASURE AND REPLACE)
wheel_d      = 34;          // wheel diameter
wheel_w      = 10;          // wheel width
motor_w      = 12;          // N20 body, size along y (the wide side)
motor_h      = 10;          // N20 body, size along z (the flat side)
motor_len    = 35;          // gearbox + motor + encoder, without the shaft
hub_gap      = 1.5;         // gap between gearbox face and wheel
batt         = [55, 30, 15];// 2S LiPo: x (slides in along x), y, z
tof_w        = 14;          // ToF board width
tof_h        = 18;          // ToF board height
tof_slot_w   = 20;          // length of the screw slot (fits 8..18 mm hole spacing)
screw_d      = 2.2;         // M2 clearance hole
pilot_d      = 1.8;         // M2 self-tapping pilot hole

// ---------------------------------------------------------------- 2. Chassis
body_w       = 100;         // overall width, wheels included
body_l       = 110;         // overall length
corner_r     = 24;          // rounded corners (shrink the turning circle)
clearance    = 4;           // floor to underside of the plate (3..5 mm rule)
plate_t      = 3;           // base plate thickness
tol          = 0.3;         // print clearance (set it from your tolerance test)
wall         = 2;           // general wall thickness
well_gap     = 2;           // gap around each wheel in its wheel well

sensor_z     = 28;          // height of the sensor centre (rule: < 50 mm)
br_t         = 2.5;         // sensor bracket thickness

// second floor: above the wheels (top 34) and the sensor brackets (top 39),
// so it can use the whole footprint
deck_z       = 42;          // underside of the second floor
deck_t       = 2.5;
pillar_d     = 7;
pillars      = [[-32,-45],[32,-45],[-32,13],[32,13],[-12,48],[12,48]];

skid_front_lift = 0.8;      // front skid sits slightly above the floor

team_text    = "T13 ORION";

// ---------------------------------------------------------------- derived
axle_z    = wheel_d / 2;                       // shaft height above the floor
wheel_x   = body_w / 2 - wheel_w / 2;          // wheel centre, x
face_x    = wheel_x - wheel_w / 2 - hub_gap;   // gearbox face, x
inner_x   = face_x - motor_len;                // inner end of the motor, x
plate_z0  = clearance;
plate_z1  = clearance + plate_t;
track_w   = 2 * wheel_x;                        // wheel centre to wheel centre
tun_ow    = motor_w + 2 * tol + 2 * wall;       // tunnel outside size, y
tun_x0    = max(inner_x + 6, 8);                // tunnel from here ...
tun_x1    = face_x - 1;                         // ... to here
batt_y0   = -(tun_ow / 2) - 1.5;                // battery bay, front stop
batt_y1   = batt_y0 - batt[1] - 2 * tol;        // battery bay, back stop

// sensor positions: [x, y, heading in degrees, 0 = forward, + = to the right]
sensors = [
  [-33, 25, -90],   // left
  [-21, 35, -45],   // front-left
  [  0, 40,   0],   // front
  [ 21, 35,  45],   // front-right
  [ 33, 25,  90]    // right
];

echo(str("track width = ", track_w, " mm, axle height = ", axle_z,
         " mm, motor from x=", inner_x, " to ", face_x));

// ============================================================================
module rounded_rect(w, l, r) {
  offset(r) square([w - 2 * r, l - 2 * r], center = true);
}

module outline() {           // base plate outline, minus the wheel wells
  difference() {
    rounded_rect(body_w, body_l, corner_r);
    for (s = [-1, 1])
      translate([s * (wheel_x), 0])
        square([wheel_w + 2 * well_gap, wheel_d + 2 * well_gap + 2], center = true);
  }
}

module plate() {
  difference() {
    translate([0, 0, plate_z0]) linear_extrude(plate_t) outline();
    // wire holes
    for (p = [[-14, 10], [14, 10], [-41, -32], [41, -32]])
      translate([p[0], p[1], 0]) cylinder(d = 8, h = 50);
    // battery strap slots (velcro strap round the battery)
    for (s = [-1, 1])
      translate([s * (batt[0] / 2 + 4), (batt_y0 + batt_y1) / 2, 0])
        cube([3, 18, 50], center = true);
  }
}

module motor_tunnels() {
  for (s = [-1, 1]) mirror([s < 0 ? 1 : 0, 0, 0])
    difference() {
      translate([tun_x0, -tun_ow / 2, plate_z1 - 0.01])
        cube([tun_x1 - tun_x0, tun_ow, axle_z + motor_h / 2 + tol + wall - plate_z1]);
      // motor cavity
      translate([tun_x0 - 1, -(motor_w / 2 + tol), axle_z - motor_h / 2 - tol])
        cube([tun_x1 - tun_x0 + 2, motor_w + 2 * tol, motor_h + 2 * tol]);
      // zip-tie slot across the top
      translate([(tun_x0 + tun_x1) / 2, 0, axle_z + motor_h / 2 + tol + wall / 2])
        cube([3.5, tun_ow + 2, 1.6], center = true);
    }
}

module battery_bay() {
  // front stop (against the motors) and two side guides; the back is open,
  // so the battery slides out to the rear in a few seconds
  translate([-batt[0] / 2 + 8, batt_y0, plate_z1 - 0.01]) cube([batt[0] - 16, wall, 6]);
  for (s = [-1, 1])
    translate([s * (batt[0] / 2 + tol + wall / 2) - wall / 2, batt_y1, plate_z1 - 0.01])
      cube([wall, batt_y0 - batt_y1, 5]);
}

module sensor_bracket() {    // one bracket, at the origin, facing +y
  h = sensor_z + tof_h / 2 + 2 - plate_z1;
  difference() {
    union() {
      translate([-(tof_w + 2) / 2, -br_t, plate_z1 - 0.01]) cube([tof_w + 2, br_t, h]);
      // foot and gusset
      translate([-(tof_w + 2) / 2, -br_t - 6, plate_z1 - 0.01]) cube([tof_w + 2, 6, 2]);
      hull() {                                   // gusset, behind the bracket
        translate([-1, -br_t - 6, plate_z1 - 0.01]) cube([2, 6, 0.1]);
        translate([-1, -br_t - 0.1, plate_z1 - 0.01]) cube([2, 0.1, 12]);
      }
    }
    // screw slot, just above the sensor centre
    translate([0, 0, sensor_z + 5])
      hull() for (s = [-1, 1])
        translate([s * (tof_slot_w - screw_d) / 2, 0, 0])
          rotate([90, 0, 0]) cylinder(d = screw_d, h = 10, center = true);
    // window for the wires below the board
    translate([0, 0, sensor_z - 9]) cube([8, 10, 5], center = true);
  }
}

module sensor_brackets() {
  for (s = sensors)
    translate([s[0], s[1], 0]) rotate([0, 0, -s[2]]) sensor_bracket();
}

module skids() {
  // rear skid touches the floor; the front one is lifted a little
  for (k = [[0, -47, 0], [0, 47, skid_front_lift]])
    translate([k[0], k[1], 0])
      intersection() {
        translate([0, 0, k[2] + 5]) sphere(r = 5);
        translate([0, 0, k[2] + (plate_z0 - k[2]) / 2 + 0.5])
          cube([12, 12, plate_z0 - k[2] + 1], center = true);
      }
}

module pillars_base() {
  for (p = pillars)
    translate([p[0], p[1], plate_z1 - 0.01])
      difference() {
        cylinder(d = pillar_d, h = deck_z - plate_z1 + 0.01);
        translate([0, 0, 2]) cylinder(d = pilot_d, h = 50);
      }
}

module base() {
  union() {
    plate();
    motor_tunnels();
    battery_bay();
    sensor_brackets();
    skids();
    pillars_base();
  }
}

module deck() {             // second floor, full footprint
  difference() {
    union() {
      translate([0, 0, deck_z]) linear_extrude(deck_t)
        rounded_rect(body_w - 2, body_l - 2, corner_r - 1);
      // ESP32 DevKit rails (board lies along x, behind the axle)
      for (s = [-1, 1])
        translate([-30, -22 + s * 15.2 - 1, deck_z + deck_t - 0.01]) cube([60, 2, 2]);
      // team name, embossed at the front
      translate([0, 44, deck_z + deck_t - 0.01])
        linear_extrude(0.8)
          text(team_text, size = 7, halign = "center", valign = "center",
               font = "DejaVu Sans:style=Bold");
    }
    // screw holes into the pillars
    for (p = pillars) translate([p[0], p[1], 0]) cylinder(d = screw_d, h = 100);
    // zip-tie slots: ESP32
    for (x = [-18, 18]) for (y = [-22 + 17.5, -22 - 17.5])
      translate([x, y, deck_z]) cube([3.5, 2, 20], center = true);
    // zip-tie slots: motor driver (centre) and 3.3 V regulator (left front)
    for (x = [-14, 14]) translate([x, 8, deck_z]) cube([2, 3.5, 20], center = true);
    for (x = [-40, -24]) translate([x, 28, deck_z]) cube([2, 3.5, 20], center = true);
    // wire holes: sensors (front), motors and battery (middle), regulator
    for (p = [[0, 28, 10], [30, 28, 8], [-24, -4, 8], [24, -4, 8], [-40, -20, 8]])
      translate([p[0], p[1], 0]) cylinder(d = p[2], h = 100);
    // interface at the back: two buttons (7 mm) and an LED (5 mm)
    for (x = [-14, 14]) translate([x, -48, 0]) cylinder(d = 7, h = 100);
    translate([0, -48, 0]) cylinder(d = 5.2, h = 100);
    // buzzer (12 mm)
    translate([38, -20, 0]) cylinder(d = 12.4, h = 100);
  }
}

// ------------------------------------------------------------ ghosts (preview)
module ghosts() {
  for (s = [-1, 1]) {
    color("dimgray") translate([s * wheel_x, 0, axle_z])
      rotate([0, 90, 0]) cylinder(d = wheel_d, h = wheel_w, center = true);
    color("goldenrod")
      translate([s > 0 ? inner_x : -face_x, -motor_w / 2, axle_z - motor_h / 2])
        cube([motor_len, motor_w, motor_h]);
  }
  color("royalblue", 0.8)
    translate([-batt[0] / 2, batt_y1 + tol, plate_z1]) cube([batt[0], batt[1], batt[2]]);
  color("seagreen")
    translate([-27, -22 - 14, deck_z + deck_t]) cube([54, 28, 1.6]);       // ESP32 DevKit
  color("firebrick")
    translate([-10, -2, deck_z + deck_t]) cube([20, 20, 1.6]);             // TB6612 board
  color("darkorange")
    translate([-38, 21, deck_z + deck_t]) cube([12, 17, 4]);               // 3.3 V buck
  color("black") translate([38, -20, deck_z + deck_t]) cylinder(d = 12, h = 8); // buzzer
  for (s = sensors)
    translate([s[0], s[1], 0]) rotate([0, 0, -s[2]])
      color("purple") translate([-tof_w / 2, 0, sensor_z - tof_h / 2]) cube([tof_w, 1.6, tof_h]);
}

// ============================================================================
if (part == "base") base();
else if (part == "deck") deck();
else {
  color("whitesmoke") base();
  color("lightsteelblue") deck();
  ghosts();
}
