# ARC 2027 fields and match rules

The two fields and the match rules ArcSim uses for the 2027 season (ARCC Season 2).

Source: **ARCC Season 2 Events Manual v1.0**, updated 2026-11-01,
<https://www.arc-robotics.org/participants/2027-manuals> (file
`2027_ARCC_Events_Manual.pdf`). Section and figure numbers below are the
manual's. Lengths are metres unless a unit is given; the manual's drawings are
in millimetres.

Tolerance (manual 3.2.1 and 4.2): dimensions ±10 %, ±5 mm for dimensions under
100 mm; angles ±3° for the Battlefield's structure and ±1° for its components.

How to read the tables:

- **Manual** means the value is printed in the manual's text or on a drawing.
- **Derived** means it follows from printed values by arithmetic.
- **Assumed** means the manual does not give it and ArcSim chose a value.
- **TBA** means the manual says it will be announced later.
- **Unclear** means the manual can be read more than one way; the reading used is stated.

## Where the manual differs from the numbers this work started from

The starting numbers were read from the dimension drawings by hand. Checked
against the manual on 2026-12-09, everything agreed except the rows below. None
of them moves an element to a different place.

| Item | Starting number | Manual | Used |
|---|---|---|---|
| Central Wall shape (Figure 3-3 plan and front elevation) | one wall 0.17 thick, 1.406 tall, 2.559 long, y -1.16 to 1.4 | a base 3.000 long, 0.17 thick, 0.422 tall, with a thin panel 2.559 long on it, 1.406 tall in total. The 3000 dimension spans the base and the 2559 dimension spans the panel, which is centred on the base | manual: base y -1.6 to 1.4, panel y -1.3795 to 1.1795 |
| Zig-zag pole position (Figure 3-6) | in a 0.2 x 0.2 square at the lower tier's corner, about x -3.2 to -3.0, y -1.2 to -1.0 | the pole's centre is 0.2 from each of the two edges, on a 0.25 x 0.25 base plate (Figure 3-10) | manual: centre (-3.2, -1.2), plate 0.25 square |
| Barrel heat lock (3.3.1.3) | lockout at heat limit + 100 | two levels: above the limit the launcher locks until heat is back to 0; above limit + 100 it locks for the rest of the game | manual |
| After a respawn (3.3.2.2) | 20 % HP, 10 s invincible | also "Weakened": the launcher stays locked until the robot occupies its Resupply Zone, which also ends the invincibility | manual |
| Sentry Tournament section | 4.2, 4.4, Figures 4-1 to 4-4 | the Sentry Tournament is section 5. It uses the 1v1 Tournament's field (4.2, Figures 4-1 to 4-4), HP recovery (4.3.2) and winning criteria (4.4) | same content, section 5 cited |
| Bumpy Road middle strip, x extent | -3.3 to 3.3 | 3200 from x = -3.3 to the Central Wall (Figure 3-3), which is eight 0.4 tiles | x -3.3 to -0.1 and 0.1 to 3.3, a 15 mm gap to the wall base |

## 3v3 field (`arc_2027_3v3`)

Manual 3.2, Figures 3-1 to 3-13.

Frame: origin at the field centre. +X runs from the Red side to the Blue side
(12 m). +Y runs from the Resupply Zone side (y = -4) to the Central High Ground
side (y = +4). The floor top is at z = 0.012, as in the other ArcSim worlds;
heights below are above the floor top. The field is mirrored about x = 0. The
Red side is given; Blue is x -> -x.

### Structure

| Element | Size | Place (Red side) | Height | Source |
|---|---|---|---|---|
| Battlefield interior | 12.0 x 8.0 | x -6 to 6, y -4 to 4 | | Manual 3.2.1 |
| Perimeter wall | thickness 0.1 | outside the interior | 0.5 | height: Manual, Figure 3-3 elevation. Thickness: **Assumed** (not dimensioned; 0.1 as in the Sentry Tournament world) |
| Starting Zone and Resupply Zone | 1.5 x 2.0 marking | x -6.0 to -4.5, y -4.0 to -2.0 | floor | Manual 3.2.2, Figure 3-4. Measured to the outer edge of 50.8 mm boundary tape |
| Side Wall | 2.0 long, 0.17 thick | x -6.0 to -4.0, centred on y = 0.0 | 0.422 | Manual, Figure 3-3. y: **Derived** from 3915 to the wall's near face |
| Central Wall base | 3.0 long, 0.17 thick | on x = 0, y -1.6 to 1.4 | 0.422 | Manual, Figure 3-3 |
| Central Wall panel | 2.559 long | on x = 0, y -1.3795 to 1.1795 | 0.422 to 1.406 | length and height: Manual. Thickness 0.026: **Assumed** (not dimensioned; last season's CAD panel) |
| Central High Ground | 3.0 x 2.0 platform | x -1.5 to 1.5, y 2.0 to 4.0, against the back wall | 0.21 | Manual 3.2.3, Figure 3-5 |
| Central High Ground ramps | 0.784 long (horizontal), 2.0 wide | x -2.284 to -1.5 and x 1.5 to 2.284 | 0 to 0.21, 15° | Manual 3.2.3. 0.784 and 0.21 give 15.0° |
| Side High Ground, lower tier | 1.0 x 1.0 | x -4.0 to -3.0, y -2.0 to -1.0 | 0.21 | Manual 3.2.3, Figures 3-3 and 3-6 |
| Side High Ground, upper tier | 1.0 x 1.0 | x -4.0 to -3.0, y -3.0 to -2.0 | 0.41 | Manual 3.2.3, Figures 3-3 and 3-6 |
| Central Limbo Bar | opening 0.6 wide, bar 0.0889 x 0.0381 | on x = 0, y 1.4 to 2.0, between the Central Wall and the Central High Ground | clearance 0.42 | Manual 3.2.6, Table 3-5, Figure 3-12 |
| Side Limbo Bar | opening 1.0 wide, bar 0.14 x 0.0381 | at x = -3.57, y -4.0 to -3.0, between the perimeter wall and the Side High Ground | clearance 0.30 | Manual 3.2.6, Table 3-5, Figure 3-13. x from the 2430 dimension |

### Details

| Element | Size | Place (Red side) | Source |
|---|---|---|---|
| Bumpy Road tile | 0.4 x 0.4, 2.5 mm thick, four bumps 350 x 53.8 mm raised 1.2 mm | | Manual 3.2.5, Figure 3-11 |
| Bumpy Road, middle strip | 8 x 4 tiles each side of the Central Wall | x -3.3 to -0.1, y -1.0 to 0.6 | Manual, Figure 3-3 |
| Bumpy Road, L-shape | 12 tiles | x -4.9 to -3.3, y 1.2 to 2.8, without the square x -4.9 to -4.1, y 2.0 to 2.8 | Manual, Figure 3-3 |
| Bump direction on the field | | long axis along Y | **Unclear**: Figure 3-11 shows one tile, not how tiles are turned on the field |
| Scoring Area | 0.3 x 0.3 platform, 0.05 tall, 50.8 mm tape outline | centre (-5.05, 3.0) | Manual 3.2.4.1, Figure 3-7. Centre: **Unclear**, the 800 and 850 dimensions are taken to the platform's edges |
| Pipe Chute | 52.5 mm round opening in a 0.2 x 0.2 plate | on top of the back wall at x = -5.15, opening centre 0.6 above the floor | Manual 3.2.4.3, Figure 3-7 |
| Zig-zag pole | 0.456 tall on a 0.25 x 0.25 base plate | centre (-3.2, -1.2) on the lower tier of the Side High Ground | height and plate: Manual 3.2.4.4, Figure 3-10. Shape: **TBA** ("Additional details about the zig-zag pole will be announced in a future release") |
| Objective A, cube | 0.1 x 0.1 x 0.1 | (0, 3.0), centre of the Central High Ground | Manual 3.2.4.2 |
| Objective B, bucket of pipes | bucket 0.2 diameter, 0.25 tall; 5 red and 5 blue pipes, each 0.5 long, 26.7 mm outer diameter | (0, -3.0), not fixed to the floor | Manual 3.2.4.3, Figure 3-9 |
| Objective C, donuts | 2 rings, 0.1 outer and 0.05 inner diameter, 0.025 thick | around the base of each zig-zag pole | Manual 3.2.4.4, Figure 3-10 |

### What the limbo bars mean for our Sentry

The sim Sentry is about 0.60 m tall (`locbr_z_top` 0.603 in
`sentry_dims.xacro`). A robot must be under 0.42 m to pass the Central Limbo
Bar and under 0.30 m to pass the Side Limbo Bars, so the Sentry passes none of
them. For its routes each limbo opening is a wall.

- **Leaving the Starting Zone.** The pocket around the Red zone is closed by
  the Side Wall (y = 0), the Side High Ground (x -4 to -3, y -3 to -1) and the
  Side Limbo Bar (y -4 to -3). The only way out for the Sentry is the gap
  between the end of the Side Wall and the Side High Ground: 0.915 m wide
  (y -1.0 to -0.085 at x = -4.0). The Sentry's armor footprint is 0.58 m square.
- **Crossing the centre line.** The opening between the Central Wall and the
  Central High Ground is closed to it. It crosses either south of the Central
  Wall (y below -1.6, a 2.4 m wide passage that holds the bucket at (0, -3)), or
  over the Central High Ground by its two 15° ramps.
- **The Side High Grounds** have no ramps, so the Sentry does not go onto them.

## Sentry Tournament field (`arc_2027_sentry_tournament`)

Manual 5.2, which points to 4.2 and Figures 4-1 to 4-4 (the 1v1 Tournament's
field). Already built as `arc_sentry_tournament.sdf`; see
[SCENARIOS.md](SCENARIOS.md).

Frame: origin at the field centre, +X from the Red side to the Blue side, +Y
toward the Red Starting Zone's side. The field is point-symmetric about the
origin.

| Element | Size | Place | Height | Source |
|---|---|---|---|---|
| Battlefield interior | 5.0 x 5.0 | x and y from -2.5 to 2.5 | | Manual 4.2 |
| Perimeter wall | thickness 0.1 | outside the interior | 0.5 | both **Assumed**: the manual gives neither for this field; 0.5 is the 3v3 wall |
| Red Starting Zone | 1.0 x 1.0 marking | x -2.5 to -1.5, y 1.5 to 2.5 | floor | Manual, Figure 4-3 |
| Blue Starting Zone | 1.0 x 1.0 marking | x 1.5 to 2.5, y -2.5 to -1.5 | floor | Manual, Figure 4-3 |
| Left bunker | 1.0 long, 0.17 thick | from (-1.1, -0.35) to (-0.5, 0.45) | 0.422 | Manual, Figures 4-3 and 4-4 |
| Right bunker | 1.0 long, 0.17 thick | from (0.5, -0.45) to (1.1, 0.35) | 0.422 | Manual, Figures 4-3 and 4-4 |

There is no Resupply Zone and there are no other obstacles.

## Match rules

### Sentry values

| Value | 3v3 | Sentry Tournament | Source |
|---|---|---|---|
| Battle length | 5 min | 2 min | Manual 3, 5 |
| Robot ID | 7 | 7 | Tables 3-1, 5-1 |
| Maximum HP | 400 | 400 | Tables 3-4, 5-2 |
| Initial Projectile Allowance (17 mm) | 750, cannot be increased | 250, cannot be increased | Tables 3-4, 5-2 |
| Barrel Heat Limit | 260 | 260 | Table 3-4 |
| Barrel Heat cooling | 30 per s | 30 per s | Table 3-4 |
| Projectile Speed Limit | 25 m/s | 25 m/s | Table 3-4 |
| Chassis Power Limit | 80 W | 120 W | Tables 3-4, 5-2 |
| HP recovery | 25 % of maximum HP per second while occupying its own Resupply Zone | 50 % of the projectile damage it deals | 3.3.2.1, 4.3.2 |
| Respawn | yes | no | 3.3.2.2, Table 5-2 |

### Damage, heat and penalties (both events, manual 3.3.1)

| Rule | Value | Source |
|---|---|---|
| 17 mm projectile hit | 20 HP | Table 3-8 |
| 42 mm projectile hit | 200 HP | Table 3-8 |
| Collision on an Armor Module | 2 HP | Table 3-8 |
| Shortest time between two detected hits on one Armor Module | 50 ms (up to 200 ms after a 42 mm hit) | 3.3.1.1 |
| Speed a projectile needs to be detected | above 12 m/s for 17 mm, above 8 m/s for 42 mm, measured normal to the plate | Table 3-7 |
| Heat per shot | 10 for 17 mm, 100 for 42 mm | 3.3.1.3 |
| Cooling | every 100 ms, by the cooling rate / 10 | 3.3.1.3 |
| Heat above the limit | launcher locked until heat is back to 0 | 3.3.1.3, Figure 3-14 |
| Heat above the limit + 100 (17 mm) | launcher locked for the rest of the game | 3.3.1.3 |
| 17 mm shot faster than the limit by less than 5 m/s | launcher locked 15 s | Table 3-9 |
| by 5 m/s or more, less than 10 m/s | launcher locked 20 s | Table 3-9 |
| by 10 m/s or more | launcher locked for the rest of the game | Table 3-9 |
| Chassis power above the limit | buffer energy (60 J) drains by the excess; at 0 the chassis is powered off for 5 s | 3.3.1.4 |
| Abnormal disconnection | 5 % of maximum HP lost per second | Table 3-10 |

### 3v3: recovery, respawn and winning

| Rule | Value | Source |
|---|---|---|
| Resupply Zone recovery | 25 % of maximum HP per second | 3.3.2.1 |
| First respawn | 5 s after being defeated | 3.3.2.2 |
| Each later respawn | 5 s longer than the one before | 3.3.2.2 |
| On defeat | Barrel Heat resets to 0 | 3.3.2.2 |
| After respawn | 20 % of maximum HP, Invincible for 10 s, Weakened (launcher locked) | 3.3.2.2 |
| Occupying the own Resupply Zone | ends Weakened and Invincible | 3.3.2.2 |
| Objective A in a Scoring Area | 1 Victory Point per second | Table 3-13 |
| Objective B pipe turned in | 30 Victory Points, to the team of the pipe's colour | Table 3-13 |
| Objective C donut in a Scoring Area | 5 Victory Points per second per donut | Table 3-13 |
| Robot defeated | 20 Victory Points to the other team | Table 3-13 |
| Win | first to 300 Victory Points ends the Battle. At time: more Victory Points, then more Attack Damage dealt, then more Total Remaining HP, else a draw | 3.3.5 |

### Sentry Tournament: winning (manual 5.3, which uses 4.4)

In this order:

1. A robot's HP is brought to zero: the other team wins.
2. Time is up and neither is defeated: more remaining HP wins.
3. Equal remaining HP: the team that did not take the first damage of the game wins.
4. Both at full HP: more shots fired wins.
5. Both at full HP and equal shots: the side that fired first wins.
6. Both at full HP and no shots: the lighter robot wins (weighed at Inspection).
7. Otherwise a draw.

## Unclear or to be announced

| Item | State |
|---|---|
| Zig-zag pole shape | **TBA** in a future release of the manual. Only its height (456 mm) and base plate (250 mm) are given |
| Central Wall panel thickness | not dimensioned |
| Perimeter wall thickness | not dimensioned |
| Sentry Tournament wall height | not given |
| Bump direction of the Bumpy Road tiles on the field | not shown |
| Scoring Area: whether 800 and 850 are to the platform or to the tape | not stated; 50.8 mm either way |
| Central Limbo Bar length | the 600 opening is given; Figure 3-12 shows the bar running on to the Central Wall panel and a post at the Central High Ground |
| Format of each tournament, setup time for the Sentry Tournament | in the ARCC Site Manual, which is "Coming soon" |
