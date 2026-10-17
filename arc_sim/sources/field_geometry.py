"""Read the 2026 arena box geometry out of the Gazebo world file.

Pure standard library, so it runs under any Python 3 and is unit-testable
without a simulator. It exists so a non-Gazebo backend (ManiSkill, for one) can
build exactly the arena Gazebo uses, from the same file.

Source of truth, in the pinned controls_odin1_nav (deps/controls_odin1_nav):
    ros_ws/src/sentry_sim/worlds/arc_arena.sdf

That world is a single static model built from the team Onshape CAD. Every
element is an axis-aligned or pitched box. There are no meshes, no cylinders,
and no textures, so any physics engine can rebuild it from primitive boxes
without convex decomposition.

Frame: see docs/CONVENTIONS.md. Origin at field centre, +X Red to Blue
(12 m), +Y toward the High Ground (8 m), floor top at z = 0.012.

The world also holds 108 bumpy-road tiles and 25 visual markers.
`structural_boxes()` returns only the collidable field structure and leaves
those out; `TILE_PREFIXES` names what it filters and why. `all_boxes()`
returns everything.
"""
import xml.etree.ElementTree as ET
from dataclasses import dataclass

from .. import paths

DEP = 'controls_odin1_nav'

# Elements structural_boxes() leaves out. Keyed by name prefix.
#   tile    108 bumpy-road tiles, 0.4 x 0.4 x 0.007, 7 mm proud of the floor.
#           They chatter against the 65 mm wheels at a 1/60 s step.
#   marker  25 visual-only markers, 2 to 3 mm thick.
#   zone    Red and Blue zone decals, 2 mm.
#   capture Capture-point decal, 2 mm.
TILE_PREFIXES = ('tile', 'marker', 'zone', 'capture')

# Subsets selectable from config. 'full' is every structural box.
# 'red_half' is the Red side plus the shared centre structure, which is enough
# to drive, collide, and see an opponent.
RED_HALF = (
    'floor', 'perim_s', 'perim_e', 'perim_w',
    'centre_block',
    'long_base_m', 'long_panel_m', 'short_base_m', 'short_panel_m',
    'deck_back', 'deck_front_m',
    'ramp_outer_red', 'ramp_inner_red',
)


@dataclass(frozen=True)
class Box:
    """One field box, in the world frame.

    name    collision name from the SDF, without the trailing '_c'
    pos     (x, y, z) centre
    rpy     (roll, pitch, yaw) fixed-axis rotation
    size    (sx, sy, sz) full extents
    """
    name: str
    pos: tuple
    rpy: tuple
    size: tuple

    @property
    def is_rotated(self):
        return any(abs(a) > 1e-9 for a in self.rpy)


def default_world_path():
    """arc_arena.sdf in the sibling controls_odin1_nav checkout."""
    return paths.dep_file(DEP, 'ros_ws', 'src', 'sentry_sim', 'worlds', 'arc_arena.sdf')


def _pose(element):
    """SDF <pose> is 'x y z roll pitch yaw'. Absent means identity."""
    text = element.findtext('pose')
    if text is None:
        return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    v = [float(n) for n in text.split()]
    if len(v) != 6:
        raise ValueError(f'pose needs 6 numbers, got {len(v)}: {text!r}')
    return tuple(v[0:3]), tuple(v[3:6])


def all_boxes(world_path=None):
    """Every <collision> box in the world, in file order."""
    path = world_path or default_world_path()
    link = ET.parse(path).getroot().find('.//model/link')
    if link is None:
        raise ValueError(f'no model/link in {path}')
    boxes = []
    for collision in link.findall('collision'):
        size = collision.findtext('geometry/box/size')
        if size is None:
            # The source world is boxes only. A non-box collision means the CAD
            # export changed; fail loudly rather than silently dropping it.
            raise ValueError(
                f'{collision.get("name")} in {path} is not a box; '
                'this reader supports boxes only (see docs/CONVENTIONS.md)')
        pos, rpy = _pose(collision)
        name = collision.get('name', '')
        boxes.append(Box(
            name=name[:-2] if name.endswith('_c') else name,
            pos=pos, rpy=rpy,
            size=tuple(float(n) for n in size.split())))
    return boxes


def structural_boxes(world_path=None, subset='full'):
    """Collidable field structure, with tiles, markers and decals removed.

    subset  'full'     every structural box
            'red_half' RED_HALF only
    """
    boxes = [b for b in all_boxes(world_path)
             if not b.name.startswith(TILE_PREFIXES)]
    if subset == 'full':
        return boxes
    if subset == 'red_half':
        keep = set(RED_HALF)
        selected = [b for b in boxes if b.name in keep]
        missing = keep - {b.name for b in selected}
        if missing:
            raise ValueError(f'red_half names not in the world: {sorted(missing)}')
        return selected
    raise ValueError(f"subset must be 'full' or 'red_half', not {subset!r}")


if __name__ == '__main__':
    import sys
    which = sys.argv[1] if len(sys.argv) > 1 else 'full'
    selected = structural_boxes(subset=which)
    print(f'{which}: {len(selected)} boxes '
          f'(of {len(all_boxes())} collisions in the world)')
    print(f"{'name':20} {'centre':28} {'size':24} rot")
    for b in selected:
        c = '(' + ', '.join(f'{v:7.4f}' for v in b.pos) + ')'
        s = '(' + ', '.join(f'{v:6.3f}' for v in b.size) + ')'
        print(f'{b.name:20} {c:28} {s:24} '
              f'{"pitch %.5f" % b.rpy[1] if b.is_rotated else "-"}')
