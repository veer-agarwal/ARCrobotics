#!/usr/bin/env python3
"""Build the Sentry model files for a given drivetrain (CONTRACT.md v0.4 addendum).

    build_model.py --drive mecanum --with-odin1 true --with-camera false --out-dir /tmp/sentry_model

Steps
  1. xacro urdf/sentry.urdf.xacro drive:=.. with_odin1:=.. with_camera:=.. cad_visuals:=..  ->  <out-dir>/sentry.urdf
  2. if `gz` is on PATH:  gz sdf -p sentry.urdf                              ->  <out-dir>/sentry.sdf
  3. drive == mecanum: post-process the SDF so every <m>_wheel_link collision gets
         <fdir1 gz:expressed_in="base_footprint">x y z</fdir1>
     with the body-frame roller (free) direction  fl,rr -> 0.7071 0.7071 0 ; fr,rl -> 0.7071 -0.7071 0.
     URDF cannot express a friction direction fixed in the body frame, which is why the mecanum robot is
     spawned from this SDF (launch/sim.launch.py uses `-file sentry.sdf` for drive != swerve).
     xdrive needs no rewrite: its free direction is the wheel axle, already correct in the URDF.

Exit status: non-zero only if xacro fails or the output cannot be written. A missing `gz` is a warning
(the URDF is still written; swerve does not need the SDF at all).

Options
  --drive        swerve | mecanum | xdrive            (swerve)
  --with-odin1   true | false                        (true)
  --with-camera  true | false                        (false)
  --cad-visuals  true | false                        (false)  CAD mesh visuals (meshes/cad), forwarded to the xacro
  --out-dir      output directory                    (/tmp/sentry_model)
  --xacro        path to sentry.urdf.xacro           (auto: share dir, then source tree)
  --print-frames list the link names found in the generated SDF (or URDF if no SDF)
"""
import argparse
import os
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

GZ_NS = 'http://gazebosim.org/schema'
MODULES = ['fl', 'fr', 'rl', 'rr']
# body-frame free (roller) direction per mecanum wheel, standard X pattern (CONTRACT.md)
MECANUM_ROLLER_DIR = {
    'fl': '0.7071 0.7071 0',
    'fr': '0.7071 -0.7071 0',
    'rl': '0.7071 -0.7071 0',
    'rr': '0.7071 0.7071 0',
}


def _bool_str(value):
    return 'true' if str(value).strip().lower() in ('true', '1', 'yes', 'on') else 'false'


def find_xacro_file(explicit=None):
    """Locate sentry.urdf.xacro: explicit path, installed share dir, then the source tree next to this script."""
    candidates = []
    if explicit:
        candidates.append(explicit)
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(os.path.join(get_package_share_directory('sentry_sim'), 'urdf', 'sentry.urdf.xacro'))
    except Exception:
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    candidates.append(os.path.join(os.path.dirname(here), 'urdf', 'sentry.urdf.xacro'))          # source tree
    candidates.append(os.path.join(os.path.dirname(os.path.dirname(here)), 'share', 'sentry_sim',
                                   'urdf', 'sentry.urdf.xacro'))                                  # lib/sentry_sim -> share
    for c in candidates:
        if c and os.path.isfile(c):
            return c
    raise FileNotFoundError('sentry.urdf.xacro not found; tried: ' + ', '.join(candidates))


def run_xacro(xacro_file, drive, with_odin1, with_camera, out_urdf, cad_visuals='false'):
    xacro_exe = shutil.which('xacro')
    cmd = [xacro_exe] if xacro_exe else [sys.executable, '-m', 'xacro']
    cmd += [xacro_file, f'drive:={drive}', f'with_odin1:={with_odin1}', f'with_camera:={with_camera}',
            f'cad_visuals:={cad_visuals}']
    if not xacro_exe:
        try:
            import xacro  # noqa: F401
        except ImportError:
            sys.exit('build_model.py: xacro is not installed (no `xacro` on PATH and `import xacro` fails)')
    res = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if (res.returncode != 0 or not res.stdout.strip()) and '$(find sentry_sim)' in open(xacro_file).read():
        # No ament index (source tree without a sourced ROS env): resolve $(find sentry_sim) to the
        # package root ourselves (<root>/urdf/sentry.urdf.xacro) and retry on a temp copy.
        pkg_root = os.path.dirname(os.path.dirname(os.path.abspath(xacro_file)))
        tmp = os.path.join(os.path.dirname(os.path.abspath(xacro_file)), '.build_model_tmp.xacro')
        with open(xacro_file) as f, open(tmp, 'w') as g:
            g.write(f.read().replace('$(find sentry_sim)', pkg_root))
        try:
            cmd[cmd.index(xacro_file)] = tmp
            res2 = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        finally:
            try:
                os.remove(tmp)
            except OSError:
                pass
        if res2.returncode == 0 and res2.stdout.strip():
            print('build_model.py: note: $(find sentry_sim) resolved locally to ' + pkg_root, file=sys.stderr)
            res = res2
    if res.returncode != 0 or not res.stdout.strip():
        sys.exit('build_model.py: xacro failed (exit {}): {}\n{}'.format(
            res.returncode, ' '.join(cmd), res.stderr.strip()))
    with open(out_urdf, 'w') as f:
        f.write(res.stdout)
    return out_urdf


def run_gz_sdf(urdf_path, out_sdf):
    """gz sdf -p <urdf> -> out_sdf. Returns the path, or None (with a warning) if gz is missing or fails."""
    gz = shutil.which('gz')
    if not gz:
        print('build_model.py: WARNING `gz` not on PATH; SDF not generated (mecanum friction directions '
              'need the SDF; swerve/xdrive are fine with the URDF).', file=sys.stderr)
        return None
    res = subprocess.run([gz, 'sdf', '-p', urdf_path], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if res.returncode != 0 or '<sdf' not in res.stdout:
        print('build_model.py: WARNING `gz sdf -p` failed (exit {}): {}'.format(
            res.returncode, res.stderr.strip()), file=sys.stderr)
        return None
    with open(out_sdf, 'w') as f:
        f.write(res.stdout)
    return out_sdf


def _link_names(root):
    return [l.get('name', '') for l in root.iter('link')]


def _wheel_link_for(module, root):
    """The <link> element for module <m>: exact <m>_wheel_link, else a link whose name starts with the module
    prefix and ends with wheel_link (sdformat lumping can rename links)."""
    exact = f'{module}_wheel_link'
    for link in root.iter('link'):
        if link.get('name') == exact:
            return link
    for link in root.iter('link'):
        n = link.get('name', '')
        if n.startswith(module + '_') and n.endswith('wheel_link'):
            return link
    return None


def patch_mecanum_sdf(sdf_path, body_frame='base_footprint'):
    """Set <fdir1 gz:expressed_in=body_frame> on every mecanum wheel collision. Returns the number patched."""
    ET.register_namespace('gz', GZ_NS)
    tree = ET.parse(sdf_path)
    root = tree.getroot()
    names = _link_names(root)
    if body_frame not in names:
        fallback = names[0] if names else body_frame
        print(f'build_model.py: WARNING link {body_frame!r} not in the SDF; expressed_in={fallback!r}',
              file=sys.stderr)
        body_frame = fallback
    patched = 0
    for m in MODULES:
        link = _wheel_link_for(m, root)
        if link is None:
            print(f'build_model.py: WARNING no wheel link for module {m} in the SDF', file=sys.stderr)
            continue
        for col in link.findall('collision'):
            surface = col.find('surface')
            if surface is None:
                surface = ET.SubElement(col, 'surface')
            friction = surface.find('friction')
            if friction is None:
                friction = ET.SubElement(surface, 'friction')
            ode = friction.find('ode')
            if ode is None:
                ode = ET.SubElement(friction, 'ode')
            fdir1 = ode.find('fdir1')
            if fdir1 is None:
                fdir1 = ET.SubElement(ode, 'fdir1')
            fdir1.text = MECANUM_ROLLER_DIR[m]
            fdir1.set(f'{{{GZ_NS}}}expressed_in', body_frame)
            patched += 1
    # ET puts xmlns:gz on the root automatically when a namespaced attribute is present.
    tree.write(sdf_path, xml_declaration=True, encoding='unicode')
    # ET drops the original xml declaration attributes; make sure the file starts with a plain declaration
    with open(sdf_path) as f:
        text = f.read()
    if not text.lstrip().startswith('<?xml'):
        text = "<?xml version='1.0' encoding='utf-8'?>\n" + text
    with open(sdf_path, 'w') as f:
        f.write(text)
    if 'xmlns:gz=' not in text:
        print('build_model.py: WARNING xmlns:gz was not declared on <sdf>', file=sys.stderr)
    return patched


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--drive', default='swerve', choices=['swerve', 'mecanum', 'xdrive'])
    ap.add_argument('--with-odin1', default='true')
    ap.add_argument('--with-camera', default='false')
    ap.add_argument('--cad-visuals', default='false', help='true | false (CAD mesh visuals from meshes/cad)')
    ap.add_argument('--out-dir', default='/tmp/sentry_model')
    ap.add_argument('--xacro', default=None, help='path to sentry.urdf.xacro')
    ap.add_argument('--print-frames', action='store_true', help='list link names found')
    args = ap.parse_args(argv)

    try:
        xacro_file = find_xacro_file(args.xacro)
    except FileNotFoundError as e:
        sys.exit(f'build_model.py: {e}')
    os.makedirs(args.out_dir, exist_ok=True)
    out_urdf = os.path.join(args.out_dir, 'sentry.urdf')
    out_sdf = os.path.join(args.out_dir, 'sentry.sdf')

    run_xacro(xacro_file, args.drive, _bool_str(args.with_odin1), _bool_str(args.with_camera), out_urdf,
              _bool_str(args.cad_visuals))
    print(f'URDF: {out_urdf}')

    sdf = run_gz_sdf(out_urdf, out_sdf)
    if sdf is None:
        if os.path.exists(out_sdf):
            os.remove(out_sdf)  # never leave a stale SDF from a previous drive behind
        if args.drive == 'mecanum':
            print('build_model.py: WARNING mecanum without an SDF: fdir1 stays in the wheel frame, so the '
                  'roller friction directions will be WRONG if the URDF is spawned.', file=sys.stderr)
    else:
        if args.drive == 'mecanum':
            n = patch_mecanum_sdf(sdf)
            print(f'patched {n} mecanum wheel collision(s) with body-frame fdir1')
        print(f'SDF:  {sdf}')

    if args.print_frames:
        src = sdf or out_urdf
        root = ET.parse(src).getroot()
        print(f'links in {os.path.basename(src)}:')
        for n in _link_names(root):
            print('  ' + n)
    return 0


if __name__ == '__main__':
    sys.exit(main())
