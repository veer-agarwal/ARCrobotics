#!/usr/bin/env python3
"""Unpack the Onshape CAD mesh export (sentry_cad_meshes*.zip) into meshes/cad/ and regenerate
urdf/sentry_visuals.xacro.

    import_cad_meshes.py [--zip PATH] [--to-stl] [--decimate 0.5]

    --zip       the export zip. Default: the newest sentry_cad_meshes*.zip in /mnt/c/Users/*/Downloads
                (WSL), ~/Downloads, or the current directory.
    --to-stl    convert every .glb to binary STL (needs `pip install trimesh`) and point the manifest at
                the .stl files. STL is the safer choice for Gazebo + RViz; glb works too but needs a
                glTF-capable mesh loader.
    --decimate  with --to-stl: keep this fraction of the faces (trimesh quadric decimation; skipped
                silently when the function is unavailable).

Zip layout expected:  manifest.json, parts/p000.glb ... (units metres, one file per unique part; several
occurrences share a file). meshes/cad/ is wiped first. Afterwards scripts/gen_visuals.py runs and a summary
(file count, size, occurrences per link) is printed. Rebuild the workspace (colcon build) so the installed
share dir gets the meshes, or use --symlink-install.
"""
import argparse
import glob
import json
import os
import shutil
import subprocess
import sys
import zipfile

def _pkg_root():
    """Package root: the source tree (scripts/..), or share/sentry_sim when run from the install space
    (lib/sentry_sim/<script> -> <prefix>/share/sentry_sim), so meshes/ and urdf/ resolve in both."""
    here = os.path.dirname(os.path.abspath(__file__))
    src = os.path.dirname(here)
    if os.path.isdir(os.path.join(src, 'urdf')):
        return src
    share = os.path.join(os.path.dirname(src), 'share', 'sentry_sim')
    return share if os.path.isdir(os.path.join(share, 'urdf')) else src


PKG = _pkg_root()
CAD_DIR = os.path.join(PKG, 'meshes', 'cad')
GEN_VISUALS = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'gen_visuals.py')  # next to this script (scripts/ or lib/sentry_sim/)
ZIP_GLOB = 'sentry_cad_meshes*.zip'


def find_zip():
    """Newest sentry_cad_meshes*.zip in the Windows Downloads (WSL), ~/Downloads, or the cwd."""
    patterns = [os.path.join('/mnt/c/Users', '*', 'Downloads', ZIP_GLOB),
                os.path.join(os.path.expanduser('~'), 'Downloads', ZIP_GLOB),
                os.path.join(os.getcwd(), ZIP_GLOB)]
    hits = []
    for pat in patterns:
        hits += glob.glob(pat)
    hits = [h for h in hits if os.path.isfile(h)]
    if not hits:
        return None
    return max(hits, key=os.path.getmtime)


def extract(zip_path, dest):
    """Extract manifest.json + parts/*.glb|stl into dest (flattening a single top-level folder). Returns
    the list of extracted mesh files."""
    if os.path.isdir(dest):
        shutil.rmtree(dest)
    os.makedirs(os.path.join(dest, 'parts'))
    meshes = []
    with zipfile.ZipFile(zip_path) as zf:
        names = zf.namelist()
        manifest_members = [n for n in names if os.path.basename(n) == 'manifest.json' and not n.startswith('__MACOSX')]
        if not manifest_members:
            sys.exit(f'import_cad_meshes.py: no manifest.json inside {zip_path}')
        manifest_member = min(manifest_members, key=len)
        prefix = manifest_member[:-len('manifest.json')]
        for n in names:
            if not n.startswith(prefix) or n.endswith('/'):
                continue
            rel = n[len(prefix):]
            parts = rel.split('/')
            if '..' in parts or rel.startswith('/'):
                continue  # zip-slip guard
            if rel == 'manifest.json':
                target = os.path.join(dest, 'manifest.json')
            elif len(parts) == 2 and parts[0] == 'parts' and parts[1].lower().endswith(('.glb', '.gltf', '.stl', '.dae', '.obj')):
                target = os.path.join(dest, 'parts', parts[1])
                meshes.append(target)
            else:
                continue
            with zf.open(n) as src, open(target, 'wb') as dst:
                shutil.copyfileobj(src, dst)
    # keep the directory in git even when the meshes are removed again
    open(os.path.join(dest, '.gitkeep'), 'a').close()
    return meshes


def to_stl(cad_dir, manifest, decimate=None):
    """Convert every .glb referenced by the manifest to binary STL; rewrite the 'file' fields.
    Returns the number of converted files, or None if trimesh is missing."""
    try:
        import trimesh
    except ImportError:
        return None
    converted = {}   # glb rel path -> stl rel path (or the glb itself when conversion failed)
    failed = []
    for occ in manifest.get('occurrences', []):
        f = occ.get('file')
        if not isinstance(f, str) or not f.lower().endswith(('.glb', '.gltf')):
            continue
        if f not in converted:
            src = os.path.join(cad_dir, f)
            dst_rel = os.path.splitext(f)[0] + '.stl'
            dst = os.path.join(cad_dir, dst_rel)
            try:
                mesh = trimesh.load(src, force='mesh')
                if isinstance(mesh, trimesh.Scene):  # force='mesh' should already flatten; be safe
                    mesh = trimesh.util.concatenate(tuple(g for g in mesh.dump()))
                if decimate is not None and 0.0 < decimate < 1.0 and len(mesh.faces) > 100:
                    target = max(12, int(len(mesh.faces) * decimate))
                    try:
                        try:
                            dec = mesh.simplify_quadric_decimation(face_count=target)
                        except TypeError:
                            dec = mesh.simplify_quadric_decimation(target)
                        if dec is not None and len(dec.faces) > 0:
                            mesh = dec
                    except (ImportError, AttributeError, ModuleNotFoundError, ValueError):
                        pass  # decimation backend unavailable: keep the full mesh
                mesh.export(dst, file_type='stl')  # binary STL
            except Exception as e:  # noqa: BLE001  (unreadable glb etc.: keep it as glb)
                failed.append(f'{f}: {e}')
                if os.path.exists(dst):
                    os.remove(dst)
                converted[f] = f
            else:
                os.remove(src)
                converted[f] = dst_rel
        occ['file'] = converted[f]
    if failed:
        print(f'WARNING: {len(failed)} file(s) could not be converted and stay .glb:')
        for line in failed[:10]:
            print('   - ' + line)
    return sum(1 for k, v in converted.items() if k != v)


def summarize(cad_dir, manifest):
    files = sorted(glob.glob(os.path.join(cad_dir, 'parts', '*')))
    total = sum(os.path.getsize(f) for f in files)
    per_link = {}
    for occ in manifest.get('occurrences', []):
        per_link[occ.get('link', '?')] = per_link.get(occ.get('link', '?'), 0) + 1
    exts = {}
    for f in files:
        e = os.path.splitext(f)[1].lower()
        exts[e] = exts.get(e, 0) + 1
    print(f'meshes: {len(files)} files in {os.path.join(cad_dir, "parts")} '
          f'({", ".join(f"{n} {e}" for e, n in sorted(exts.items()))}), {total / 1e6:.1f} MB')
    print(f'occurrences: {len(manifest.get("occurrences", []))} total; ' +
          ', '.join(f'{k}: {v}' for k, v in sorted(per_link.items())))
    frames = manifest.get('frames') or {}
    print(f'frames: cad_to_robot_translation {frames.get("cad_to_robot_translation")}, '
          f'pitch_link_origin_robot {frames.get("pitch_link_origin_robot")}')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--zip', default=None, help='export zip (default: newest sentry_cad_meshes*.zip in Downloads / cwd)')
    ap.add_argument('--to-stl', action='store_true', help='convert glb -> binary STL (needs trimesh)')
    ap.add_argument('--decimate', type=float, default=None, help='with --to-stl: fraction of faces to keep, e.g. 0.5')
    ap.add_argument('--dest', default=CAD_DIR, help=argparse.SUPPRESS)  # for tests
    ap.add_argument('--no-gen', action='store_true', help=argparse.SUPPRESS)  # for tests
    args = ap.parse_args(argv)

    zip_path = args.zip or find_zip()
    if not zip_path or not os.path.isfile(zip_path):
        sys.exit('import_cad_meshes.py: no zip found. Pass --zip PATH (looked for sentry_cad_meshes*.zip in '
                 '/mnt/c/Users/*/Downloads, ~/Downloads and the current directory).')
    print(f'zip: {zip_path} ({os.path.getsize(zip_path) / 1e6:.1f} MB)')
    dest = os.path.abspath(args.dest)
    print(f'unpacking into {dest} (previous contents removed)')
    meshes = extract(zip_path, dest)
    manifest_path = os.path.join(dest, 'manifest.json')
    with open(manifest_path, encoding='utf-8') as f:
        manifest = json.load(f)
    print(f'extracted manifest.json + {len(meshes)} mesh files')

    if args.to_stl:
        n = to_stl(dest, manifest, args.decimate)
        if n is None:
            print('WARNING: --to-stl requested but `import trimesh` failed (pip install trimesh); keeping the .glb files')
        else:
            with open(manifest_path, 'w', encoding='utf-8') as f:
                json.dump(manifest, f, ensure_ascii=False, indent=1)
            print(f'converted {n} glb -> binary STL' + (f' (decimated to {args.decimate:g} of the faces)'
                                                        if args.decimate else ''))

    summarize(dest, manifest)

    if not args.no_gen:
        cmd = [sys.executable, GEN_VISUALS, '--manifest', manifest_path]
        if dest != CAD_DIR:
            cmd += ['--out', os.path.join(os.path.dirname(dest), 'sentry_visuals.xacro')]
        res = subprocess.run(cmd)
        if res.returncode != 0:
            sys.exit(f'import_cad_meshes.py: gen_visuals.py failed (exit {res.returncode})')
        print('done. Rebuild (colcon build) so the installed share dir has the meshes, then launch; '
              'cad_visuals:=false gives the box model back.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
