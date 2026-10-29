"""Interpret RMOSS shot/contact events; no physics or referee rules live here."""
import re


def impact_event(text):
    shooter, separator, target = text.partition(',')
    if not separator or '/' not in shooter or not target:
        return None
    parts = [p for p in target.split('/') if p]
    kind, robot, plate = 'environment', None, None
    for index, part in enumerate(parts):
        match = re.fullmatch(r'armor_plate_(\d+)', part)
        if match and parts[-1] == 'target_collision':
            kind, plate = 'armor', int(match[1])
            robot = parts[index - 1] if index else None
            break
    if kind != 'armor' and parts[-1:] == ['body_collision']:
        kind = 'body'
        robot = parts[-3] if len(parts) >= 3 else None
    if kind == 'environment' and any('wall' in p.lower() or 'obstruction' in p.lower() for p in parts):
        kind = 'wall'
    return {'shooter': shooter, 'kind': kind, 'robot': robot, 'plate': plate, 'target': target}
