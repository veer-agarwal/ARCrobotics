"""Resolve named deployment poses into an XML strategy without copying policy."""
import math
from copy import deepcopy
from pathlib import Path
import xml.etree.ElementTree as ET


def resolve_tree(source, goals, output):
    """Use the XML defaults unless the deployment supplies a complete goal set.

    Thresholds, control flow and scan settings always stay in the source XML.
    A generated XML file contains only deployment pose substitutions.
    """
    source = Path(source)
    tree = ET.parse(source)
    if tree.getroot().tag != 'root':
        raise ValueError('strategy needs a BehaviorTree.CPP <root>')
    if not {'red_home', 'blue_home', 'objective'} <= set(goals):
        return source
    names = sorted(name for name in goals if name.startswith('patrol_')) or ['objective']
    circuit = tree.find('.//Sequence[@name="PatrolCircuit"]')
    if circuit is not None:
        navigation = circuit.find('Navigate')
        spin = circuit.find('Spin')
        if navigation is None:
            raise ValueError('PatrolCircuit needs a Navigate template')
        templates = deepcopy(navigation), deepcopy(spin) if spin is not None else None
        for child in list(circuit):
            circuit.remove(child)
        for index, _ in enumerate(names):
            node = deepcopy(templates[0])
            node.set('goal', f'patrol_{index}')
            circuit.append(node)
            if templates[1] is not None:
                node = deepcopy(templates[1])
                node.set('goal', f'patrol_{index}_spin')
                circuit.append(node)
    for node in tree.findall('.//Navigate'):
        name = node.get('goal', '')
        key = {'home_red': 'red_home', 'home_blue': 'blue_home'}.get(name, name if name in goals else None)
        if name.startswith('patrol_'):
            index = int(name.removeprefix('patrol_'))
            key = names[index % len(names)]
        if key:
            pose = goals[key]
            values = (float(pose['x_m']), float(pose['y_m']), math.radians(pose['yaw_deg']))
            if not all(math.isfinite(value) for value in values):
                raise ValueError(f'non-finite deployment pose: {key}')
            for attr, value in zip(('x', 'y', 'yaw'), values):
                node.set(attr, str(value))
    output = Path(output)
    tree.write(output, encoding='utf-8', xml_declaration=True)
    return output
