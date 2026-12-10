#!/usr/bin/env python3
"""Generate a new, otherwise identical P2 world for a controlled lighting trial."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET


PRESETS = {
    'normal': ('0.60 0.60 0.60 1', '0.85 0.85 0.85 1', '0.8 0.1 -1'),
    'dim': ('0.15 0.15 0.15 1', '0.22 0.22 0.22 1', '0.8 0.1 -1'),
    'sidelit': ('0.20 0.20 0.20 1', '0.90 0.85 0.75 1', '0.10 1 -0.2'),
}


def make_world(source, target, preset):
    """Change scene lighting only. Never overwrite source or previous trial data."""
    tree = ET.parse(source)
    world = tree.getroot().find('world')
    if world is None or not any(world.find(f"model[@name='{entity}']") is not None
                                for entity in ('p2_board', 'target_person')):
        raise ValueError('input must be the P2 exhibit or V1 tracking_open SDF world')
    if preset not in PRESETS:
        raise ValueError('unknown lighting preset')
    ambient, diffuse, direction = PRESETS[preset]
    light = 'sun' if world.find("model[@name='target_person']") is not None else 'exhibit_light'
    for path, value in (('scene/ambient', ambient),
                        (f"light[@name='{light}']/diffuse", diffuse),
                        (f"light[@name='{light}']/direction", direction)):
        node = world.find(path)
        if node is None:
            raise ValueError('missing P2 world field ' + path)
        if preset != 'normal':  # preserve the original V1 lighting control exactly
            node.text = value
    with Path(target).open('xb') as stream:
        tree.write(stream, encoding='utf-8', xml_declaration=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path, help='tracking_open.world (person) or p2_exhibit.world (board)')
    parser.add_argument('preset', choices=PRESETS)
    parser.add_argument('target', type=Path, help='new .world file, must not exist')
    args = parser.parse_args()
    make_world(args.source, args.target, args.preset)


if __name__ == '__main__':
    main()
