#!/usr/bin/env python3
"""Instance-level RoboMaster team armor materials and official stickers.

The same robot/world model definition may be spawned for both teams.  This
module applies high-saturation emissive red/blue light-bar materials, dark
armor-plate body materials and official sticker textures directly to a parsed
model instance.  Every operation is idempotent: applying it repeatedly yields
the same XML tree.
"""
from __future__ import annotations

from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT / 'assets/simulation'
TEXTURE_ROOT = 'model://rm21_armor_module/materials/textures'

# Exact initial render parameters from the approved simulation plan.
TEAM_MATERIALS = {
    'red': {
        'ambient': '0.30 0.01 0.01 1',
        'diffuse': '0.85 0.025 0.015 1',
        'emissive': '1.0 0.035 0.025 1',
        'specular': '0.08 0.02 0.02 1',
    },
    'blue': {
        'ambient': '0.05 0.35 0.85 1',
        'diffuse': '0.08 0.75 1.0 1',
        'emissive': '0.025 0.18 1.0 1',
        'specular': '0.04 0.08 0.15 1',
    },
}

DARK_ARMOR_MATERIAL = {
    'ambient': '0.08 0.08 0.08 1',
    'diffuse': '0.035 0.035 0.035 1',
    'specular': '0.25 0.25 0.25 1',
}

SMALL_TEXTURES = tuple(f'small_num{n}.png' for n in range(1, 6))
LARGE_TEXTURES = tuple(f'large_num{n}.png' for n in (1, 3, 4, 5))
OFFICIAL_TEXTURES = SMALL_TEXTURES + LARGE_TEXTURES + (
    'large_sentry.png', 'small_outpost.png', 'large_base.png', 'small_base.png')


def _team(team: str) -> str:
    normalized = str(team).strip().lower()
    if normalized not in TEAM_MATERIALS:
        raise ValueError(f'unsupported team: {team!r}')
    return normalized


def _family_model(family: str) -> str:
    normalized = str(family or 'rm21').strip().lower()
    if normalized.startswith('model://'):
        normalized = normalized.removeprefix('model://')
    if normalized.endswith('_armor_module'):
        return normalized
    if normalized in ('rm21', 'rm22', 'rm25'):
        return 'rm21_armor_module'
    return 'rm21_armor_module'


def resolve_sticker(family: str, armor_size: str, role: str,
                    number: int | None = None,
                    asset_root: Path | None = None) -> str:
    """Return an existing official sticker URI.

    ``large_num2.png`` is intentionally absent from the repository, so large
    armor with number 2 falls back to ``large_num1.png`` instead of producing
    a dangling URI.  All returned basenames are present in the asset tree.
    """
    del family  # Official textures are shared in rm21_armor_module.
    size = str(armor_size or 'small').strip().lower()
    kind = str(role or 'infantry').strip().lower()
    if size not in ('small', 'large'):
        raise ValueError(f'unsupported armor_size: {armor_size!r}')

    if kind in ('outpost', 'tower'):
        name = 'small_outpost.png'
    elif kind in ('base', 'base_armor'):
        name = 'small_base.png' if size == 'small' else 'large_base.png'
    elif kind in ('sentry', 'sentry_robot') and size == 'large':
        name = 'large_sentry.png'
    else:
        value = 3 if number is None else int(number)
        if size == 'small':
            value = min(5, max(1, value))
            name = f'small_num{value}.png'
        else:
            if value == 2 or value not in (1, 3, 4, 5):
                # The official set has no large_num2.png.
                value = 1 if value == 2 else 3
            name = f'large_num{value}.png'

    if name not in OFFICIAL_TEXTURES:
        raise ValueError(f'unregistered sticker texture: {name}')
    uri = f'{TEXTURE_ROOT}/{name}'
    if asset_root is not None:
        path = Path(asset_root) / 'models' / 'rm21_armor_module' / \
            'materials' / 'textures' / name
        if not path.is_file():
            raise FileNotFoundError(path)
    return uri


def _set_material(visual: ET.Element, values: dict[str, str],
                  keep_pbr: bool = False) -> None:
    material = visual.find('material')
    if material is None:
        material = ET.SubElement(visual, 'material')
    pbr = material.find('pbr')
    for child in list(material):
        if keep_pbr and child is pbr:
            continue
        material.remove(child)
    for key in ('ambient', 'diffuse', 'emissive', 'specular'):
        if key not in values:
            continue
        element = material.find(key)
        if element is None:
            element = ET.Element(key)
            # Keep ambient/diffuse/emissive/specular ahead of pbr for stability.
            if pbr is not None:
                material.insert(list(material).index(pbr), element)
            else:
                material.append(element)
        element.text = values[key]
    # Stable child ordering regardless of input.
    order = {'ambient': 0, 'diffuse': 1, 'specular': 2, 'emissive': 3}
    children = list(material)
    children.sort(key=lambda item: (0 if item.tag == 'pbr' else 1,
                                    order.get(item.tag, 9)))
    for child in list(material):
        material.remove(child)
    for child in children:
        material.append(child)


def _ensure_light_bar_augment(link: ET.Element, material_values: dict[str, str]) -> None:
    """Add wider team-coloured light bars matching real armor LED width.

    The original small_armor_light_bar mesh renders only ~4 mm wide strips;
    armor_v8's colour head then tends to classify blue armor as white,
    especially at 1.5-3 m.  Widening the emissive side bars to ~14 mm keeps
    the exact required emissive colours and makes colour classification robust.
    """
    template = link.find("visual[@name='light_bar_visual']")
    flags = '2'
    if template is not None:
        flag_text = template.findtext('visibility_flags')
        if flag_text:
            flags = flag_text.strip()
    for side, y_center in (('left', -0.059), ('right', 0.059)):
        name = f'team_light_bar_augment_{side}'
        existing = [v for v in link.findall('visual') if v.get('name') == name]
        if existing:
            visual = existing[0]
            for extra in existing[1:]:
                link.remove(extra)
        else:
            visual = ET.SubElement(link, 'visual', name=name)
        for child in list(visual):
            visual.remove(child)
        ET.SubElement(visual, 'pose').text = f'0.020 {y_center} 0.0625 0 0 0'
        geometry = ET.SubElement(visual, 'geometry')
        box = ET.SubElement(geometry, 'box')
        ET.SubElement(box, 'size').text = '0.010 0.014 0.058'
        _set_material(visual, material_values)
        ET.SubElement(visual, 'visibility_flags').text = flags


def _link_armor_size(link_name: str, visuals: list[ET.Element]) -> str:
    if 'large' in link_name.lower():
        return 'large'
    for visual in visuals:
        for uri in visual.findall('.//albedo_map'):
            if uri.text and 'large_' in uri.text:
                return 'large'
        geometry_uri = visual.find('geometry/mesh/uri')
        if geometry_uri is not None and geometry_uri.text and \
                'large_armor' in geometry_uri.text:
            return 'large'
    return 'small'


def _set_sticker_uri(visual: ET.Element, uri_text: str) -> None:
    material = visual.find('material')
    if material is None:
        material = ET.SubElement(visual, 'material')
    pbr = material.find('pbr')
    if pbr is None:
        pbr = ET.SubElement(material, 'pbr')
    metal = pbr.find('metal')
    if metal is None:
        metal = ET.SubElement(pbr, 'metal')
    albedo = metal.find('albedo_map')
    if albedo is None:
        albedo = ET.SubElement(metal, 'albedo_map')
    albedo.text = uri_text
    for tag, text in (('metalness', '0'), ('roughness', '1')):
        if metal.find(tag) is None:
            ET.SubElement(metal, tag).text = text
    _set_material(visual, {
        'ambient': '0.28 0.28 0.28 1',
        'diffuse': '0.42 0.42 0.42 1',
        'specular': '0.05 0.05 0.05 1',
    }, keep_pbr=True)


def apply_team(model: ET.Element, team: str, role: str = 'infantry',
               number: int | None = None,
               asset_root: Path | None = Path(ASSETS)) -> None:
    """Apply team light bars, dark bodies and official stickers to *model*.

    The transform is idempotent and only changes visual materials/stickers; all
    geometry, meshes, collisions, sensors and inertials are preserved.
    """
    team_name = _team(team)
    material_values = TEAM_MATERIALS[team_name]
    kind = str(role or 'infantry').strip().lower()
    family = 'rm21'

    links = list(model.findall('link'))
    for link in links:
        link_name = link.get('name', '')
        visuals = list(link.findall('visual'))
        armor_size = _link_armor_size(link_name, visuals)
        is_armor_link = 'armor' in link_name.lower()
        for visual in visuals:
            name = visual.get('name', '').lower()
            is_light = ('light_bar' in name) or name.startswith('light_') or \
                ('lightbar' in name)
            is_sticker = 'sticker' in name or \
                visual.find('.//albedo_map') is not None
            if is_light:
                _set_material(visual, material_values)
                continue
            if is_sticker:
                sticker = resolve_sticker(family, armor_size, kind, number,
                                          asset_root=asset_root)
                _set_sticker_uri(visual, sticker)
                continue
            if is_armor_link and name in ('visual', 'target_visual', ''):
                _set_material(visual, DARK_ARMOR_MATERIAL)
        if is_armor_link and any(
                'light_bar' in visual.get('name', '').lower()
                for visual in visuals):
            _ensure_light_bar_augment(link, material_values)

    # Some simplified robot models place armor visuals directly on the chassis
    # link with names such as armor_light_bar or sticker_visual.  The loop
    # above already covers those; handle model-level visuals too.
    for visual in model.findall('visual'):
        name = visual.get('name', '').lower()
        if 'light_bar' in name or name.startswith('light_'):
            _set_material(visual, material_values)
        elif visual.find('.//albedo_map') is not None:
            size = _link_armor_size(model.get('name', ''), [visual])
            _set_sticker_uri(visual, resolve_sticker(
                family, size, kind, number, asset_root=asset_root))


def apply_calibration_plate(model: ET.Element, team: str = 'blue') -> None:
    """Attach the legacy solid-color calibration plate exactly once."""
    remove_calibration_plate(model)
    chassis = model.find("link[@name='chassis']")
    if chassis is None:
        raise ValueError('model has no chassis link for calibration plate')
    plate = ET.SubElement(chassis, 'visual', name='autoaim_calibration_armor')
    ET.SubElement(plate, 'pose').text = '0.30 0 0.25 0 0 0'
    box = ET.SubElement(ET.SubElement(plate, 'geometry'), 'box')
    ET.SubElement(box, 'size').text = '0.015 0.135 0.055'
    material = ET.SubElement(plate, 'material')
    if _team(team) == 'red':
        color = '1 0 0 1'
    else:
        color = '0 0 1 1'
    for key in ('ambient', 'diffuse', 'emissive', 'specular'):
        ET.SubElement(material, key).text = color


def remove_calibration_plate(model: ET.Element) -> None:
    """Remove any legacy floating calibration plate visuals."""
    for parent in model.iter():
        for child in list(parent):
            if child.tag == 'visual' and \
                    child.get('name') == 'autoaim_calibration_armor':
                parent.remove(child)


def validate_sticker_references(model: ET.Element,
                                asset_root: Path | None = Path(ASSETS)) -> None:
    """Fail if any albedo_map references a missing local asset."""
    root = Path(asset_root) if asset_root is not None else Path(ASSETS)
    for albedo in model.iter('albedo_map'):
        text = albedo.text or ''
        if not text.startswith('model://'):
            continue
        path = root / 'models' / text.removeprefix('model://')
        if not path.is_file():
            raise FileNotFoundError(f'dangling texture URI {text} ({path})')


if __name__ == '__main__':
    print('Armor material helpers ready:',
          ', '.join(sorted(TEAM_MATERIALS)), 'teams,',
          len(OFFICIAL_TEXTURES), 'official stickers')
