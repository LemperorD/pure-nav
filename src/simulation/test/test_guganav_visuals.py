"""Check visual normals, original vertex bytes and collision URI isolation."""
from pathlib import Path
import math
import struct
import sys
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts/simulation'))
from prepareGuganavVisuals import visual_uri, MODELS, CACHE

for source in sorted(MODELS.glob('*/meshes/*.stl')):
    raw=source.read_bytes()
    uri='model://'+source.relative_to(MODELS).as_posix()
    normalized=visual_uri(uri)
    assert normalized.startswith('model://pure_nav_visuals/')
    data=(CACHE/source.relative_to(MODELS)).read_bytes()
    assert len(data)==len(raw) and data[:84]==raw[:84]
    for offset in range(84,len(data),50):
        assert data[offset+12:offset+50]==raw[offset+12:offset+50], source
        original=struct.unpack_from('<3f',raw,offset)
        n=struct.unpack_from('<3f',data,offset)
        length=math.sqrt(sum(v*v for v in n))
        if any(abs(v)>1e-15 for v in original):
            assert abs(length-1)<1e-6,(source,offset,length)
    assert source.read_bytes()==raw,source
world=ET.parse(ROOT/'assets/simulation/fixtures/rmul_2026.sdf').getroot()
assert world.find('.//visual/geometry/mesh/uri').text.startswith('model://pure_nav_visuals/')
for mesh in world.findall('.//collision/geometry/mesh/uri'):
    assert not mesh.text.startswith('model://pure_nav_visuals/'),mesh.text
print('Visual STL normals normalized; all vertices, collision URIs and original assets retained.')
