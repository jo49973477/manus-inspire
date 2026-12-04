"""Fetch the pinned Bench2Dex right hand and only the meshes it references."""
import hashlib
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.parse import quote
from urllib.request import urlopen
from xml.etree import ElementTree

REV = 'bf65215f844d1fca30750e4cc70d7266650abf0a'
REL = Path('ur5+RH5DG2/urdf/Right_Hand.urdf')
ROOT = Path(__file__).resolve().parents[2] / '.runtime/URDF-Zoo'
BASE = f'https://huggingface.co/datasets/Bench2Dex/Assets/resolve/{REV}/URDF-Zoo/'


def fetch(path):
    if not path.is_file() or not path.stat().st_size:
        path.parent.mkdir(exist_ok=True, parents=True)
        with urlopen(BASE + quote(str(path.relative_to(ROOT))), timeout=60) as r:
            data = r.read()
        if not data:
            raise ValueError(f'empty download: {path.name}')
        tmp = path.with_suffix('.part')
        tmp.write_bytes(data)
        tmp.replace(path)
    return path


if __name__ == '__main__':
    urdf = fetch(ROOT/REL)
    data = urdf.read_bytes()
    digest = hashlib.sha1(f'blob {len(data)}\0'.encode()+data).hexdigest()
    if digest != 'a69e0c70ad897cc87a7981b04dec5e0ddde32541':
        raise ValueError(f'wrong right-hand URDF: {digest}')
    paths = {(urdf.parent/m.get('filename')).resolve() for m in ElementTree.fromstring(data).iter('mesh')}
    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(fetch, sorted(paths)))
    print(f'Right_Hand.urdf + {len(paths)} referenced meshes, asset revision {REV}')
