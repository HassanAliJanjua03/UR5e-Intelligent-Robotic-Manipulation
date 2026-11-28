"""Fetch only the official UR5e folder, retaining its original license."""
import argparse
import json
from pathlib import Path
import shutil
import tempfile
from urllib.request import Request, urlopen
from urllib.parse import quote

ROOT = Path(__file__).resolve().parent
DEST = ROOT / 'models' / 'ur5e'
REPO = 'google-deepmind/mujoco_menagerie'
FOLDER = 'universal_robots_ur5e'
API = 'https://api.github.com/repos/' + REPO


def fetch(url):
    with urlopen(Request(url, headers={'User-Agent': 'UR5e-MuJoCo-Learning-Lab'}), timeout=90) as r:
        return r.read()


def get_json(url):
    return json.loads(fetch(url))


def download_folder(remote, local, sha):
    local.mkdir(parents=True, exist_ok=True)
    for item in get_json(f'{API}/contents/{quote(remote)}?ref={sha}'):
        if item['type'] == 'dir':
            download_folder(item['path'], local / item['name'], sha)
        elif item['type'] == 'file':
            url = f'https://raw.githubusercontent.com/{REPO}/{sha}/{quote(item["path"])}'
            print('Downloading', item['path'], flush=True)
            (local / item['name']).write_bytes(fetch(url))
        else:
            raise RuntimeError(f'Unexpected upstream entry: {item["path"]}')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--ref', default='main', help='Upstream Git ref or commit SHA')
    args = p.parse_args()
    if DEST.exists():
        raise SystemExit(f'{DEST} already exists. Move it aside before fetching a new version.')
    sha = get_json(f'{API}/commits/{quote(args.ref, safe="")}')['sha']
    DEST.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=DEST.parent) as tmp:
        staging = Path(tmp) / 'ur5e'
        download_folder(FOLDER, staging, sha)
        for name in ('ur5e.xml', 'scene.xml', 'LICENSE'):
            if not (staging / name).is_file():
                raise RuntimeError(f'Upstream file missing: {name}')
        shutil.copy2(ROOT / 'lab_scene.xml', staging / 'lab_scene.xml')
        (staging / 'UPSTREAM.json').write_text(json.dumps({'repository': f'https://github.com/{REPO}', 'folder': FOLDER, 'commit': sha}, indent=2)+'\n')
        staging.rename(DEST)
    print(f'Installed official UR5e model at {DEST}\nUpstream commit: {sha}')

if __name__ == '__main__':
    main()
