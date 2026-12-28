"""Read original ATOM assets without checkout, download or modification."""
import hashlib
from pathlib import Path
import re
import subprocess

ROOT = Path(__file__).resolve().parents[2]
BASE = '78778117a79541afc780145c9fd0c9cf6bdb373c'
PATHS = ('hardware/end effector', 'ros2_ws/src/atom_gripper_description')


def git(*args):
    return subprocess.check_output(['git', '--no-optional-locks', *args], cwd=ROOT)


def matches(blob, data):
    pointer = re.fullmatch(rb'version https://git-lfs.github.com/spec/v1\noid sha256:([a-f0-9]{64})\nsize (\d+)\n?', blob)
    if pointer:
        return len(data) == int(pointer[2]) and hashlib.sha256(data).hexdigest().encode() == pointer[1]
    return data == blob


def main():
    if Path(git('rev-parse', '--show-toplevel').decode().strip()).resolve() != ROOT:
        raise SystemExit('Unexpected workspace')
    entries = git('ls-tree', '-rz', BASE, '--', *PATHS).rstrip(b'\0').split(b'\0')
    if len(entries) != 31:
        raise SystemExit('Incomplete baseline')
    git('diff', '--cached', '--quiet', '--no-ext-diff', BASE, '--', *PATHS)
    extra = git('ls-files', '--others', '--exclude-standard', '-z', '--', *PATHS)
    if extra:
        raise SystemExit(f'Unexpected files {extra!r}')
    count = 0
    for entry in entries:
        meta, name = entry.split(b'\t', 1)
        mode, kind, oid = meta.split()
        path = ROOT / name.decode()
        if kind != b'blob' or not path.is_file() or path.resolve() != path:
            raise SystemExit(f'Missing or redirected asset {path}')
        blob = git('cat-file', 'blob', oid.decode())
        if bool(path.stat().st_mode & 0o100) != (mode == b'100755') or not matches(blob, path.read_bytes()):
            raise SystemExit(f'Changed or unavailable asset {path}')
        count += blob.startswith(b'version https://git-lfs.github.com/spec/v1\n')
    print(f'{len(entries)} assets match {BASE}, including {count} hydrated LFS objects')


if __name__ == '__main__':
    main()
