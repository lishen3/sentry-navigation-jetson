#!/usr/bin/env python3
"""Configure a separately installed official ARM64 Galaxy SDK; never distribute it."""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import re
import shlex
import shutil
import struct

ROOT = Path(__file__).resolve().parents[1]


def require_aarch64(path):
    path = Path(path).resolve(strict=True)
    with path.open('rb') as stream:
        header = stream.read(20)
    if len(header) < 20 or header[:4] != b'\x7fELF' or header[4:6] != bytes([2, 1]) or struct.unpack('<H', header[18:20])[0] != 183:
        raise ValueError(f'需要 ARM64 ELF64 动态库，拒绝 x86/ARM32/无效文件：{path}')
    return path


def choose(paths, description):
    paths = sorted({p.resolve() for p in paths if p.is_file()})
    if len(paths) != 1:
        raise ValueError(f'{description} 必须唯一，请显式传路径。找到：{[str(p) for p in paths]}')
    return paths[0]


def patch_loader(source, variable):
    # Only replace the known POSIX CDLL call. Windows WinDLL branches stay intact.
    pattern = r"(?<![\w.])CDLL\((['\"])([^'\"]*lib(?:gxiapi|dximageproc)\.so)\1\)|(?<![\w.])CDLL\(filepath\)"
    patched, count = re.subn(pattern, lambda m: 'CDLL(os.environ.get(' + repr(variable) + ', ' + (repr(m.group(2)) if m.group(2) else 'filepath') + '))', source)
    if not count:
        # Permit a previously configured binding with the same environment interface.
        if variable not in source:
            raise ValueError('不认识此 gxipy 动态库加载写法，请使用官方 SDK 随附 API，或按厂商说明安装到系统路径')
    ast.parse(patched)
    if not re.search(r'^import os\b', patched, re.M):
        raise ValueError('gxipy loader 缺少 import os；此 API 版本需人工核对')
    return patched


def configure(sdk_root, python_api=None, library=None, dx_library=None, output=None):
    sdk_root = Path(sdk_root).expanduser().resolve(strict=True)
    destination = Path(output) if output else ROOT / '.deps/galaxy'
    if library:
        native = require_aarch64(library)
    else:
        candidates = list(sdk_root.rglob('libgxiapi.so'))
        candidates += [Path('/usr/lib/libgxiapi.so'), Path('/usr/lib/aarch64-linux-gnu/libgxiapi.so')]
        valid = []
        for path in candidates:
            try:
                valid.append(require_aarch64(path))
            except (ValueError, FileNotFoundError):
                pass
        native = choose(valid, 'ARM64 libgxiapi.so (--library)')
    if dx_library:
        dx = require_aarch64(dx_library)
    else:
        dx_candidate = native.parent / 'libdximageproc.so'
        dx = require_aarch64(dx_candidate) if dx_candidate.exists() else native
    if python_api:
        binding = Path(python_api).expanduser().resolve(strict=True)
        if binding.name != 'gxipy':
            binding = binding / 'gxipy'
    else:
        binding = choose(list(sdk_root.rglob('gxipy/__init__.py')), 'gxipy API (--python-api)').parent
    if not (binding / '__init__.py').is_file():
        raise ValueError('python-api 应为 gxipy 目录或包含它的目录')
    # Validate all required files before replacing our generated copy.
    patched = {}
    hashes = {}
    for filename, variable in [('gxwrapper.py', 'DAHENG_GXIAPI_LIBRARY'), ('dxwrapper.py', 'DAHENG_DX_LIBRARY')]:
        source = (binding / filename).read_text()
        patched[filename] = patch_loader(source, variable)
        hashes[filename] = dict(original_sha256=hashlib.sha256((binding / filename).read_bytes()).hexdigest(),
                                configured_sha256=hashlib.sha256(patched[filename].encode()).hexdigest())
    target = destination / 'python/gxipy'
    if target.resolve() == binding.resolve():
        raise ValueError('不能覆盖厂商原始 API，请选择独立 output 目录')
    target.parent.mkdir(parents=True, exist_ok=True)
    if target.exists():
        shutil.rmtree(target)
    shutil.copytree(binding, target, ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
    for filename, source in patched.items():
        (target / filename).write_text(source)
    env = dict(DAHENG_GXIAPI_LIBRARY=str(native), DAHENG_DX_LIBRARY=str(dx),
               DAHENG_GXIPY_PATH=str(target.parent.resolve()), DAHENG_GALAXY_LIB_DIR=str(native.parent))
    lines = ['# Generated locally; absolute paths belong to this Jetson.']
    lines.extend('export ' + k + '=' + shlex.quote(v) for k, v in env.items())
    lines += ['export PYTHONPATH="$DAHENG_GXIPY_PATH:${PYTHONPATH:-}"',
              'export LD_LIBRARY_PATH="$DAHENG_GALAXY_LIB_DIR:${LD_LIBRARY_PATH:-}"',
              'export GENICAM_GENTL64_PATH="$DAHENG_GALAXY_LIB_DIR:${GENICAM_GENTL64_PATH:-}"']
    (destination / 'env.sh').write_text('\n'.join(lines) + '\n')
    (destination / 'prepared.json').write_text(json.dumps(dict(sdk_root=str(sdk_root), libraries=env, bindings=hashes,
        library_sha256=hashlib.sha256(native.read_bytes()).hexdigest(), sdk_import_verified=False, camera_verified=False), indent=2) + '\n')
    return destination


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sdk-root', type=Path, required=True)
    parser.add_argument('--python-api', type=Path)
    parser.add_argument('--library', type=Path)
    parser.add_argument('--dx-library', type=Path)
    args = parser.parse_args()
    try:
        destination = configure(args.sdk_root, args.python_api, args.library, args.dx_library)
    except (ValueError, OSError, SyntaxError) as exc:
        parser.exit(2, str(exc) + '\n')
    print('已生成：' + str(destination / 'env.sh'))
    print('仅核对 ARM64 架构与 API 加载配置；还需要 --sdk 检查及真实相机 --probe。')


if __name__ == '__main__':
    main()
