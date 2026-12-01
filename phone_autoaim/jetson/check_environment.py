#!/usr/bin/env python3
"""Read-only platform/SDK checks. Never opens a camera."""
import argparse
import importlib
import json
import platform
from pathlib import Path


def platform_errors(machine=None, release=None):
    machine = machine or platform.machine()
    if release is None:
        release = dict(line.split('=', 1) for line in Path('/etc/os-release').read_text().splitlines() if '=' in line)
        release = {k: v.strip('"') for k, v in release.items()}
    errors = []
    if machine != 'aarch64':
        errors.append('需要 Jetson ARM64 / aarch64；当前为 ' + machine)
    if release.get('ID') != 'ubuntu' or release.get('VERSION_ID') != '22.04':
        errors.append('需要 Ubuntu 22.04')
    return errors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sdk', action='store_true', help='also import the configured vendor gxipy API')
    args = parser.parse_args()
    errors = platform_errors()
    if not Path('/opt/ros/humble/setup.bash').is_file():
        errors.append('缺少 ROS 2 Humble：见 README.md')
    if args.sdk:
        try:
            module = importlib.import_module('gxipy')
            # Some vendor versions catch CDLL failures and still allow import.
            from gxipy import gxwrapper
            if not getattr(gxwrapper, 'dll', None):
                raise RuntimeError('gxwrapper did not load the native library')
            sdk = module.__file__
        except Exception as exc:
            errors.append('Galaxy SDK 加载失败：' + str(exc))
            sdk = None
    else:
        sdk = 'not checked (use --sdk after sourcing scripts/daheng_env.sh)'
    print(json.dumps(dict(machine=platform.machine(), errors=errors, sdk=sdk,
                         camera_opened=False, native_build_verified=False), ensure_ascii=False, indent=2))
    return 2 if errors else 0


if __name__ == '__main__':
    raise SystemExit(main())
