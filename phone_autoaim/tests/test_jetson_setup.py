"""Deployment boundaries, independent of the native ARM SDK/hardware."""
import importlib.util
from pathlib import Path
import struct
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]

def module(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / 'jetson' / (name + '.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod

sdk = module('configure_galaxy')
env = module('check_environment')

class Setup(unittest.TestCase):
    def elf(self, path, machine=183):
        header = bytearray(64)
        header[:6] = b'\x7fELF\x02\x01'
        struct.pack_into('<H', header, 18, machine)
        path.write_bytes(header)
        return path

    def test_reject_wrong_arch_and_invalid_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'library.so'
            for machine in [62, 40]:
                with self.assertRaises(ValueError):
                    sdk.require_aarch64(self.elf(path, machine))
            path.write_text('not a library')
            with self.assertRaises(ValueError):
                sdk.require_aarch64(path)
            self.assertEqual(sdk.require_aarch64(self.elf(path)), path)

    def test_configure_isolated_binding_and_quoted_paths(self):
        with tempfile.TemporaryDirectory(prefix='Galaxy test ') as tmp:
            root = Path(tmp)
            binding = root / 'api/gxipy'
            binding.mkdir(parents=True)
            (binding / '__init__.py').write_text('')
            gx = "import os\ndll = CDLL('/usr/lib/libgxiapi.so')\n"
            dx = "import os\nfilepath = '/usr/lib/libdximageproc.so'\ndll = CDLL(filepath)\n"
            (binding / 'gxwrapper.py').write_text(gx)
            (binding / 'dxwrapper.py').write_text(dx)
            native = self.elf(root / 'libgxiapi.so')
            destination = sdk.configure(root, library=native, output=root / 'generated')
            self.assertEqual((binding / 'gxwrapper.py').read_text(), gx)
            self.assertIn('DAHENG_GXIAPI_LIBRARY', (destination / 'python/gxipy/gxwrapper.py').read_text())
            self.assertIn('DAHENG_DX_LIBRARY', (destination / 'python/gxipy/dxwrapper.py').read_text())
            self.assertIn("'" + str(native) + "'", (destination / 'env.sh').read_text())
            self.assertIn('"camera_verified": false', (destination / 'prepared.json').read_text())
            self.elf(root / 'libdximageproc.so', 62)
            with self.assertRaises(ValueError):
                sdk.configure(root, python_api=binding, library=native, output=root / 'generated')

    def test_unknown_loader_rejected(self):
        with self.assertRaises(ValueError):
            sdk.patch_loader('import os\ndll = mysterious_loader()\n', 'DAHENG_GXIAPI_LIBRARY')

    def test_platform_gate(self):
        ubuntu = dict(ID='ubuntu', VERSION_ID='22.04')
        self.assertEqual(env.platform_errors('aarch64', ubuntu), [])
        self.assertTrue(env.platform_errors('x86_64', ubuntu))
        self.assertTrue(env.platform_errors('aarch64', dict(ID='ubuntu', VERSION_ID='20.04')))

if __name__ == '__main__':
    unittest.main()
