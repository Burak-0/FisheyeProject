"""Check the systemd unit written by pi/service.sh, without installing anything."""
import getpass
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

SCRIPT = Path(__file__).resolve().parents[1] / 'pi/service.sh'


@unittest.skipUnless(os.name == 'posix', 'needs bash on Linux')
class Service(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        fake = self.folder / 'bin/sudo'
        fake.parent.mkdir()
        # Stand-in for sudo: keep the unit and note the other commands.
        fake.write_text(f'#!/bin/bash\nif [[ $1 == tee ]]; then cat > "{self.folder}/unit"; fi\n'
                        f'echo "$@" >> "{self.folder}/log"\n')
        fake.chmod(0o755)
        self.pi = self.folder / 'fisheye'
        self.pi.mkdir()
        shutil.copy(SCRIPT, self.pi)
        (self.pi / 'calibration.yml').touch()

    def run_script(self, *args):
        env = dict(os.environ, PATH=f'{self.folder}/bin:{os.environ["PATH"]}')
        return subprocess.run(['bash', str(self.pi / 'service.sh'), *args], env=env, cwd=self.folder,
                              capture_output=True, text=True)

    def test_install(self):
        done = self.run_script('bottom', '--bind', '192.168.50.3', '--top', '192.168.50.2',
                               '--calibration', 'calibration.yml', '--disparities', '112')
        self.assertEqual(done.returncode, 0, done.stderr)
        unit = (self.folder / 'unit').read_text().splitlines()
        self.assertIn(f'ExecStart=/usr/bin/python3 {self.pi}/rig.py bottom --bind 192.168.50.3 --top 192.168.50.2 '
                      '--calibration calibration.yml --disparities 112', unit)
        self.assertIn(f'WorkingDirectory={self.pi}', unit)
        self.assertIn('Restart=always', unit)
        self.assertIn(f'User={getpass.getuser()}', unit)
        log = (self.folder / 'log').read_text()
        self.assertIn('systemctl enable fisheye', log)
        self.assertIn('systemctl restart fisheye', log)

    def test_off(self):
        self.assertEqual(self.run_script('off').returncode, 0)
        self.assertIn('systemctl disable --now fisheye', (self.folder / 'log').read_text())
        self.assertFalse((self.folder / 'unit').exists())

    def test_mistakes_change_nothing(self):
        for args in ((), ('middle',), ('top', '--bind', '1.2.3.4', '--calibration', 'missing.yml'),
                     ('top', '--bind', '1.2.3.4', '--calibration', 'my file.yml'),
                     ('top', '--bind', '1.2.3.4', '--collect')):
            with self.subTest(args):
                self.assertNotEqual(self.run_script(*args).returncode, 0)
        self.assertFalse((self.folder / 'log').exists())


if __name__ == '__main__':
    unittest.main()
