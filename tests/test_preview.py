"""Check the laptop preview without SSH, a display or physical cameras."""
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import time
import unittest

from PIL import Image

os.environ['QT_QPA_PLATFORM'] = 'offscreen'
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'pi'))
try:
    from PyQt6.QtCore import Qt
    from PyQt6.QtTest import QTest
    from PyQt6.QtWidgets import QApplication
except ImportError:
    raise unittest.SkipTest('Preview tests require PyQt6')

from client import save_pair
from preview import Preview


class Viewer(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.top = bytes([0, 0, 255])*12
        self.bottom = bytes([255, 0, 0])*12

    def test_independent(self):
        views = ['Disconnected', (time.monotonic(), (4, 3), self.bottom)]
        window = Preview(views)
        window.refresh()
        self.assertEqual(window.images[0].text(), 'Disconnected')
        self.assertEqual(window.images[1].pixmap().toImage().pixelColor(0, 0).name(), '#0000ff')
        window.close()

    def test_save(self):
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            views = [None]
            window = Preview(views, folder, save_pair)
            def show(stamp):
                views[0] = stamp, (4, 3), self.top, self.bottom, dict(skew_ns=46740000, replay=True)
                window.refresh()

            show(time.monotonic()-3)
            QTest.keyClick(window, Qt.Key.Key_Space)
            show(time.monotonic())
            self.assertIn('46.7 ms', window.status.text())
            self.assertEqual(list(folder.iterdir()), [])
            QTest.keyClick(window, Qt.Key.Key_Space)
            QTest.keyClick(window, Qt.Key.Key_Space)
            self.assertEqual(len(list(folder.iterdir())), 2)
            for i, rgb in enumerate([(255, 0, 0), (0, 0, 255)], 1):
                with Image.open(folder/f'cam{i}_00.png') as image:
                    self.assertEqual(image.size, (4, 3))
                    self.assertEqual(image.getpixel((0, 0)), rgb)
            show(time.monotonic())
            QTest.keyClick(window, Qt.Key.Key_Space)
            self.assertTrue((folder/'cam2_01.png').exists())
            window.close()


if __name__ == '__main__':
    unittest.main()
