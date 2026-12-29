"""Replay the recorded pair through both native workers and the framed protocol."""
import io
from pathlib import Path
import os
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'pi'))
import rig
import transport


class Pipe:
    """Two ordinary pipes stand in for the full-duplex connection in tests."""
    def __init__(self, reader, writer):
        self.reader = reader
        self.writer = os.fdopen(writer, 'wb', buffering=0)

    def sendall(self, data):
        view = memoryview(data)
        while view:
            view = view[self.writer.write(view):]

    def makefile(self, mode):
        return os.fdopen(os.dup(self.reader), mode)

    def settimeout(self, timeout):
        pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.writer.close()
        os.close(self.reader)


class Pair(unittest.TestCase):
    def setUp(self):
        self.boards = {}
        self.jobs = []
        self.errors = []
        self.offsets = {}
        self.connect_timeouts = []
        self.addCleanup(self.finish)
        for port, role, cam in [(5601, 'top', 1), (5602, 'bottom', 2)]:
            image = ROOT / f'experiments/disparity_B/cam{cam}.png'
            args = SimpleNamespace(role=role, width=640, height=480, replay=image,
                                   top='top', top_port=5601,
                                   disparities=48, block=9, min_area=500, max_depth=3.5, split=False,
                                   calibration=ROOT / 'experiments/results_B/calibration.yml')
            camera = rig.Camera((1280, 960), image)
            self.boards[port] = [args, camera, None]
        mock = patch('socket.create_connection', self.connect)
        mock.start()
        self.addCleanup(mock.stop)

    def connect(self, address, timeout):
        # Same byte stream and partial-read behaviour without a network listener.
        cr, sw = os.pipe()
        sr, cw = os.pipe()
        client, server = Pipe(cr, cw), Pipe(sr, sw)
        self.connect_timeouts.append(timeout)

        def run():
            threading.current_thread().boot_offset = self.offsets.get(address[1], 0)
            with server:
                try:
                    rig.handle(server, *self.boards[address[1]])
                except (BrokenPipeError, ConnectionResetError):
                    pass  # A rejected stereo pair closes the upstream socket.
                except Exception as exc:
                    self.errors.append(exc)
        job = threading.Thread(target=run)
        self.jobs.append(job)
        job.start()
        return client

    def finish(self):
        for job in self.jobs:
            job.join(5)
            self.assertFalse(job.is_alive())
        for _, _, worker in self.boards.values():
            if worker:
                worker.close()
        self.assertEqual(self.errors, [])

    def workers(self, full=False, **options):
        for job in self.jobs:
            job.join(10)  # A board may still restart its program after an error.
        for board in self.boards.values():
            a = board[0]
            vars(a).update(options)
            if board[2]:
                board[2].close()
            if full:
                a.width, a.disparities, a.block, a.min_area = 1280, 96, 15, 1000
            board[2] = rig.Worker(a)

    def test_replay(self):
        self.workers()
        for _ in range(2):
            m, color, depth = transport.capture('bottom', lead_ms=100)
            self.assertTrue(m['replay'])
            self.assertEqual((m['width'], m['height']), (640, 480))
            self.assertEqual(len(color), 640*480*3)
            self.assertEqual(m['skew_ns'], 0)
            self.assertAlmostEqual(m['intrinsics'][0], 185.961, places=3)
            z = np.frombuffer(depth, '<f4').reshape(480, 640)
            self.assertTrue(np.isnan(z[0, 0]))
            self.assertTrue(np.all(z[np.isfinite(z)] > 0))
            distances = [box[-1] for box in m['objects']]
            np.testing.assert_allclose(distances, [.5, .75, 1, 1.5, 2, 3], atol=.03)
            for x, y, w, h, dist in m['objects']:
                self.assertAlmostEqual(float(z[y+h//2, x+w//2]), dist, delta=.12)

    def test_full_resolution(self):
        self.workers(full=True)
        m, rgb, raw = transport.capture('bottom', lead_ms=100)
        z = np.frombuffer(raw, '<f4').reshape(960, 1280)
        baseline = np.load(ROOT / 'experiments/depth_B/bm.npy')
        self.assertEqual(len(m['objects']), 6)
        self.assertEqual(len(rgb), 1280*960*3)
        for x in [197, 374, 551, 729, 906, 1083]:
            patch = np.s_[450:510, x-30:x+30]
            self.assertAlmostEqual(float(np.nanmedian(z[patch])),
                                   float(np.nanmedian(baseline[patch])), delta=.02)

    def test_stage_times(self):
        self.workers()
        m, _, _ = transport.capture('bottom', lead_ms=100)
        stages = m['stages_ms']
        self.assertEqual(list(stages), ['upper', 'rectify', 'match', 'depth', 'detect'])
        self.assertTrue(all(v >= 0 for v in stages.values()))
        self.assertGreater(stages['match'], 0)
        self.assertLess(stages['match'] + stages['depth'] + stages['detect'], m['compute_ms'])

    def test_lower_image_is_prepared_while_waiting(self):
        self.workers()
        worker, camera = self.boards[5602][2], self.boards[5601][1]
        started = threading.Event()
        begin, grab = worker.begin, camera.grab

        def begin_lower(raw):
            begin(raw)
            started.set()

        def grab_upper(target):
            # The upper board answers only after the lower one has begun.
            if not started.wait(5):
                raise ValueError('The lower board waited for the upper image')
            return grab(target)
        with patch.object(worker, 'begin', begin_lower), patch.object(camera, 'grab', grab_upper):
            m, _, _ = transport.capture('bottom', lead_ms=100)
        self.assertEqual(len(m['objects']), 6)

    def test_frame_after_a_failed_upper_board(self):
        self.workers()
        expected = transport.capture('bottom', lead_ms=100)
        camera = self.boards[5601][1]
        with patch.object(camera, 'grab', side_effect=ValueError('Camera timeout')):
            with self.assertRaisesRegex(ValueError, 'Camera timeout'):
                transport.capture('bottom', lead_ms=100)
        result = transport.capture('bottom', lead_ms=100)
        self.assertEqual(result[0]['objects'], expected[0]['objects'])
        self.assertEqual(result[1:], expected[1:])

    def test_slow_boards_are_not_given_up(self):
        # A real frame took 13.4 s. A missing board should still be noticed quickly.
        self.workers()
        with patch.object(Pipe, 'settimeout') as wait:
            transport.capture('bottom', lead_ms=100)
        self.assertLessEqual(max(self.connect_timeouts), 10)
        self.assertGreaterEqual(min(call.args[0] for call in wait.call_args_list), 60)
        self.assertGreaterEqual(wait.call_count, 4)  # both ends of both connections

    def test_stopped_program_names_the_board_and_recovers(self):
        for split in (False, True):
            for port, name in ((5601, 'upper'), (5602, 'lower')):
                with self.subTest(split=split, board=name):
                    self.workers(split=split)
                    worker = self.boards[port][2]
                    worker.proc.kill()
                    worker.proc.wait()
                    with self.assertRaisesRegex(ValueError, f'stopped on the {name} board'):
                        transport.capture('bottom', lead_ms=100)
                    self.assertEqual(len(self.next_frame()[0]['objects']), 6)

    def next_frame(self):
        # The boards restart their programs after answering. Wait like the accept loop does.
        for job in self.jobs:
            job.join(10)
        return transport.capture('bottom', lead_ms=100)

    def test_split_matching_gives_the_same_result(self):
        for disparities, block in ((48, 9), (112, 9), (48, 21), (48, 5)):
            with self.subTest(disparities=disparities, block=block):
                results = []
                for split in (False, True):
                    self.workers(split=split, disparities=disparities, block=block)
                    results.append([transport.capture('bottom', lead_ms=100) for _ in range(2)])
                for one, both in zip(*results):
                    self.assertEqual(one[0]['objects'], both[0]['objects'])
                    self.assertEqual(one[1:], both[1:])

    def test_split_settings_must_agree(self):
        for change in (dict(split=False), dict(disparities=64), dict(block=11)):
            with self.subTest(change):
                self.workers(split=True)
                args = self.boards[5601][0]
                old = vars(args).copy()
                vars(args).update(change)
                self.boards[5601][2].close()
                self.boards[5601][2] = rig.Worker(args)
                vars(args).update(old)
                with self.assertRaisesRegex(ValueError, 'Camera settings differ: split'):
                    transport.capture('bottom', lead_ms=100)

    def test_upper_board_fails_while_matching(self):
        self.workers(split=True)
        with patch.object(self.boards[5601][2], 'match', side_effect=ValueError('broken')):
            with self.assertRaisesRegex(ValueError, 'upper board stopped answering'):
                transport.capture('bottom', lead_ms=100)
        self.assertEqual(len(self.next_frame()[0]['objects']), 6)

    def test_old_worker_build(self):
        self.workers()
        with patch('rig.header', return_value=[]):
            with self.assertRaisesRegex(ValueError, 'setup.sh'):
                self.boards[5602][2].run(self.boards[5602][1].raw, bytes(640*480))

    def test_collection(self):
        for a, _, _ in self.boards.values():
            a.width, a.height = 1280, 960
        _, top, bottom = transport.capture('bottom', mode='pair', lead_ms=100)
        self.assertEqual(top, self.boards[5601][1].raw)
        self.assertEqual(bottom, self.boards[5602][1].raw)

    def test_collection_reports_skew(self):
        for a, _, _ in self.boards.values():
            a.width, a.height = 1280, 960
        cam = self.boards[5601][1]
        cam.grab = lambda t: (t + 46740000, cam.raw)
        meta, top, bottom = transport.capture('bottom', mode='pair', lead_ms=100)
        self.assertEqual(meta['skew_ns'], 46740000)
        self.assertEqual(top, cam.raw)
        self.assertEqual(bottom, self.boards[5602][1].raw)

    def test_depth_reports_skew(self):
        self.workers()
        cam = self.boards[5602][1]
        cam.grab = lambda t: (t + 125000000, cam.raw)
        meta, _, depth = transport.capture('bottom', lead_ms=100)
        self.assertEqual(meta['skew_ns'], 125000000)
        self.assertEqual(len(depth), 640*480*4)

    def test_different_clocks(self):
        self.workers()
        # Pretend the two boards booted hours apart. Check UTC on the way back.
        self.offsets = {5601: 7200 * 10**9, 5602: 180 * 10**9}
        real = time.clock_gettime_ns

        def clock(which):
            return real(which) + getattr(threading.current_thread(), 'boot_offset', 0)

        with patch('time.clock_gettime_ns', side_effect=clock):
            before = time.time_ns()
            meta, _, _ = transport.capture('bottom', lead_ms=100)
            after = time.time_ns()
        self.assertLessEqual(before, meta['stamp_ns'])
        self.assertLessEqual(meta['stamp_ns'], after)
        self.assertEqual(meta['skew_ns'], 0)
        self.assertGreaterEqual(meta['top_rtt_ns'], 0)

    def test_clock_probes(self):
        # The middle exchange has 2 ms of network delay and 1 ms of peer work.
        times = [0, 8000, 10000, 13000, 20000, 26000]
        replies = [(54000, 54000), (61000, 62000), (71000, 71000)]
        data = b''.join(transport.line(dict(probe=i, received_ns=r*1000, sent_ns=s*1000))
                        for i, (r, s) in enumerate(replies))
        with patch('transport.clock_ns', side_effect=[t*1000 for t in times]):
            delay, offset = transport.measure_clock(Mock(), io.BytesIO(data))
        self.assertEqual((delay, offset), (2000000, 50000000))

    def test_exposure_selection(self):
        target = 5000000
        camera = rig.Camera.__new__(rig.Camera)
        camera.cam = Mock()
        early, ready = Mock(), Mock()
        early.get_metadata.return_value = {'FrameWallClock': 1699999999999999999}
        ready.get_metadata.return_value = {'SensorTimestamp': 5000100}
        ready.make_array.return_value = np.array([1, 2, 3], dtype=np.uint8)
        camera.cam.capture_request.side_effect = [early, ready]
        with patch('time.time_ns', return_value=1700000000000000000), patch('time.clock_gettime_ns', return_value=target):
            stamp, data = camera.grab(target)
        self.assertEqual(stamp, target + 100)
        self.assertEqual(data, bytes([1, 2, 3]))
        early.make_array.assert_not_called()
        early.release.assert_called_once()
        ready.release.assert_called_once()

    def test_calibration_mismatch(self):
        self.workers()
        self.boards[5601][2].calib = 'different'
        with self.assertRaisesRegex(ValueError, 'calibration'):
            transport.capture('bottom', lead_ms=100)

    def test_bad_frame(self):
        with self.assertRaisesRegex(ValueError, 'Truncated'):
            transport.read_bytes(io.BytesIO(b'abc'), 4)
        with self.assertRaisesRegex(ValueError, 'Wrong frame'):
            transport.response(io.BytesIO(b'{"kind":"rgbd","target_ns":1}\n'),
                               {'target_ns': 2}, 'rgbd')
        with self.assertRaisesRegex(ValueError, 'late'):
            rig.serve_one(*self.boards[5601], {'mode': 'pair', 'target_ns': rig.clock_ns()-1})


if __name__ == '__main__':
    unittest.main()
