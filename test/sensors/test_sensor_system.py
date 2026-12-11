import collections
import ctypes
import os
import random
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SHIM = Path(__file__).resolve().parent / "sensor_shim.cpp"

lib = None
build_dir = None

Frame = collections.namedtuple("Frame", "count mask active position lost")


def find_compiler():
    exe = shutil.which("g++")
    if exe:
        return exe
    fallback = "C:/msys64/mingw64/bin/g++.exe"
    if os.path.exists(fallback):
        return fallback
    return None


def setUpModule():
    global lib, build_dir
    gxx = find_compiler()
    if gxx is None:
        raise unittest.SkipTest("g++ not found")

    build_dir = tempfile.mkdtemp()
    windows = os.name == "nt"
    out = Path(build_dir) / ("sensors.dll" if windows else "libsensors.so")
    cmd = [gxx, "-std=c++17", "-O2", "-shared", "-Wall", "-Wextra", "-Werror",
           "-I", str(ROOT), str(SHIM), str(ROOT / "src" / "SensorSystem.cpp"),
           "-o", str(out)]
    if windows:
        cmd[1:1] = ["-static", "-static-libgcc", "-static-libstdc++"]
    else:
        cmd[1:1] = ["-fPIC"]
    # g++ needs its own folder in PATH to find its dlls
    env = dict(os.environ)
    env["PATH"] = str(Path(gxx).parent) + os.pathsep + env.get("PATH", "")
    res = subprocess.run(cmd, capture_output=True, text=True, env=env)
    if res.returncode != 0:
        shutil.rmtree(build_dir, ignore_errors=True)
        raise RuntimeError("build failed:\n" + res.stdout + res.stderr)

    lib = ctypes.CDLL(str(out))
    vp, i = ctypes.c_void_p, ctypes.c_int
    u8p = ctypes.POINTER(ctypes.c_uint8)
    i16p = ctypes.POINTER(ctypes.c_int16)
    sigs = {
        "ss_create": (vp, [i]),
        "ss_destroy": (None, [vp]),
        "ss_set_raw": (None, [vp, i, i]),
        "ss_set_count": (None, [vp, i]),
        "ss_update": (None, [vp]),
        "ss_frame": (None, [vp, u8p, u8p, u8p, i16p, u8p]),
        "ss_normalized": (i, [vp, i]),
        "ss_begin_cal": (None, [vp]),
        "ss_sample_cal": (None, [vp]),
        "ss_end_cal": (i, [vp]),
        "ss_is_calibrated": (i, [vp]),
        "ss_set_threshold": (None, [vp, i]),
        "ss_get_threshold": (i, [vp]),
    }
    for name, (res_type, arg_types) in sigs.items():
        fn = getattr(lib, name)
        fn.restype = res_type
        fn.argtypes = arg_types


def tearDownModule():
    global lib
    if lib is not None and os.name == "nt":
        ctypes.windll.kernel32.FreeLibrary.argtypes = [ctypes.c_void_p]
        ctypes.windll.kernel32.FreeLibrary(ctypes.c_void_p(lib._handle))
    lib = None
    if build_dir:
        shutil.rmtree(build_dir, ignore_errors=True)


class Sensors:
    def __init__(self, count=5):
        self.h = lib.ss_create(count)

    def close(self):
        if self.h:
            lib.ss_destroy(self.h)
            self.h = None

    def set(self, index, value):
        lib.ss_set_raw(self.h, index, value)

    def set_all(self, values):
        for i, v in enumerate(values):
            self.set(i, v)

    def set_count(self, n):
        lib.ss_set_count(self.h, n)

    def tick(self, n=1):
        for _ in range(n):
            lib.ss_update(self.h)

    def frame(self):
        c = ctypes.c_uint8()
        m = ctypes.c_uint8()
        a = ctypes.c_uint8()
        p = ctypes.c_int16()
        lost = ctypes.c_uint8()
        lib.ss_frame(self.h, ctypes.byref(c), ctypes.byref(m), ctypes.byref(a),
                     ctypes.byref(p), ctypes.byref(lost))
        return Frame(c.value, m.value, a.value, p.value, bool(lost.value))

    def norm(self, index):
        return lib.ss_normalized(self.h, index)

    def calibrate(self, steps):
        lib.ss_begin_cal(self.h)
        for values in steps:
            self.set_all(values)
            lib.ss_sample_cal(self.h)
        return bool(lib.ss_end_cal(self.h))

    def calibrated(self):
        return bool(lib.ss_is_calibrated(self.h))

    def set_threshold(self, t):
        lib.ss_set_threshold(self.h, t)

    def threshold(self):
        return lib.ss_get_threshold(self.h)


class SensorSystemTest(unittest.TestCase):
    def make(self, count=5):
        s = Sensors(count)
        self.addCleanup(s.close)
        return s

    def only(self, s, indexes, value=4095):
        s.set_all([value if i in indexes else 0 for i in range(8)])

    def test_initial_frame(self):
        s = self.make()
        f = s.frame()
        self.assertEqual(f.count, 0)
        self.assertEqual(f.mask, 0)
        self.assertEqual(f.active, 0)
        self.assertEqual(f.position, 0)
        self.assertTrue(f.lost)

    def test_normalization_uncalibrated(self):
        s = self.make()
        raws = [0, 4095, 2048, 1, 1000]
        s.set_all(raws)
        s.tick()
        for i, raw in enumerate(raws):
            self.assertEqual(s.norm(i), raw * 1000 // 4095)
        self.assertEqual(s.norm(0), 0)
        self.assertEqual(s.norm(1), 1000)
        self.assertEqual(s.norm(2), 500)

    def test_normalized_index_out_of_range(self):
        s = self.make()
        s.set_all([4095] * 5)
        s.tick()
        self.assertEqual(s.norm(5), 0)
        self.assertEqual(s.norm(7), 0)
        self.assertEqual(s.norm(200), 0)

    def test_debounce_needs_two_frames(self):
        s = self.make()
        s.set(2, 4095)
        s.tick()
        self.assertEqual(s.frame().mask, 0)
        self.assertTrue(s.frame().lost)
        s.tick()
        f = s.frame()
        self.assertEqual(f.mask, 0b00100)
        self.assertEqual(f.active, 1)
        self.assertFalse(f.lost)
        self.assertEqual(f.position, 0)

    def test_debounce_off_needs_two_frames(self):
        s = self.make()
        s.set(2, 4095)
        s.tick(2)
        s.set(2, 0)
        s.tick()
        self.assertEqual(s.frame().mask, 0b00100)
        s.tick()
        self.assertEqual(s.frame().mask, 0)

    def test_positions_five_sensors(self):
        cases = [
            ({0}, -1000),
            ({4}, 1000),
            ({1, 2}, -250),
            ({2, 3}, 250),
            ({0, 1, 2, 3, 4}, 0),
        ]
        for active, expected in cases:
            with self.subTest(active=sorted(active)):
                s = self.make()
                self.only(s, active)
                s.tick(2)
                f = s.frame()
                self.assertEqual(f.position, expected)
                self.assertEqual(f.active, len(active))
                self.assertEqual(f.mask, sum(1 << i for i in active))

    def test_position_weighted_by_normalized(self):
        s = self.make()
        s.set_all([0, 4095, 2048 + 600, 0, 0])
        s.tick(2)
        n1, n2 = s.norm(1), s.norm(2)
        expected = -(500 * n1 // (n1 + n2))
        self.assertEqual(s.frame().position, expected)

    def test_single_frame_spike_ignored(self):
        s = self.make()
        s.set(2, 4095)
        s.tick(2)
        for i in (0, 1, 3, 4):
            s.set(i, 4095)
            s.tick()
            self.assertEqual(s.frame().mask, 0b00100)
            s.set(i, 0)
            s.tick()
            self.assertEqual(s.frame().mask, 0b00100)
        s.set(2, 0)
        s.tick()
        self.assertEqual(s.frame().mask, 0b00100)
        s.set(2, 4095)
        s.tick(3)
        self.assertEqual(s.frame().mask, 0b00100)

    def test_random_glitches_keep_mask(self):
        rng = random.Random(42)
        s = self.make()
        s.set(2, 4095)
        s.tick(3)
        glitched = [False] * 5
        for n in range(500):
            now = [False] * 5
            for i in range(5):
                if not glitched[i] and rng.random() < 0.2:
                    now[i] = True
            for i in range(5):
                base = 4095 if i == 2 else 0
                s.set(i, (4095 - base) if now[i] else base)
            s.tick()
            self.assertEqual(s.frame().mask, 0b00100, "tick %d" % n)
            self.assertEqual(s.frame().position, 0)
            glitched = now

    def test_line_lost_keeps_position(self):
        s = self.make()
        s.set(4, 4095)
        s.tick(2)
        self.assertEqual(s.frame().position, 1000)
        s.set(4, 0)
        s.tick(2)
        f = s.frame()
        self.assertTrue(f.lost)
        self.assertEqual(f.active, 0)
        self.assertEqual(f.mask, 0)
        self.assertEqual(f.position, 1000)
        s.tick(5)
        self.assertEqual(s.frame().position, 1000)

    def test_calibration_analog_range(self):
        s = self.make()
        sweep = [[v] * 5 for v in range(300, 3001, 100)]
        sweep.append([3000] * 5)
        self.assertTrue(s.calibrate(sweep))
        self.assertTrue(s.calibrated())
        expected = {1650: 500, 300: 0, 3000: 1000, 100: 0, 4000: 1000}
        for raw, norm in expected.items():
            s.set_all([raw] * 5)
            s.tick()
            for i in range(5):
                self.assertEqual(s.norm(i), norm, "raw %d" % raw)

    def test_calibration_fails_when_sensor_flat(self):
        s = self.make()
        sweep = []
        for v in range(300, 3001, 100):
            sweep.append([v, v, 1500, v, v])
        self.assertFalse(s.calibrate(sweep))
        self.assertFalse(s.calibrated())
        s.set_all([2048] * 5)
        s.tick()
        for i in range(5):
            self.assertEqual(s.norm(i), 500)
        s.set_all([300] * 5)
        s.tick()
        self.assertEqual(s.norm(0), 300 * 1000 // 4095)

    def test_calibration_span_limit(self):
        s = self.make()
        self.assertFalse(s.calibrate([[1000] * 5, [1408] * 5]))
        self.assertTrue(s.calibrate([[1000] * 5, [1409] * 5]))
        self.assertTrue(s.calibrated())

    def test_failed_calibration_keeps_old_range(self):
        s = self.make()
        self.assertTrue(s.calibrate([[300] * 5, [3000] * 5]))
        self.assertFalse(s.calibrate([[1000] * 5, [1100] * 5]))
        self.assertFalse(s.calibrated())
        s.set_all([1650] * 5)
        s.tick()
        self.assertEqual(s.norm(0), 500)

    def test_hysteresis_default_threshold(self):
        s = self.make()
        self.assertEqual(s.threshold(), 500)

        def raw(norm):
            return norm * 4095 // 1000 + 1

        s.set(2, raw(520))
        s.tick(5)
        self.assertEqual(s.frame().mask, 0)
        s.set(2, raw(560))
        s.tick(2)
        self.assertEqual(s.frame().mask, 0b00100)
        s.set(2, raw(470))
        s.tick(5)
        self.assertEqual(s.frame().mask, 0b00100)
        s.set(2, raw(440))
        s.tick(2)
        self.assertEqual(s.frame().mask, 0)

    def test_low_threshold_turns_off(self):
        s = self.make()
        s.set_threshold(40)
        self.assertEqual(s.threshold(), 40)
        s.set(2, 4095)
        s.tick(2)
        self.assertEqual(s.frame().mask, 0b00100)
        s.set(2, 0)
        s.tick(2)
        self.assertEqual(s.frame().mask, 0)
        s.set(2, 4095)
        s.tick(2)
        self.assertEqual(s.frame().mask, 0b00100)

    def test_threshold_1000(self):
        s = self.make()
        s.set_threshold(1000)
        s.set(1, 4095)
        s.tick(2)
        self.assertEqual(s.frame().mask, 0b00010)
        s.set(1, 4000)
        s.tick(2)
        self.assertEqual(s.frame().mask, 0)

    def test_threshold_clamped(self):
        s = self.make()
        s.set_threshold(5000)
        self.assertEqual(s.threshold(), 1000)
        s.set_threshold(0)
        self.assertEqual(s.threshold(), 0)

    def test_analog_sweep_position_monotonic(self):
        spacing_profile = 1.0

        def raws(p):
            out = []
            for i in range(5):
                d = abs(p - i)
                level = max(0.0, 1.0 - d / spacing_profile)
                out.append(int(200 + (4095 - 200) * level))
            return out

        s = self.make()
        steps = [-1.0 + 6.0 * k / 120 for k in range(121)]
        self.assertTrue(s.calibrate([raws(p) for p in steps]))

        positions = []
        for k in range(41):
            p = -1.0 + 6.0 * k / 40
            s.set_all(raws(p))
            s.tick(2)
            f = s.frame()
            if not f.lost:
                positions.append(f.position)
        self.assertGreater(len(positions), 30)
        self.assertLess(positions[0], -600)
        self.assertGreater(positions[-1], 600)
        for a, b in zip(positions, positions[1:]):
            self.assertLessEqual(a, b)

    def test_digital_sensors_after_calibration(self):
        plain = self.make()
        cal = self.make()
        sweep = [[0] * 5, [4095] * 5, [0] * 5]
        self.assertTrue(cal.calibrate(sweep))
        for raw in (0, 4095):
            for s in (plain, cal):
                s.set_all([raw] * 5)
                s.tick()
            for i in range(5):
                self.assertEqual(plain.norm(i), cal.norm(i))
                self.assertEqual(cal.norm(i), 1000 if raw else 0)
        patterns = [[0, 4095, 0, 0, 0], [0, 0, 4095, 4095, 0], [4095, 4095, 4095, 4095, 4095]]
        for pat in patterns:
            a = self.make()
            b = self.make()
            b.calibrate(sweep)
            a.set_all(pat)
            b.set_all(pat)
            a.tick(2)
            b.tick(2)
            self.assertEqual(a.frame(), b.frame())

    def test_sensor_count_three(self):
        for idx, expected in ((0, -1000), (1, 0), (2, 1000)):
            with self.subTest(sensor=idx):
                s = self.make(5)
                s.set_count(3)
                s.set(idx, 4095)
                s.tick(2)
                f = s.frame()
                self.assertEqual(f.count, 3)
                self.assertEqual(f.mask, 1 << idx)
                self.assertEqual(f.position, expected)

    def test_sensor_beyond_count_ignored(self):
        s = self.make(3)
        s.set(4, 4095)
        s.tick(3)
        f = s.frame()
        self.assertEqual(f.mask, 0)
        self.assertTrue(f.lost)
        self.assertEqual(s.norm(4), 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
