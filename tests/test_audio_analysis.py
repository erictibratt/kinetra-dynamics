import math
import pathlib
import tempfile
import unittest

from scripts.audio_analysis import dyno_window, engine_orders


class AudioAnalysisTests(unittest.TestCase):
    def test_pure_fourth_order_stays_in_one_bin(self):
        rate = 8192
        turns_per_second = 32
        amplitude = 0.6
        mono = [amplitude * math.sin(math.tau * 4 * turns_per_second * i / rate) for i in range(rate)]
        with tempfile.TemporaryDirectory() as directory:
            trace = pathlib.Path(directory) / "trace.csv"
            with trace.open("w", encoding="utf-8") as output:
                output.write("time_s,crank_deg\n")
                for i in range(0, rate + 1, 4):
                    time = i / rate
                    output.write(f"{time},{(time * turns_per_second * 360) % 720}\n")
            result = engine_orders(trace, mono, rate, 0, 1)
        levels = result["harmonic_order_dbfs"]
        self.assertGreater(result["cycles"], 10)
        self.assertAlmostEqual(levels["4.0"], 20 * math.log10(amplitude), places=6)
        self.assertLess(max(v for k, v in levels.items() if k != "4.0"), -140)

    def test_dyno_window_interpolates_both_boundaries(self):
        with tempfile.TemporaryDirectory() as directory:
            trace = pathlib.Path(directory) / "trace.csv"
            trace.write_text("time_s,rpm,brake_nm\n0,1000,0\n1,2000,20\n3,4000,60\n", encoding="utf-8")
            result = dyno_window(trace, 0.25, 2.25)
            with self.assertRaisesRegex(ValueError, "does not cover"):
                dyno_window(trace, 0.25, 3.25)
        self.assertEqual(result["rpm"], {"mean": 2250, "minimum": 1250, "maximum": 3250})
        self.assertEqual(result["brake_nm"], {"mean": 25, "minimum": 5, "maximum": 45})


if __name__ == "__main__":
    unittest.main()
