"""Synthetic BP1 frames, 100 ms between samples unless a fault is injected."""
import unittest

from monitor import Trial


class MonitorTest(unittest.TestCase):
    def replay(self, states):
        trial = Trial()
        for seq, state in enumerate(["000", *states]):
            result = trial.receive(f"BP1,abcdef01,{seq},{seq * 100}," + ",".join(state), seq * 100)
            if result:
                return result
        return None

    def test_normal_and_delayed_run(self):
        for delay in (0, 15, 30):
            states = ["010", "110", "000"] + ["000"] * delay + ["001"] * 4
            self.assertEqual(self.replay(states), "BENCH_OK")
        self.assertEqual(self.replay(["100", "111", "011", "001", "001"]), "BENCH_OK")

    def test_unconfirmed_and_abnormal_contacts(self):
        scenarios = {
            "UNEXPECTED_RUN": ["001"],
            "NOT_READY": None,
            "REPEATED_PRESS": ["110", "000", "110"],
            "RUN_LOST": ["110", "001", "000"],
            "RUN_WITHOUT_CLICK": ["010"] + ["001"] * 4,
            "DISJOINT_CONTACTS": ["100", "000", "010"] + ["001"] * 4,
            "CLICK_ONLY": ["100"] + ["000"] * 40,
            "NO_RUN": ["110"] + ["000"] * 40,
            "HELD": ["110"] * 41,
            "INVALID_CONTACT": ["200"],
        }
        for expected, states in scenarios.items():
            with self.subTest(expected=expected):
                if states is None:
                    result = Trial().receive("BP1,abcdef01,0,0,1,0,0", 0)
                else:
                    result = self.replay(states)
                self.assertEqual(result, expected)

    def test_transport(self):
        for expected, line, now in [
            ("RESET", "BP1,bbbbbbbb,1,100,0,0,0", 100),
            ("STALE", "BP1,aaaaaaaa,1,100,0,0,0", 400),
            ("DEVICE_GAP", "BP1,aaaaaaaa,1,900,0,0,0", 100),
            ("SEQUENCE_GAP", "BP1,aaaaaaaa,2,100,0,0,0", 100),
            ("BAD_FRAME", "BP1,aaaaaaaa,1,100,0,0", 100),
        ]:
            trial = Trial()
            trial.receive("BP1,aaaaaaaa,0,0,0,0,0", 0)
            self.assertIsNone(trial.receive("BP1,aaaaaaaa,0,0,1,1,1", 50))
            self.assertEqual(trial.receive(line, now), expected)


if __name__ == "__main__":
    unittest.main()
