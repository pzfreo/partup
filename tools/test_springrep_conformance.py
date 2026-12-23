"""Exercise the score gate without building a kernel."""
import copy
import unittest
from contextlib import redirect_stdout
from io import StringIO

from springrep_conformance import KERNEL, SUITE, score


class ScoreTests(unittest.TestCase):
    def setUp(self):
        self.names = ["000.step", "001.step"]
        self.data = dict(suite=SUITE, contract=SUITE, tolerance=1e-7, time_limit_ms=120000,
                         kernel=dict(name="springrep", version=KERNEL, tolerance=1e-7),
                         cases=[dict(id=name, file=name, test="step/read-nist", outcome="pass",
                                     checks=[dict(clause=k, ok=True) for k in ("Q1", "Q2")])
                                for name in self.names])

    def test_exact_coverage(self):
        with redirect_stdout(StringIO()):
            self.assertTrue(score(self.data, self.names))
        with self.assertRaises(ValueError):
            score(self.data, None)
        with self.assertRaises(ValueError):
            score(self.data, self.names + ["002.step"])
        self.data["cases"][1] = copy.deepcopy(self.data["cases"][0])
        with self.assertRaises(ValueError):
            score(self.data, self.names)

    def test_wrong_tolerance(self):
        self.data["tolerance"] = 0.01
        with self.assertRaises(ValueError):
            score(self.data, self.names)

    def test_false_pass(self):
        self.data["cases"][0]["checks"][1]["ok"] = False
        with self.assertRaises(ValueError):
            score(self.data, self.names)

    def test_runner_exit_success_is_insufficient(self):
        for status in ("refused", "timeout", "unsupported", "fail", "crash"):
            self.data["cases"][0]["outcome"] = status
            with redirect_stdout(StringIO()):
                self.assertFalse(score(self.data, self.names))


if __name__ == "__main__":
    unittest.main()
