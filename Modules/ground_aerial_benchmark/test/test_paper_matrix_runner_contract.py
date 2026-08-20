import pathlib
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]


class PaperMatrixRunnerContractTest(unittest.TestCase):
    def test_runs_exact_paper_order_once_through_single_runner(self):
        text = (PACKAGE / "scripts" / "run_m31_matrix.py").read_text()
        self.assertIn("paper_strategy_trial_order", text)
        self.assertIn("paper_benchmark_matrix.yaml", text)
        self.assertIn("run_m3_single.bash", text)
        self.assertIn('"--matrix"', text)
        self.assertIn("summarize_paper_benchmark", text)
        self.assertIn("build_paper_matrix_manifest", text)
        self.assertIn("len(order) != 36", text)
        self.assertIn("INTER_TRIAL_SETTLE_SECONDS", text)
        self.assertIn("time.sleep(INTER_TRIAL_SETTLE_SECONDS)", text)
        self.assertNotIn("--limit", text)
        self.assertNotIn("retry", text.lower())
        self.assertNotIn("skip", text.lower())

    def test_fails_closed_on_dirty_or_non_authoritative_sources(self):
        text = (PACKAGE / "scripts" / "run_m31_matrix.py").read_text()
        self.assertIn("source repositories must be clean", text)
        self.assertIn("Ground authority commit mismatch", text)
        self.assertIn("72bea5be3a5d7944ee7413ca2bdcdab51baf6400", text)


if __name__ == "__main__":
    unittest.main()
