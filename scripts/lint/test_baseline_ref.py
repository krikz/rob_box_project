"""Опора гардов CI без develop (#6672): с develop — origin/develop, без него — origin/main с предупреждением.

20.12 GitHub удалил develop после релизного PR, и «ADR-namespace collision guard» упал на «couldn't find remote ref
develop» (прогон 50682469268). Удалённый репозиторий здесь — временный bare-репозиторий, клон — как у runner'а: без
подтянутых веток, только remote origin.
"""

import contextlib
import io
import subprocess
import tempfile
import unittest
from pathlib import Path

from scripts.lint import baseline_ref, script_test_wiring

REPO = Path(__file__).resolve().parents[2]
WORKFLOW = REPO / ".github" / "workflows" / "G-Lint Code.yml"


def git(cwd: Path, *args: str) -> str:
    done = subprocess.run(["git", "-C", str(cwd), *args], check=True, capture_output=True, text=True)
    return done.stdout.strip()


class BaselineRefTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        root = Path(self.tmp.name)
        seed = root / "seed"
        seed.mkdir()
        git(seed, "init", "-q")
        git(seed, "config", "user.email", "ci@example.invalid")
        git(seed, "config", "user.name", "ci")
        (seed / "README.md").write_text("опора\n", encoding="utf-8")
        git(seed, "add", "README.md")
        git(seed, "commit", "-q", "-m", "init")
        git(seed, "branch", "-M", "main")
        git(seed, "branch", "develop")
        self.origin = root / "origin.git"
        subprocess.run(["git", "clone", "-q", "--bare", str(seed), str(self.origin)], check=True)
        # Как у runner'а: репозиторий с remote origin и без подтянутых веток.
        self.clone = root / "clone"
        self.clone.mkdir()
        git(self.clone, "init", "-q")
        git(self.clone, "remote", "add", "origin", str(self.origin))
        self.warnings = []

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def resolve(self) -> str:
        return baseline_ref.resolve(cwd=self.clone, warn=self.warnings.append)

    def test_develop_on_origin_is_the_baseline(self) -> None:
        self.assertEqual(self.resolve(), "origin/develop")
        self.assertEqual(self.warnings, [])
        self.assertEqual(git(self.clone, "rev-parse", "origin/develop"), git(self.origin, "rev-parse", "develop"))

    def test_without_develop_main_is_the_baseline_with_a_warning(self) -> None:
        git(self.origin, "branch", "-D", "develop")
        self.assertEqual(self.resolve(), "origin/main")
        self.assertEqual(len(self.warnings), 1)
        self.assertTrue(self.warnings[0].startswith("::warning"), self.warnings[0])
        self.assertIn("develop", self.warnings[0])
        self.assertEqual(git(self.clone, "rev-parse", "origin/main"), git(self.origin, "rev-parse", "main"))

    def test_neither_develop_nor_main_is_an_error(self) -> None:
        git(self.origin, "branch", "-D", "develop")
        git(self.origin, "branch", "-m", "main", "trunk")
        with self.assertRaises(baseline_ref.BaselineError):
            self.resolve()

    def test_unreachable_origin_is_an_error_not_a_fallback(self) -> None:
        git(self.clone, "remote", "set-url", "origin", str(Path(self.tmp.name) / "no-such.git"))
        with self.assertRaises(baseline_ref.BaselineError):
            self.resolve()
        self.assertEqual(self.warnings, [], "сбой сети — не повод сверяться с main")

    def test_wiring_guard_falls_back_to_main_too(self) -> None:
        git(self.origin, "branch", "-D", "develop")
        stderr = io.StringIO()
        with contextlib.redirect_stderr(stderr):
            ref = script_test_wiring.ensure_ref("origin/develop", cwd=self.clone)
        self.assertEqual(ref, "origin/main")
        self.assertIn("::warning", stderr.getvalue())

    def test_a_single_branch_clone_still_gets_the_ref(self) -> None:
        """Клон одной ветки: refspec у remote только на неё, обычный «git fetch origin develop» ref не создаёт."""
        git(self.clone, "config", "remote.origin.fetch", "+refs/heads/feature:refs/remotes/origin/feature")
        self.assertEqual(self.resolve(), "origin/develop")
        git(self.clone, "rev-parse", "--verify", "origin/develop")

    def test_wiring_guard_keeps_an_existing_ref(self) -> None:
        git(self.clone, "fetch", "-q", "--no-tags", "origin", "develop")
        self.assertEqual(script_test_wiring.ensure_ref("origin/develop", cwd=self.clone), "origin/develop")


class WorkflowWiringTest(unittest.TestCase):
    def test_adr_step_takes_the_baseline_and_runs_these_tests(self) -> None:
        text = WORKFLOW.read_text(encoding="utf-8")
        self.assertIn('BASE="$(python scripts/lint/baseline_ref.py)"', text)
        self.assertIn('validate_adr_namespace.sh --ref "$BASE"', text)
        self.assertIn("python -m unittest scripts.lint.test_baseline_ref", text)
        self.assertNotIn("git fetch --no-tags origin develop", text, "прямой fetch develop падает без ветки (#6672)")


if __name__ == "__main__":
    unittest.main()
