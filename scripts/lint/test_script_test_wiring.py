"""Self-test сторожа script_test_wiring (issue #5176): что считается запуском теста, а что — только упоминанием."""

import unittest

from scripts.lint import script_test_wiring as guard

PY = "scripts/ci/tests/test_new.py"
SH = "scripts/ci/tests/test_new.sh"


class StepTest(unittest.TestCase):
    def test_commands_that_run_the_test(self) -> None:
        for test, script in (
            (PY, f"python -m pytest {PY} -v"),
            (PY, f"python -m pytest \\\n  scripts/ci/tests/test_other.py \\\n  {PY} \\\n  -v"),
            (PY, "python -m unittest scripts.ci.tests.test_new -v"),
            (PY, "python -m pytest scripts/ci/tests/ -v"),
            (PY, "( cd . && timeout 60 python3 -m pytest scripts )"),
            (PY, f"python -m pytest scripts/ci/tests --ignore={PY}\npython {PY}"),
            (SH, f"bash {SH}"),
            (SH, f"if ! bash ./{SH}; then rc=1; fi"),
            (SH, f'GUARDS="\n{SH}\n"\nfor guard in $GUARDS; do bash "$guard"; done'),
        ):
            with self.subTest(script):
                self.assertTrue(guard.read_step(script).runs(test))

    def test_mentions_that_run_nothing(self) -> None:
        for test, script in (
            (PY, "python -m pytest scripts/ci/tests/test_other.py"),
            (PY, f"# python -m pytest {PY}"),
            (PY, f"make lint  # {PY} идёт руками"),
            (PY, "ls scripts/ci/tests"),
            (PY, 'python -m pytest test/unit || { echo "scripts tests FAILED"; exit 1; }'),
            (PY, f'EXCLUDE=(\n  # нужна плата\n  --ignore={PY}\n)\npython -m pytest scripts "${{EXCLUDE[@]}}"'),
            (PY, "python -m pytest scripts --ignore scripts/ci"),
            (PY, f"python -m pytest scripts --ignore {PY}"),
            (SH, "python -m pytest scripts/ci/tests"),
            (SH, f"shellcheck {SH}"),
            (SH, f'echo "::error::{SH}"\nprintf "%s" {SH}'),
        ):
            with self.subTest(script):
                self.assertFalse(guard.read_step(script).runs(test))

    def test_only_run_keys_are_commands(self) -> None:
        workflow = {
            "on": {"pull_request": {"paths": [PY]}},
            "jobs": {"lint": {"steps": [{"name": PY, "run": "make lint"}, {"uses": "actions/checkout@v7"}]}},
        }
        action = {"runs": {"steps": [{"run": "make test"}]}}
        self.assertEqual(list(guard.run_scripts([workflow, action])), ["make lint", "make test"])


class ProblemsTest(unittest.TestCase):
    STEPS = (guard.read_step(f"bash {SH}"),)

    def test_a_test_nobody_runs_is_a_problem(self) -> None:
        self.assertEqual(guard.problems([PY, SH], self.STEPS, {}), [f"{PY}: CI его не запускает"])

    def test_a_reason_in_the_allowlist_is_enough(self) -> None:
        self.assertEqual(guard.problems([PY, SH], self.STEPS, {PY: "нужна плата"}), [])

    def test_bad_allowlist_entries_are_problems(self) -> None:
        for test, reason, problem in (
            (PY, "  ", "нет причины"),
            ("scripts/ci/tests/test_gone.py", "нужна плата", "такого теста нет"),
            (SH, "нужна плата", "CI его запускает"),
        ):
            with self.subTest(problem):
                found = guard.problems([PY, SH], self.STEPS, {PY: "нужна плата", test: reason})
                self.assertEqual(len(found), 1, found)
                self.assertIn(test, found[0])
                self.assertIn(problem, found[0])

    def test_files_the_guard_judges(self) -> None:
        for path, judged in (
            (PY, True),
            (SH, True),
            ("tests/unit/dialog/test_new.py", True),
            ("src/rob_box_voice/test/unit/test_new.py", False),
            ("tools/dev/move_test.py", False),
            ("tests/unit/scripts/fixtures/test_log.txt", False),
        ):
            with self.subTest(path):
                self.assertEqual(bool(guard.TEST_FILE.fullmatch(path)), judged)


if __name__ == "__main__":
    unittest.main()
