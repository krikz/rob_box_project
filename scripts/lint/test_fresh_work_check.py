"""Сторож свежей работы: ветка, собранная со старого дерева, не снимает чужой PR молча (#7230 снял #7227)."""

import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from scripts.lint import fresh_work_check as guard

REPO = Path(__file__).resolve().parents[2]
SCRIPT = REPO / "scripts" / "lint" / "fresh_work_check.py"


def text(name: str, count: int) -> str:
    return "".join(f"{name}: строка номер {number}\n" for number in range(count))


class FreshWorkTest(unittest.TestCase):
    """develop: начало, затем чужой PR #7 - новый файл и правка общего. ``merge`` - слияние проверяемого PR."""

    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.repo = Path(self.tmp.name)
        self.git("init", "-q", "-b", "develop")
        self.git("config", "user.email", "ci@example.invalid")
        self.git("config", "user.name", "ci")
        self.commit("init", {"общий.py": text("общий", 30)})
        self.before = self.head()
        self.commit("feat: чужая работа (#7)", {"новый.py": text("новый", 60),
                                                "общий.py": text("общий", 30) + text("правка", 10)})
        self.develop = self.head()

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def git(self, *args: str, **env: str) -> str:
        done = subprocess.run(["git", *args], cwd=self.repo, check=True, capture_output=True, env={**os.environ, **env})
        return done.stdout.decode("utf-8", errors="replace").strip()

    def head(self) -> str:
        return self.git("rev-parse", "HEAD")

    def commit(self, title: str, files: dict, **env: str) -> None:
        for name, body in files.items():
            if body is None:
                (self.repo / name).unlink()
            else:
                (self.repo / name).write_text(body, encoding="utf-8", newline="\n")
        self.git("add", "-A")
        self.git("commit", "-q", "-m", title, **env)

    def lost(self) -> list:
        return [(work.number, work.lines, work.added) for work in guard.lost_work(self.repo, self.develop, "HEAD")]

    def test_a_branch_built_on_an_old_tree_takes_the_work_off(self) -> None:
        self.git("read-tree", "--reset", "-u", self.before)  # дерево прежнее, родитель свежий - как у #7230
        self.commit("feat: хор (#9)", {"хор.py": text("хор", 5)})
        self.assertEqual(self.lost(), [("7", 70, 70)])

    def test_an_edit_next_to_it_is_fine(self) -> None:
        body = text("новый", 60).replace("строка номер 5", "строка с номером 5")
        self.commit("fix: по соседству (#9)", {"новый.py": body, "хор.py": text("хор", 5)})
        self.assertEqual(self.lost(), [])

    def test_a_moved_file_is_not_lost(self) -> None:
        self.commit("refactor: переезд (#9)", {"новый.py": None, "другой.py": text("новый", 60)})
        self.assertEqual(self.lost(), [])

    def test_a_small_commit_taken_whole_is_noticed(self) -> None:
        self.commit("fix: маленькая правка (#8)", {"малый.py": text("малый", 15)})
        self.develop = self.head()
        self.commit("feat: хор (#9)", {"малый.py": None})
        self.assertEqual(self.lost(), [("8", 15, 15)])

    def test_old_work_may_go(self) -> None:
        old = "2026-01-01T00:00:00Z"
        self.commit("feat: старое (#6)", {"старый.py": text("старый", 60)}, GIT_COMMITTER_DATE=old, GIT_AUTHOR_DATE=old)
        self.develop = self.head()
        self.commit("chore: старое больше не нужно (#9)", {"старый.py": None})
        self.assertEqual(self.lost(), [])

    def test_the_pr_may_say_it_aloud(self) -> None:
        """Отказ, пока в тексте PR не сказано прямо; «Refs #7» - не слова о снятии."""
        self.git("read-tree", "--reset", "-u", self.before)
        self.commit("feat: хор (#9)", {"хор.py": text("хор", 5)})
        codes = {}
        for said in ("", "Refs #7", "Снимает #7: решили иначе"):
            env = {**os.environ, "FRESH_WORK_TEXT": said, "PYTHONUTF8": "1"}
            asked = [sys.executable, str(SCRIPT), "--repo", str(self.repo)]
            codes[said] = subprocess.run(asked, capture_output=True, env=env, check=False).returncode
        self.assertEqual(codes, {"": 1, "Refs #7": 1, "Снимает #7: решили иначе": 0})

    def test_what_counts_as_said(self) -> None:
        said = "Откатывает слияние #1. Заменяет целиком #2\nRevert \"feat\" (#3). Снимаем\n#4, после #5"
        self.assertEqual(guard.said_in(said), {"1", "2", "3"})


if __name__ == "__main__":
    unittest.main()
