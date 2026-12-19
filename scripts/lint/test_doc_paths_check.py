#!/usr/bin/env python3
"""Self-tests для scripts/lint/doc_paths_check.py (ADR-0166).

Run:
    python -m unittest scripts.lint.test_doc_paths_check -v
"""

from __future__ import annotations

import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent))
import doc_paths_check as guard  # noqa: E402


class DocPathsCheckTest(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()
        old = guard.ROOT
        guard.ROOT = self.root
        self.addCleanup(setattr, guard, "ROOT", old)
        (self.root / "scripts").mkdir()
        (self.root / "scripts" / "real.sh").write_text("x", encoding="utf-8")

    def _check(self, text: str) -> list[str]:
        md = self.root / "docs" / "guide.md"
        md.parent.mkdir(exist_ok=True)
        md.write_text(text, encoding="utf-8")
        return [p for _, p in guard.check_file(md)]

    def test_existing_path_is_ok(self) -> None:
        self.assertEqual(self._check("запусти `scripts/real.sh` и `scripts/real.sh:12`"), [])

    def test_missing_path_is_reported(self) -> None:
        self.assertEqual(self._check("запусти `scripts/gone.sh`"), ["scripts/gone.sh"])

    def test_templates_and_actions_are_skipped(self) -> None:
        self.assertEqual(self._check("`scripts/*.sh` `docker/<svc>/x` `docker/build-push-action@v5`"), [])

    def test_runtime_files_are_skipped(self) -> None:
        self.assertEqual(self._check("секреты в `docker/studio/.env.secrets`, карты `docker/main/maps/`"), [])

    def test_line_mark_and_file_mark(self) -> None:
        self.assertEqual(self._check("`scripts/gone.sh` <!-- stale-paths: ignore -->"), [])
        self.assertEqual(self._check("<!-- stale-paths: ignore-file -->\n`scripts/gone.sh`"), [])

    def test_historical_section_is_skipped(self) -> None:
        text = "## Живое\n`scripts/real.sh`\n## Историческое\n`scripts/gone.sh`\n## Дальше\n`scripts/gone2.sh`\n"
        self.assertEqual(self._check(text), ["scripts/gone2.sh"])

    def test_tree_lines_are_skipped(self) -> None:
        self.assertEqual(self._check("```\n├── scripts/gone.sh\n```"), [])

    def test_path_relative_to_doc_dir(self) -> None:
        pkg = self.root / "pkg"
        (pkg / "src" / "scene").mkdir(parents=True)
        md = pkg / "README.md"
        md.write_text("см. `src/scene/`", encoding="utf-8")
        self.assertEqual(guard.check_file(md), [])

    # ── правило 2: относительные ссылки markdown (#5606) ──────────────────────────────────────

    def _doc(self, relative: str, text: str) -> list[str]:
        md = self.root / relative
        md.parent.mkdir(parents=True, exist_ok=True)
        md.write_text(text, encoding="utf-8")
        return [found for _, found in guard.check_file(md)]

    def test_link_is_resolved_from_the_document_directory(self) -> None:
        (self.root / "docs" / "deployment").mkdir(parents=True)
        (self.root / "docs" / "deployment" / "FLOW.md").write_text("x", encoding="utf-8")
        text = "[верно](deployment/FLOW.md) [якорь](deployment/FLOW.md#шаг-2) [не туда](FLOW.md)"
        self.assertEqual(self._doc("docs/guide.md", text), ["ссылка FLOW.md"])
        # Тот же файл из подкаталога: путь от корня документов уже не подходит.
        text = "[верно](../deployment/FLOW.md) [не туда](deployment/FLOW.md)"
        self.assertEqual(self._doc("docs/guides/deep.md", text), ["ссылка deployment/FLOW.md"])

    def test_link_out_of_the_repository_is_broken(self) -> None:
        self.assertEqual(self._doc("docs/guide.md", "[adr](../../adr/0001.md)"), ["ссылка ../../adr/0001.md"])

    def test_link_from_the_repository_root(self) -> None:
        self.assertEqual(
            self._doc("docs/guide.md", "[есть](/scripts/real.sh) [нет](/scripts/none.sh)"), ["ссылка /scripts/none.sh"]
        )

    def test_image_and_titled_link_are_checked(self) -> None:
        text = '![схема](img/none.png) [док](none.md "заголовок") [док](<none3.md>)'
        self.assertEqual(self._doc("docs/guide.md", text), ["ссылка img/none.png", "ссылка none.md", "ссылка none3.md"])

    def test_urls_anchors_code_and_templates_are_not_links_to_files(self) -> None:
        text = (
            "[сайт](https://example.org/a.md) [почта](mailto:a@b.c) [якорь](#раздел) `[код](none.md)` "
            "[шаблон](docs/<имя>.md) [звезда](runbooks/*.md)\n```\n[в блоке кода](none.md)\n```\n"
        )
        self.assertEqual(self._doc("docs/guide.md", text), [])

    def test_link_marks_history_and_archive(self) -> None:
        self.assertEqual(self._doc("docs/guide.md", "[x](none.md) <!-- stale-paths: ignore -->"), [])
        self.assertEqual(self._doc("docs/guide.md", "<!-- stale-paths: ignore-file -->\n[x](none.md)"), [])
        text = "## Живое\n[a](none1.md)\n## Историческое\n[b](none2.md)\n## Дальше\n[c](none3.md)\n"
        self.assertEqual(self._doc("docs/guide.md", text), ["ссылка none1.md", "ссылка none3.md"])
        # Снятый с учёта документ: ссылки не чиним, но пути правила 1 в нём проверяются как прежде.
        self.assertEqual(
            self._doc("docs/development/archive/old.md", "[x](none.md) `scripts/gone.sh`"), ["scripts/gone.sh"]
        )

    def test_link_into_an_empty_submodule_directory_is_ok(self) -> None:
        (self.root / "src" / "ros2leds").mkdir(parents=True)
        text = "[драйвер](../src/ros2leds/led_matrix_driver/README.md) [нет такого](../src/none/README.md)"
        self.assertEqual(self._doc("docs/guide.md", text), ["ссылка ../src/none/README.md"])

    # ── пути, исключённые .gitignore ──────────────────────────────────────────────────────────

    def _repo_with_ignores(self) -> None:
        subprocess.run(["git", "init", "-q", str(self.root)], check=True, capture_output=True)
        (self.root / ".gitignore").write_text("**/.env.local\ndocker/sound/data/\n", encoding="utf-8")

    def test_every_ignored_path_is_recognised_not_only_the_last_one(self) -> None:
        """Windows, 14.12.2026: из двух исключённых путей git узнавал один - последний в списке."""
        self._repo_with_ignores()
        paths = ["docker/build/.env.local", "docker/sound/data/voice/quiet_start.json", "scripts/gone.sh"]
        self.assertEqual(
            guard.gitignored(paths), {"docker/build/.env.local", "docker/sound/data/voice/quiet_start.json"}
        )
        self.assertEqual(guard.gitignored(list(reversed(paths))), guard.gitignored(paths))
        self.assertEqual(guard.gitignored([]), set())

    def test_paths_reach_git_as_bytes_without_line_ending_translation(self) -> None:
        """На Linux перевода строк нет, и прошлый тест не отличил бы текстовый stdin: сторож стоит на самом вызове."""
        self._repo_with_ignores()
        seen: dict = {}
        real_run = subprocess.run

        def spy(*arguments, **options):
            seen.update(options)
            return real_run(*arguments, **options)

        with mock.patch.object(guard.subprocess, "run", spy):
            guard.gitignored(["docker/build/.env.local", "scripts/gone.sh"])

        self.assertIsInstance(seen["input"], bytes)
        self.assertNotIn(b"\r", seen["input"])
        self.assertNotIn(b"\n", seen["input"])
        self.assertFalse(seen.get("text"))

    def test_live_documents_have_no_broken_paths_or_links(self) -> None:
        guard.ROOT = Path(__file__).resolve().parents[2]
        found = [(md, no, path) for md in guard.doc_files() for no, path in guard.check_file(md)]
        links = [
            f"{md.relative_to(guard.ROOT).as_posix()}:{no}: {path}"
            for md, no, path in found
            if path.startswith(guard.LINK_LABEL)
        ]
        self.assertEqual(links, [])


if __name__ == "__main__":
    unittest.main()
