"""Тесты батча PDMX ``pdmx_batch.py`` (ADR-0154 PR-6) на синтетическом CSV и синтетических партитурах.

``python -m pytest scripts/music/test_pdmx_batch.py -v`` — нужны ``music21`` (иначе пропуск) и
пакет ``rob_box_music`` из пина или чекаута ядра на ``PYTHONPATH`` (``scripts/music/core_music.py``, #4932).
"""

from __future__ import annotations

import csv
import json
import sqlite3
import sys
from contextlib import closing
from pathlib import Path

import pytest

pytest.importorskip("music21")
sys.path.insert(0, str(Path(__file__).resolve().parent))

import pdmx_batch as pb  # noqa: E402
from test_score_import import c_major_44, too_short  # noqa: E402

COLUMNS = ["mxl", "title", "song_name", "composer_name", "artist_name", "license", "license_conflict", "rating",
           "n_ratings", "n_views", "complexity", "genres", "subset:no_license_conflict", "subset:deduplicated"]


def _row(stem, title, composer="Некто", lic="cc-zero", conflict="False", rating="4.5", n="10", views="100",
         nlc="True", dedup="True"):
    return {"mxl": f"./mxl/0/0/{stem}.mxl", "title": title, "song_name": title, "composer_name": composer,
            "artist_name": "", "license": lic, "license_conflict": conflict, "rating": rating, "n_ratings": n,
            "n_views": views, "complexity": "1", "genres": "classical", "subset:no_license_conflict": nlc,
            "subset:deduplicated": dedup}


def _write_csv(path, rows):
    with open(path, "w", encoding="utf-8", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=COLUMNS)
        w.writeheader()
        w.writerows(rows)


def test_select_filters_license_stop_list_and_orders_by_bayes_rating(tmp_path):
    _write_csv(tmp_path / "p.csv", [
        _row("a", "Один голос оценки", rating="5.0", n="1"),   # 5.0×1 не обгоняет 4.6×50
        _row("b", "Проверенная", rating="4.6", n="50"),
        _row("c", "Конфликт", conflict="True", nlc="False"),
        _row("d", "Без лицензии", lic=""),
        _row("e", "Тема Hans Zimmer", composer="Hans Zimmer"),  # стоп-лист живых правообладателей
        _row("f", "Копия", dedup="False"),
    ])
    rows, stats = pb.select_rows(str(tmp_path / "p.csv"))
    assert [r["stem"] for r in rows] == ["b", "a", "f"]
    assert [r["tier"] for r in rows] == [1, 1, 2]
    assert stats["drop_license_conflict"] == 1 and stats["drop_license_unusable"] == 1 and stats["drop_stop_list"] == 1


def test_select_tier2_drops_copies_of_works_already_in_tier1(tmp_path):
    _write_csv(tmp_path / "p.csv", [_row("a", "Ода"), _row("b", "Ода", dedup="False"),
                                    _row("c", "Другая", dedup="False"), _row("d", "Другая", dedup="False", rating="3.0")])
    rows, _ = pb.select_rows(str(tmp_path / "p.csv"))
    assert [r["stem"] for r in rows] == ["a", "c"]  # b — копия a; из двух «Другая» лучшая по рангу
    rows_all, _ = pb.select_rows(str(tmp_path / "p.csv"), tier2_dedup=False)
    assert len(rows_all) == 4


def _selection(tmp_path, stems):
    sel = tmp_path / "sel.jsonl"
    rows = [{"stem": s, "mxl": f"mxl/0/0/{s}.mxl", "license": "cc-zero", "license_conflict": False, "rating": 4.0,
             "n_ratings": 5, "n_views": 10, "complexity": 1, "genres": "", "title": s, "composer": "Некто"}
            for s in stems]
    sel.write_text("".join(json.dumps(r, ensure_ascii=False) + "\n" for r in rows), encoding="utf-8")
    return sel


def _files(tmp_path):
    d = tmp_path / "mxl" / "0" / "0"
    d.mkdir(parents=True)
    (d / "good.mxl").write_bytes(c_major_44(tmp_path).read_bytes())
    (d / "short.mxl").write_bytes(too_short(tmp_path).read_bytes())
    (d / "bad.mxl").write_text("не музыка", encoding="utf-8")


def test_run_writes_manifest_json_and_index_and_resumes(tmp_path):
    _files(tmp_path)
    sel = _selection(tmp_path, ["good", "short", "bad", "gone"])
    args = ["run", "--sel", str(sel), "--root", str(tmp_path), "--lib", str(tmp_path / "lib"),
            "--manifest", str(tmp_path / "m.jsonl"), "--jobs", "1"]
    assert pb.main(args) == 0
    manifest = {m["stem"]: m for m in pb.read_jsonl(tmp_path / "m.jsonl")}
    assert manifest["good"]["status"] == "ok" and manifest["good"]["material_id"] == "pdmx:good"
    assert [manifest[s]["code"] for s in ("short", "bad", "gone")] == ["too_short", "parse_error", "missing_file"]
    assert (tmp_path / "lib" / "pdmx_good.json").is_file()
    assert pb.main(args) == 0  # повтор ничего не делает: всё в манифесте
    assert len(list(pb.read_jsonl(tmp_path / "m.jsonl"))) == 4
    assert pb.main(["index", "--manifest", str(tmp_path / "m.jsonl"), "--lib", str(tmp_path / "lib")]) == 0
    row = sqlite3.connect(tmp_path / "lib" / pb.INDEX_FILE).execute(
        "SELECT material_id, license, rating FROM score_index").fetchall()
    assert row == [("pdmx:good", "cc-zero", 4.0)]


def test_index_reads_the_words_from_the_notes_when_the_manifest_does_not_know_them(tmp_path):
    """Снимок пака 2026.12.26.1 написан до столбца ``words`` (#5542): язык слов под нотами берётся из JSON."""
    from dataclasses import replace

    from rob_box_music.material import SungPart, from_json, to_json

    _files(tmp_path)
    lib, manifest = tmp_path / "lib", tmp_path / "m.jsonl"
    assert pb.main(["run", "--sel", str(_selection(tmp_path, ["good"])), "--root", str(tmp_path), "--lib", str(lib),
                    "--manifest", str(manifest), "--jobs", "1"]) == 0
    (line,) = pb.read_jsonl(manifest)
    assert line["index"].pop("words") == ""  # новый манифест его знает: слов в этой партитуре нет
    manifest.write_text(json.dumps(line) + "\n", encoding="utf-8")
    score = lib / "pdmx_good.json"
    material = from_json(score.read_text(encoding="utf-8"))
    verse = tuple((note, word, True) for note, word in enumerate("all is calm all is bright".split()))
    line_with_words = SungPart("part:0", "Soprano", material.melody, verses=(verse,))
    for sung, words in ((), ""), ((line_with_words,), "en"):
        score.write_text(to_json(replace(material, sung=sung)), encoding="utf-8")
        assert pb.main(["index", "--manifest", str(manifest), "--lib", str(lib)]) == 0
        with closing(sqlite3.connect(lib / pb.INDEX_FILE)) as index:
            assert index.execute("SELECT words FROM score_index").fetchall() == [(words,)]


def test_torn_last_manifest_line_is_redone_not_fatal(tmp_path):
    (tmp_path / "m.jsonl").write_text('{"stem": "a", "status": "refused", "code": "x", "reason": ""}\n{"stem": "b", "st',
                                      encoding="utf-8")
    assert [m["stem"] for m in pb.read_jsonl(tmp_path / "m.jsonl")] == ["a"]


def test_report_counts_reasons(tmp_path):
    lines = pb.report_lines([
        {"stem": "a", "status": "ok", "seconds": 0.2, "bytes": 1000},
        {"stem": "b", "status": "refused", "seconds": 0.1, "code": "too_short", "reason": "1 т."}])
    text = "\n".join(lines)
    assert "принято 1 (50.0%" in text and "too_short ×1" in text


# ── кракозябры PDMX.csv (rob_box_project#6855) ───────────────────────────────────────────────────────────────

def test_select_keeps_mojibake_out_of_names_but_dedups_versions_as_before(tmp_path):
    """Название строки — без кракозябр (их место займёт название из партитуры), а отбор пака прежний: версии одного
    произведения с одинаковым испорченным названием по-прежнему одна работа."""
    spoiled = "ÐÐµÐÑÐÐº (Shchedryk) / (Carol of the bells)"
    rows = [_row("a", spoiled), _row("b", spoiled, dedup="False"), _row("c", "NA", composer="NA")]
    rows[0]["song_name"] = "Carol of the Bells"
    rows[2]["artist_name"] = "Mykola Leontovych"
    _write_csv(tmp_path / "p.csv", rows)
    selected, _ = pb.select_rows(str(tmp_path / "p.csv"))
    by_stem = {r["stem"]: r for r in selected}
    assert sorted(by_stem) == ["a", "c"]  # b — та же работа, что a, как до #6855
    assert (by_stem["a"]["title"], by_stem["a"]["title_spare"], by_stem["a"]["composer"]) == ("", "Carol of the Bells",
                                                                                              "Некто")
    # «NA» — поля нет: автор из artist_name, как до #6855
    assert (by_stem["c"]["title"], by_stem["c"]["composer"], by_stem["c"]["composer_spare"]) == ("", "Mykola Leontovych",
                                                                                                 "")


def test_run_takes_the_title_from_the_score_when_the_selection_title_is_spoiled(tmp_path):
    from test_score_import import _pdmx_mxl

    d = tmp_path / "mxl" / "0" / "0"
    d.mkdir(parents=True)
    _pdmx_mxl(d, "shchedryk.mxl", [("title", "Щедрик (Shchedryk)")])
    sel = tmp_path / "sel.jsonl"
    sel.write_text(json.dumps({"stem": "shchedryk", "mxl": "mxl/0/0/shchedryk.mxl", "license": "publicdomain",
                               "license_conflict": False, "rating": 4.0, "n_ratings": 5, "n_views": 10, "complexity": 1,
                               "genres": "", "title": "", "composer": "Mykola Leontovych",
                               "title_spare": "Carol of the Bells", "composer_spare": ""}, ensure_ascii=False) + "\n",
                   encoding="utf-8")
    assert pb.main(["run", "--sel", str(sel), "--root", str(tmp_path), "--lib", str(tmp_path / "lib"),
                    "--manifest", str(tmp_path / "m.jsonl"), "--jobs", "1"]) == 0
    (line,) = pb.read_jsonl(tmp_path / "m.jsonl")
    assert line["status"] == "ok", line
    assert (line["index"]["title"], line["index"]["composer"]) == ("Щедрик (Shchedryk)", "Mykola Leontovych")


def test_retitle_fixes_only_unreadable_names_of_a_built_snapshot_and_links_the_rest(tmp_path):
    """Пак 2026.12.20.1 собран до правки: в JSON и манифесте кракозябры. retitle даёт новый снимок, где у такого
    материала заменены только название/автор, остальные JSON — жёсткие ссылки на прежние, прежний снимок цел."""
    from test_score_import import SHCHEDRYK_CSV_TITLE, _mojibake, _pdmx_mxl

    _files(tmp_path)
    _pdmx_mxl(tmp_path / "mxl" / "0" / "0", "spoiled.mxl", [("title", "Щедрик (Shchedryk)")])
    _pdmx_mxl(tmp_path / "mxl" / "0" / "0", "hopeless.mxl", [])
    sel = _selection(tmp_path, ["good", "spoiled", "hopeless"])
    lib = tmp_path / "lib"
    assert pb.main(["run", "--sel", str(sel), "--root", str(tmp_path), "--lib", str(lib),
                    "--manifest", str(tmp_path / "m.jsonl"), "--jobs", "1"]) == 0
    # как в паке до #6855: кракозябры из PDMX.csv в JSON и строке индекса
    spoiled_names = {"title": SHCHEDRYK_CSV_TITLE, "composer": _mojibake("Леонтович")}
    for stem in ("spoiled", "hopeless"):
        path = lib / f"pdmx_{stem}.json"
        path.write_text(pb.patch_material_json(path.read_text(encoding="utf-8"), spoiled_names), encoding="utf-8")
    manifest = [{**m, "index": {**m["index"], **spoiled_names}} if m["stem"] in ("spoiled", "hopeless") else m
                for m in pb.read_jsonl(tmp_path / "m.jsonl")]
    (tmp_path / "m.jsonl").write_text("".join(json.dumps(m, ensure_ascii=False) + "\n" for m in manifest),
                                      encoding="utf-8")
    old_spoiled = (lib / "pdmx_spoiled.json").read_bytes()
    _write_csv(tmp_path / "p.csv", [_row("good", "good"), {**_row("spoiled", SHCHEDRYK_CSV_TITLE),
                                                            "song_name": "Carol of the Bells",
                                                            "composer_name": spoiled_names["composer"],
                                                            "artist_name": "Mykola Leontovych"},
                                    {**_row("hopeless", _mojibake("Щедрик")), "song_name": "NA",
                                     "composer_name": spoiled_names["composer"]}])
    out = tmp_path / "new"
    assert pb.main(["retitle", "--manifest", str(tmp_path / "m.jsonl"), "--lib", str(lib), "--sel", str(sel),
                    "--root", str(tmp_path), "--csv", str(tmp_path / "p.csv"), "--out", str(out)]) == 0

    new = {m["stem"]: m for m in pb.read_jsonl(out / "manifest.jsonl")}
    assert (new["spoiled"]["index"]["title"], new["spoiled"]["index"]["composer"]) == ("Щедрик (Shchedryk)",
                                                                                      "Mykola Leontovych")
    assert new["good"] == {m["stem"]: m for m in manifest}["good"]
    # ни в партитуре, ни в CSV читаемого названия нет: имя файла — не замена, остаются кракозябры (их не читают
    # вслух и ядро 0.7.201, а имя файла 0.7.201 прочло бы); автор-кракозябры → «»
    assert (new["hopeless"]["index"]["title"], new["hopeless"]["index"]["composer"]) == (SHCHEDRYK_CSV_TITLE, "")
    assert (out / "lib" / "pdmx_good.json").samefile(lib / "pdmx_good.json")  # ссылка, не копия
    before, after = (json.loads(p.read_text(encoding="utf-8")) for p in (lib / "pdmx_spoiled.json",
                                                                          out / "lib" / "pdmx_spoiled.json"))
    assert {k: v for k, v in after.items() if k not in ("title", "composer")} == \
        {k: v for k, v in before.items() if k not in ("title", "composer")}
    assert (lib / "pdmx_spoiled.json").read_bytes() == old_spoiled  # прежний снимок не тронут
    assert pb.main(["index", "--manifest", str(out / "manifest.jsonl"), "--lib", str(out / "lib")]) == 0
    titles = dict(sqlite3.connect(out / "lib" / pb.INDEX_FILE).execute("SELECT material_id, title FROM score_index"))
    assert titles == {"pdmx:good": "good", "pdmx:spoiled": "Щедрик (Shchedryk)", "pdmx:hopeless": SHCHEDRYK_CSV_TITLE}
    with pytest.raises(FileExistsError):  # готовый снимок не перезаписывается
        pb.main(["retitle", "--manifest", str(tmp_path / "m.jsonl"), "--lib", str(lib), "--sel", str(sel),
                 "--root", str(tmp_path), "--csv", str(tmp_path / "p.csv"), "--out", str(out)])


def test_overlay_takes_reread_scores_and_links_the_rest(tmp_path):
    """Затакт (#5542) читается не у всех: новый снимок — прежний, где у перечитанных JSON и строка манифеста новые."""
    _files(tmp_path)
    sel = _selection(tmp_path, ["good", "missing"])
    (tmp_path / "mxl" / "0" / "0" / "other.mxl").write_bytes((tmp_path / "mxl" / "0" / "0" / "good.mxl").read_bytes())
    sel.write_text(sel.read_text(encoding="utf-8")
                   + sel.read_text(encoding="utf-8").splitlines()[0].replace("good", "other") + "\n", encoding="utf-8")
    old, new = tmp_path / "old", tmp_path / "new"
    for folder in (old, new):
        assert pb.main(["run", "--sel", str(sel), "--root", str(tmp_path), "--lib", str(folder / "lib"),
                        "--manifest", str(folder / "m.jsonl"), "--jobs", "1"]) == 0
    fresh = [{**row, "bars_total": 99} for row in pb.read_jsonl(new / "m.jsonl") if row["stem"] != "other"]
    (new / "m.jsonl").write_text("".join(json.dumps(row) + "\n" for row in fresh), encoding="utf-8")
    command = ["overlay", "--manifest", str(old / "m.jsonl"), "--lib", str(old / "lib"), "--new-manifest",
               str(new / "m.jsonl"), "--new-lib", str(new / "lib"), "--out", str(tmp_path / "snapshot")]
    assert pb.main(command) == 0

    rows = {row["stem"]: row for row in pb.read_jsonl(tmp_path / "snapshot" / "manifest.jsonl")}
    assert {stem: (row["status"], row.get("bars_total")) for stem, row in rows.items()} == {
        "good": ("ok", 99), "other": ("ok", 8), "missing": ("refused", None)}
    lib = tmp_path / "snapshot" / "lib"
    assert (lib / "pdmx_good.json").samefile(new / "lib" / "pdmx_good.json")
    assert (lib / "pdmx_other.json").samefile(old / "lib" / "pdmx_other.json")
    assert len(list(lib.iterdir())) == 2
    with pytest.raises(FileExistsError):  # готовый снимок не перезаписывается
        pb.main(command)


def test_patch_material_json_refuses_json_it_cannot_write_back_byte_for_byte():
    assert pb.patch_material_json('{"title":"x","melody":[[60,0.0,1.0,3]]}', {"title": "Ода"}) == \
        '{"title":"Ода","melody":[[60,0.0,1.0,3]]}'
    with pytest.raises(ValueError):
        pb.patch_material_json('{"title": "x"}', {"title": "Ода"})
