#!/usr/bin/env python3
"""Насколько разные треки ВНУТРИ стиля (#6884 Б6, ревью аранжировщика #3550): мера «однотипности» до/после правок.

Трек описан признаками записи истории (``rob_box_music.diversity.track_history`` — то же, что робот пишет в
``music_history``): кит, рисунок бочки, прогрессия, шаблон формы, тембр, синты баса/пэда/лида, рисунки баса и пэда,
луп, fx, перкуссия, окно, темп, тоника, мелодия. У сгенерированных ещё звуки бочки/хэтов/клэпа, файл лупа и ритм
лида (в истории их нет). Оси — общие с черновиком Штурмана ``diversity_baseline.py`` (#6884).

Мера признака — вероятность, что у двух случайных треков стиля он разный (индекс Джини–Симпсона без смещения,
пустые значения не считаются), и «эффективное число вариантов» — ``1 / (1 − разность)``: столько равновероятных
значений дали бы ту же разность (пять синтов баса поровну — 5, один на 90 % треков — около 1,2). «Разность» стиля —
среднее по признакам звука (:data:`SOUND`): 0 — все треки стиля одинаковые, 1 — у любых двух всё разное. Ещё: доля
самого частого значения и число разных «звуковых подписей» (синты ролей + кит + рисунки) на 100 треков.

    # история робота (выгрузка music_history в JSON-список записей)
    python scripts/music/research/style_variety.py history music_history.json --md out.md --json out.json
    # треки ядра путём робота: тема → seeded_profile → seeded_plan → compose, история переживает сет
    python scripts/music/research/style_variety.py gen --seeds 10 --tracks 3 [--theme ""] --md out.md --json out.json

Пакет ``rob_box_music`` — из окружения (пин робота) или чекаута ядра на ``PYTHONPATH`` (#4932,
``scripts/music/core_music.py``): так меряется «до/после» правки ядра.
"""

from __future__ import annotations

import argparse
import gzip
import json
import pathlib
import sys
from collections import Counter, defaultdict
from typing import Dict, Iterable, List, Mapping, Optional, Sequence

#: Признаки трека (поля записи ``music_history``) — по ним «разность» стиля: звук, окно, темп, тоника, мелодия.
SOUND = (
    "kit",
    "kick",
    "progression",
    "template",
    "timbre",
    "bass",
    "pad",
    "lead",
    "bass_figure",
    "pad_figure",
    "sample",
    "fx",
    "perc",
    "genre",
    "bpm",
    "root",
    "melody_name",
)
#: Только у сгенерированных: файлы ударных, лупа и ритм лида (в ``music_history`` их нет).
GEN_EXTRA = ("kick_file", "hats_file", "clap_file", "loop_file", "lead_rhythm")
#: Архив RTTTL робота — мелодии хуков темы (как у ``engine_tools``).
ARCHIVE = (
    pathlib.Path(__file__).resolve().parents[3] / "src/rob_box_mcp_tools/rob_box_mcp_tools/data/rtttl_melodies.jsonl.gz"
)
#: Звуковая подпись трека: что слышно сразу.
SIGNATURE = ("kit", "bass", "pad", "lead", "bass_figure", "pad_figure")
#: Сколько последних треков стиля видит композитор (история робота — новые первыми).
HISTORY_DEPTH = 50


def disagreement(values: Iterable[Optional[str]]) -> Optional[float]:
    """Вероятность, что у двух разных треков значение разное; пустые не считаются; меньше двух — ``None``."""
    counts = Counter(v for v in values if v not in (None, ""))
    n = sum(counts.values())
    if n < 2:
        return None
    return 1.0 - sum(c * (c - 1) for c in counts.values()) / (n * (n - 1))


def top_share(values: Iterable[Optional[str]]) -> Optional[float]:
    counts = Counter(v for v in values if v not in (None, ""))
    n = sum(counts.values())
    return counts.most_common(1)[0][1] / n if n else None


def style_report(records: Sequence[Mapping], features: Sequence[str]) -> Dict:
    """Мера одного стиля: по признакам — разность, доля частого, число значений; в целом — средняя разность."""
    per = {}
    for f in features:
        values = [None if r.get(f) is None else str(r.get(f)) for r in records]
        d = disagreement(values)
        if d is None:
            continue
        per[f] = {
            "d": round(d, 3),
            "effective": round(1.0 / (1.0 - d), 1) if d < 1.0 else None,
            "top": round(top_share(values), 3),
            "distinct": len({v for v in values if v not in (None, "")}),
            "n": sum(1 for v in values if v not in (None, "")),
        }
    signatures = {tuple(str(r.get(f)) for f in SIGNATURE) for r in records}
    sound = [per[f]["d"] for f in SOUND if f in per]
    return {
        "tracks": len(records),
        "variety": round(sum(sound) / len(sound), 3) if sound else None,
        "signatures_per_100": round(100.0 * len(signatures) / len(records), 1) if records else None,
        "features": per,
    }


def by_style(records: Iterable[Mapping]) -> Dict[str, List[Mapping]]:
    out: Dict[str, List[Mapping]] = defaultdict(list)
    for r in records:
        if r.get("style"):
            out[str(r["style"])].append(r)
    return dict(out)


def drum_sound(part) -> Optional[str]:
    """Звук ударной роли: файл пака (имя сэмпла) или буква FoxDot ``play`` с номером сэмпла."""
    if part is None:
        return None
    if part.synth_or_sample == "play":
        return f"play:{part.symbol or '?'}:{part.sample}"
    return part.synth_or_sample


def lead_rhythm(track) -> Optional[str]:
    """Онсеты лида первых двух тактов его первой секции (доли от её начала) — «тот же мотив» виден сразу."""
    part = track.parts.get("lead")
    if part is None or not part.pitches:
        return None
    first = min(e.beat for e in part.pitches)
    start = first - first % 4.0
    onsets = sorted({round(e.beat - start, 2) for e in part.pitches if start <= e.beat < start + 8.0})
    return ",".join(f"{b:g}" for b in onsets)


def archive_melodies() -> Dict[str, str]:
    """``{имя: RTTTL}`` архива робота; архива нет — пусто (хуки без RTTTL ядро заменит мотивом)."""
    if not ARCHIVE.is_file():
        return {}
    with gzip.open(ARCHIVE, "rt", encoding="utf-8") as fh:
        rows = (json.loads(line) for line in fh)
        return {row["name"]: row["rtttl"] for row in rows}


def generated(seeds: int, styles: Sequence[str], theme: str = "", tracks: int = 3) -> List[Dict]:
    """Треки ядра из окружения путём робота: ``seeded_profile(theme, style)`` → ``seeded_plan`` с историей →
    ``compose``; по стилю ``seeds`` сетов по ``tracks`` треков, история переживает сет (как ``SetMemory``)."""
    from rob_box_music import knowledge as kn
    from rob_box_music.arrange import compose as cmp
    from rob_box_music.diversity import track_history
    from rob_box_music.set_plan import seeded_plan
    from rob_box_music.theme import seeded_profile

    melodies = archive_melodies()
    out = []
    for style in styles:
        history: List[Dict] = []
        for seed in range(1, seeds + 1):
            profile = seeded_profile(theme, style)
            assert style in kn.STYLES, style
            plan = seeded_plan(
                profile, 1000 + seed, tracks, set_id=f"variety-{style}-{seed}", history=tuple(history[:HISTORY_DEPTH])
            )
            hooks = {name: melodies[name] for name in profile.hook_ids if name in melodies}
            for no in range(1, tracks + 1):
                track = cmp.compose(plan, no, melodies=hooks, history=tuple(history[:HISTORY_DEPTH]), deck="AB"[no % 2])
                record = dict(track_history(track, plan.set_id))
                parts = track.parts
                for role in ("kick", "hats", "clap"):
                    record[f"{role}_file"] = drum_sound(parts.get(role))
                record["loop_file"] = parts["loop"].synth_or_sample if "loop" in parts else None
                record["lead_rhythm"] = lead_rhythm(track)
                history.insert(0, record)
                out.append(record)
    return out


def markdown(title: str, report: Mapping[str, Mapping], features: Sequence[str]) -> str:
    lines = [
        f"### {title}",
        "",
        "Разность стиля — средняя по признакам звука вероятность, что у двух треков признак "
        "разный (0 — одинаковые). В ячейках — эффективное число вариантов признака и доля самого частого "
        "значения.",
        "",
    ]
    head = ["стиль", "треков", "разность", "подписей/100"] + list(features)
    lines += ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    for style, rep in sorted(report.items(), key=lambda kv: (kv[1]["variety"] is None, kv[1]["variety"] or 0)):
        cells = [style, str(rep["tracks"]), f"{rep['variety']}", f"{rep['signatures_per_100']}"]
        for f in features:
            m = rep["features"].get(f)
            cells.append("—" if m is None else f"{m['effective'] or '∞'} ({m['top']:.0%})")
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines) + "\n"


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = parser.add_subparsers(dest="mode", required=True)
    h = sub.add_parser("history", help="выгрузка music_history робота (JSON-список записей)")
    h.add_argument("path", type=pathlib.Path)
    h.add_argument("--min-tracks", type=int, default=20, help="стили с меньшим числом треков не показывать")
    g = sub.add_parser("gen", help="треки ядра из окружения")
    g.add_argument("--seeds", type=int, default=40)
    g.add_argument("--styles", nargs="*", default=None, help="по умолчанию — все knowledge.STYLES")
    g.add_argument("--theme", default="", help="тема сета, как её слышит робот (пусто — «включи <стиль>»)")
    g.add_argument("--tracks", type=int, default=3, help="треков в сете")
    for p in (h, g):
        p.add_argument("--md", type=pathlib.Path)
        p.add_argument("--json", type=pathlib.Path)
    args = parser.parse_args(argv)

    if args.mode == "history":
        records = json.loads(args.path.read_text(encoding="utf-8"))
        groups = {s: r for s, r in by_style(records).items() if len(r) >= args.min_tracks}
        features = SOUND
        title = f"История робота: {args.path.name}, {sum(len(r) for r in groups.values())} треков"
    else:
        from rob_box_music import knowledge as kn

        styles = args.styles or list(kn.STYLES)
        groups = by_style(generated(args.seeds, styles, args.theme, args.tracks))
        features = SOUND + GEN_EXTRA
        title = (
            f"Ядро {kn.__file__}: тема «{args.theme}», {args.seeds} сетов × {args.tracks} трека на стиль, "
            f"история общая"
        )
    report = {style: style_report(recs, features) for style, recs in groups.items()}
    md = markdown(title, report, features)
    print(md)
    if args.md:
        args.md.write_text(md, encoding="utf-8")
    if args.json:
        args.json.write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
