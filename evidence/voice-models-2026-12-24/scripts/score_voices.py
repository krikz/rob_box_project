"""Насколько модель голоса отличает своих от чужих (#3999). Записи и векторы — как у embed_all.py рядом.

score_voices.py pairs <записи.json> <векторы.npz> <группа>
    пары записей: медианы своих и чужих, доля ошибок (EER), сколько своих теряется, если пускать 1 % чужих. Второй
    строкой — только похожие чужие: тон ближе трёх полутонов (поле f0 записи, Гц) либо тот же пол (поле gender).
score_voices.py robot <записи.json> <векторы.npz> <группа> [профиль.json [rest]]
    как на роботе: в базе 20 человек, у каждого 1–3 эталона; пороги и ничья — из speaker_id_node.yaml.
    Без профиля похожесть — голый косинус (resemblyzer). rest — среднее взять не из профиля, а по голосам, которых
    в проверке нет: так честно проверяется набор, по которому среднее и посчитано.
score_voices.py mean <записи.json> <векторы.npz> <группа>
    средний вектор микрофона, поле mean профиля: среднее по голосам от средних по записям голоса.
"""

import collections
import json
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "src" / "rob_box_voice"))
from rob_box_voice.core.voice_model import load_profile  # noqa: E402

KNOWN, NAMED, TIE = 0.72, 0.80, 0.05
PEOPLE, REPEATS = 20, 1200
# Один и тот же голос Яндекса под двумя именами.
SAME_VOICE = {"y-madirus": "y-madi_ru"}


def unit(rows):
    return rows / (np.linalg.norm(rows, axis=-1, keepdims=True) + 1e-9)


def persona(voice):
    """MiniMax: «en_WhisperingGirl» и «pt_WhisperingGirl» — один синтетический человек на разных языках."""
    return voice.split("_", 1)[1] if voice.startswith("m-") and "_" in voice else voice


def height(entry):
    """Высота голоса в полутонах; пол — две далёкие высоты; неизвестно — NaN, ни на кого не похож."""
    if entry.get("f0"):
        return 12 * np.log2(entry["f0"])
    return {"m": 0.0, "f": 1000.0}.get(entry.get("gender"), np.nan)


def load(entries_path, vectors_path, group):
    """Голос, фраза, высота и вектор каждой записи группы."""
    entries = {entry["key"]: entry for entry in json.loads(Path(entries_path).read_text(encoding="utf-8"))}
    archive = np.load(vectors_path)
    rows = [
        (row, entries[key])
        for row, key in enumerate(map(str, archive["keys"]))
        if key in entries and entries[key]["group"] == group
    ]
    voices = np.array([SAME_VOICE.get(entry["voice"], entry["voice"]) for _, entry in rows])
    phrases = np.array([str(entry["phrase"]) for _, entry in rows])
    heights = np.array([height(entry) for _, entry in rows])
    return voices, phrases, heights, unit(archive["vectors"][[row for row, _ in rows]].astype(np.float64))


def pairs(voices, phrases, heights, vectors):
    cosines = vectors @ vectors.T
    people = np.array([persona(voice) for voice in voices])
    fair = np.triu(phrases[:, None] != phrases[None, :], 1)
    alien = fair & (people[:, None] != people[None, :])
    alike = alien & (np.abs(heights[:, None] - heights[None, :]) < 3)
    own = np.sort(cosines[fair & (voices[:, None] == voices[None, :])])
    for title, chosen in (("все чужие", alien), ("похожие чужие", alike)):
        if not chosen.any():
            continue
        others = np.sort(cosines[chosen])
        lines = np.quantile(np.concatenate([own, others]), np.linspace(0, 1, 20000))
        lost = np.searchsorted(own, lines) / len(own)
        let_in = 1 - np.searchsorted(others, lines) / len(others)
        equal = int(np.argmin(np.abs(lost - let_in)))
        strict = int(np.argmax(let_in <= 0.01))
        print(
            f"{title:13s} пар своих {len(own)}, чужих {len(others)}; медианы {np.median(own):.3f} / "
            f"{np.median(others):.3f}; EER {50 * (lost[equal] + let_in[equal]):.1f} %; "
            f"при 1 % чужих теряется своих {100 * lost[strict]:.0f} %"
        )


def voice_mean(voices, vectors):
    return np.mean([vectors[voices == voice].mean(axis=0) for voice in sorted(set(voices))], axis=0)


def robot(voices, vectors, profile, mean_from_rest):
    rows_of = collections.defaultdict(list)
    for row, voice in enumerate(voices):
        rows_of[str(voice)].append(row)
    checked = sorted(voice for voice, rows in rows_of.items() if len(rows) >= 4)
    if profile is not None and mean_from_rest:
        rest = ~np.isin(voices, checked)
        share = json.loads(Path(sys.argv[5]).read_text(encoding="utf-8"))["mean_share"]
        profile = replace(profile, shift=share * voice_mean(voices[rest], vectors[rest]))
    if profile is not None:
        vectors = unit(vectors - profile.shift)
    scale = profile.to_node_scale if profile is not None else float
    rng = np.random.default_rng(20261224)
    found = collections.Counter()
    for _ in range(REPEATS):
        chosen = []
        for voice in map(str, rng.permutation(checked)):
            if persona(voice) not in map(persona, chosen):
                chosen.append(voice)
            if len(chosen) == PEOPLE + 1:
                break
        outsider, members = chosen[0], chosen[1:]
        samples, probes = [], []
        for voice in members:
            order = rng.permutation(rows_of[voice])
            count = min(int(rng.choice((1, 1, 1, 2, 3))), len(order) - 1)
            samples.append(order[:count])
            probes.append(order[count:])
        asked = [(who, int(rng.choice(probes[who]))) for who in rng.choice(len(members), size=4, replace=False)]
        asked.append((None, int(rng.choice(rows_of[outsider]))))
        for who, row in asked:
            scores = [scale(float((vectors[rows] @ vectors[row]).max())) for rows in samples]
            second, first = np.argsort(scores)[-2:]
            kind = "посторонний" if who is None else ("свой" if first == who else "спутан")
            named = scores[first] >= NAMED and scores[first] - scores[second] >= TIE
            found["проб посторонних" if who is None else "проб своих"] += 1
            found[kind, "узнан"] += scores[first] >= KNOWN
            found[kind, "по имени"] += named
    for kind, total in (("свой", "проб своих"), ("спутан", "проб своих"), ("посторонний", "проб посторонних")):
        print(
            f"{kind:12s} узнан (от {KNOWN}) {100 * found[kind, 'узнан'] / found[total]:5.2f} %; "
            f"назван по имени (от {NAMED}, отрыв {TIE}) {100 * found[kind, 'по имени'] / found[total]:5.2f} %"
        )


def main():
    mode = sys.argv[1]
    voices, phrases, heights, vectors = load(*sys.argv[2:5])
    print(f"{Path(sys.argv[3]).stem}, {sys.argv[4]}: записей {len(voices)}, голосов {len(set(voices))}")
    if mode == "pairs":
        pairs(voices, phrases, heights, vectors)
    elif mode == "robot":
        profile = load_profile(sys.argv[5]) if len(sys.argv) > 5 else None
        robot(voices, vectors, profile, mean_from_rest=sys.argv[6:] == ["rest"])
    elif mode == "mean":
        print(json.dumps([round(float(value), 6) for value in voice_mean(voices, vectors)]))


main()
