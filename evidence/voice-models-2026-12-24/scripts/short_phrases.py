"""Короткая фраза только что узнанного: сколько имён она возвращает и сколько раз чужой назван (#4156).

short_phrases.py <записи.json> <куда embed_all.py сложил векторы> <модель> <группа> <профиль.json>
    Записи и векторы — как у embed_all.py рядом; варианты нужны vad и vadN: фразы, обрезанные до N секунд речи.
    Опыт: в базе несколько человек (1–3 эталона, речи от 3 с), одного из них робот только что узнал. Говорит он сам,
    посторонний или другой знакомый — N секунд. Пороги и правило — speaker_id_node.yaml и core/recent_voice.py.
"""

import collections
import json
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "src" / "rob_box_voice"))
from rob_box_voice.core.voice_model import load_profile  # noqa: E402

KNOWN, NAMED, TIE = 0.72, 0.80, 0.05
FLOOR, LEAD, SNIPPET_SEC = 0.65, 0.15, 2.0  # growth_owner_min_score, name_confidence_min_gap, recent_voice.SNIPPET_SEC
REPEATS = 4000


def persona(voice):
    """MiniMax: «en_WhisperingGirl» и «pt_WhisperingGirl» — один синтетический человек на разных языках."""
    return voice.split("_", 1)[1] if voice.startswith("m-") and "_" in voice else voice


def unit(rows):
    return rows / (np.linalg.norm(rows, axis=-1, keepdims=True) + 1e-9)


def vectors_of(path, profile):
    archive = np.load(path)
    return dict(zip(map(str, archive["keys"]), unit(unit(archive["vectors"].astype(np.float64)) - profile.shift)))


def verdicts(scores, recent, seconds):
    """Кого назвали раньше и кого называет правило: номер профиля или ``None``."""
    order = np.argsort(scores)[::-1]
    best, second = int(order[0]), scores[order[1]] if len(order) > 1 else -1.0
    if scores[best] >= NAMED and scores[best] - second >= TIE:
        return best, best
    enough = FLOOR if seconds < SNIPPET_SEC else KNOWN
    helped = best == recent and scores[best] >= enough and scores[best] - second >= LEAD
    return None, best if helped else None


def measure(people, full, short, scale, size, seconds):
    rng = np.random.default_rng(20261228)
    ready = sorted(voice for voice, keys in people.items() if len(keys) >= 3)
    found = collections.Counter()
    for _ in range(REPEATS):
        chosen = []
        for voice in map(str, rng.permutation(ready)):
            if persona(voice) not in map(persona, chosen):
                chosen.append(voice)
            if len(chosen) == size + 1:
                break
        outsider, members = chosen[0], chosen[1:]
        samples, probes = [], []
        for voice in members:
            keys = list(rng.permutation(people[voice]))
            count = min(int(rng.choice((1, 1, 1, 2, 3))), len(keys) - 1)
            samples.append(np.stack([full[key] for key in keys[:count]]))
            probes.append([key for key in keys[count:] if key in short])
        recent = int(rng.integers(size))
        other = int((recent + 1 + rng.integers(size - 1)) % size)
        asked = (("он сам", probes[recent]), ("посторонний", [key for key in people[outsider] if key in short]))
        for who, keys in (*asked, ("другой знакомый", probes[other])):
            if not keys:
                continue
            vector = short[str(rng.choice(keys))]
            scores = np.array([scale(float((rows @ vector).max())) for rows in samples])
            before, after = verdicts(scores, recent, seconds)
            found[who, "проб"] += 1
            found[who, "раньше"] += before == recent
            found[who, "с правилом"] += after == recent
    return found


def main():
    entries, folder, model, group, profile_path = sys.argv[1:6]
    profile = load_profile(profile_path)
    voiced = json.loads((Path(folder) / "voiced.json").read_text(encoding="utf-8"))
    full = vectors_of(Path(folder) / f"{model}__vad.npz", profile)
    people = collections.defaultdict(list)
    for entry in json.loads(Path(entries).read_text(encoding="utf-8")):
        if entry["group"] == group and entry["key"] in full and voiced[entry["key"]] >= 3.0:
            people[entry["voice"]].append(entry["key"])
    print(f"{group}: голосов {len(people)}, записей {sum(map(len, people.values()))}; имя только что узнанного, %")
    for size in (3, 20):
        for path in sorted(Path(folder).glob(f"{model}__vad[0-9]*.npz")):
            seconds = float(path.stem.rsplit("vad", 1)[1])
            found = measure(people, full, vectors_of(path, profile), profile.to_node_scale, size, seconds)
            shares = "; ".join(
                f"{who} {100 * found[who, 'раньше'] / found[who, 'проб']:.1f} -> "
                f"{100 * found[who, 'с правилом'] / found[who, 'проб']:.1f}"
                for who in ("он сам", "посторонний", "другой знакомый")
            )
            print(f"в базе {size:2d}, речи {seconds:.1f} с: {shares}")


main()
