#!/usr/bin/env bash
# Гард: каждая реплика e2e-сценария обязана влезать в окно VAD робота.
#
# ЗАЧЕМ (живой прогон 35658231116, 22.09.2026).
# audio_node отбрасывает фразу по длине ДО STT:
#     ❌ Речь отклонена: 17.37с (min=0.3, max=15.0)
# Шаги night_marathon_act3 n303_bg_boris (136 симв) и n304_bg_grisha_unknown
# (129 симв) попали ровно в это и отчитались `FAIL backlog_miss` — то есть
# обвинили бэклог в dialog_node, хотя dialog_node этих фраз не видел.
# Соседний n305 (121 симв) в первой попытке отвалился, во второй прошёл на
# 14.81с — зазор 0.19с. Такой шаг не проверяет фичу, он бросает монетку.
#
# Хуже другое. Акт 2 «знакомство» — тот, где дикторы РЕГИСТРИРУЮТСЯ, — содержит
# реплики по 201-251 символу, это 26-32с синтеза. Они не проигрывались НИКОГДА.
# Поэтому speakers.db на роботе держит профили от 12.08.2026, identify-скоры
# всех дикторов лежат в 0.640-0.691 при identify_threshold=0.72, и весь акт 3
# видит `speaker='незнакомец'` вместо Саши/Бориса. Проверки act3 на известного
# диктора не могли пройти ни разу, а единственная проходившая проверка
# (`speaker='незнакомец'`) проходила ВАКУУМНО — она верна, когда распознавание
# мертво целиком. Красивый PASS поверх неработающей регистрации.
#
# ПОЧЕМУ ОФЛАЙНОВЫЙ ГАРД, если харнесс теперь мерит wav точно.
# Харнесс мерит факт (ffprobe на _eq.wav) и честно валит шаг — но уже на
# стенде, заняв единственный e2e-раннер на десятки минут. Этот тест ловит то
# же самое на PR, без робота и без синтеза.
#
# МОДЕЛЬ ОЦЕНКИ (калибровка на замерах того же прогона).
# Харнесс играет _eq.wav = adelay 1.5s + синтез. audio_node мерит не длину
# файла, а окно от первой речи до последней, с VAD-hangover'ом. Замеры
# (eq-длительность → что насчитал VAD):
#     n301  6.23 →  9.95     n302  9.81 → 12.51     n303 14.84 → 17.37 ❌
#     n304 13.39 → 16.09 ❌  n305 12.41 → 15.07 ❌  n306  9.13 → 13.28
#     n307  6.27 →  8.67     n308  7.42 →  9.95
# Накладка VAD лежит в 2.4-4.2с; берём минимум (2.5) — самый мягкий порог,
# который всё ещё правильно классифицирует все восемь шагов.
# Скорость синтеза: худшая наблюдённая 0.0981 с/символ (n303: 13.34с / 136).
# Итого бюджет на текст: speech_max_duration - VAD_OVERHEAD - ADELAY.
#
# Оценка сознательно пессимистична: она отвергнет пограничную реплику, которая
# «иногда проходит». Это и есть цель — шаг-лотерея не является проверкой.
#
# ОДНА модель на все голоса не годится (#4077 П2, прогон 27.10). Темп плавает по голосам: Саша (anton) 0.163 с/симв
# в худшем (n607: 76 символов = 12.38 с), Борис (ermil) 0.118, а старые 0.0981 пропускали фразы до 112 символов.
# Ночной марафон (scenarios/night) поэтому судит scripts/e2e/phrase_budget.py -- замер реплики из словаря
# scripts/e2e/phrase_eq_measured.json (пока текст и голос те же), без замера -- худший темп голоса. Остальные
# сценарии идут по прежней единой модели ниже.
#
# Запуск: bash scripts/testing/test_e2e_scenario_playable.sh
# Exit:   0 = PASS, 1 = есть непроигрываемые реплики.
set -u

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
HARNESS="$REPO_ROOT/scripts/ci/e2e/e2e_voice_test.sh"
CONFIG="$REPO_ROOT/docker/sound/config/voice_assistant/audio_node.yaml"

for f in "$HARNESS" "$CONFIG"; do
    [ -f "$f" ] || { printf '❌ отсутствует: %s\n' "$f"; exit 1; }
done

python3 - "$REPO_ROOT" "$HARNESS" "$CONFIG" <<'PY'
import json, pathlib, re, sys

# Вывод содержит кириллицу и эмодзи. На CI (Linux, UTF-8) это не проблема, но
# на dev-машине под Windows stdout — cp1252, и печать падала UnicodeEncodeError
# ещё до первой проверки. Тест обязан работать там, где его будут запускать.
for stream in (sys.stdout, sys.stderr):
    try:
        stream.reconfigure(encoding="utf-8", errors="replace")
    except (AttributeError, ValueError):
        pass

repo = pathlib.Path(sys.argv[1])
harness = pathlib.Path(sys.argv[2]).read_text(encoding="utf-8")
config_text = pathlib.Path(sys.argv[3]).read_text(encoding="utf-8")

fails = []
notes = []

# --- параметры модели ------------------------------------------------------
ADELAY = 1.5          # харнесс добавляет adelay=1500 в EQ-фильтре
SEC_PER_CHAR = 0.0981 # худшая наблюдённая скорость синтеза (n303, minimax)
WARN_MARGIN = 1.5     # меньше этого запаса — шаг на грани

def yaml_float(text, key):
    m = re.search(rf"^\s*{re.escape(key)}\s*:\s*([0-9]+\.?[0-9]*)\s*$", text, re.M)
    return float(m.group(1)) if m else None

def harness_default(text, var):
    # Присваивание живёт внутри run_step, т.е. с отступом — якорь ^ без \s*
    # не находил его и тест ругался «фикс откатили?» на рабочем харнессе.
    m = re.search(rf'^\s*{re.escape(var)}="\$\{{{re.escape(var)}:-([0-9.]+)\}}"', text, re.M)
    return float(m.group(1)) if m else None

sys.path.insert(0, str(repo / "scripts" / "e2e"))
import phrase_budget as pb  # noqa: E402

cfg_max = yaml_float(config_text, "speech_max_duration")
if cfg_max is None:
    fails.append("audio_node.yaml: не нашёл speech_max_duration — гард не может знать лимит")
    cfg_max = 15.0

# --- CHECK 1: дефолт в харнессе не разъехался с конфигом робота ------------
print("CHECK 1: дефолты харнесса синхронны с audio_node.yaml")
h_max = harness_default(harness, "E2E_VAD_MAX_DURATION")
h_ovh = harness_default(harness, "E2E_VAD_OVERHEAD")
if h_max is None:
    fails.append("харнесс: не нашёл дефолт E2E_VAD_MAX_DURATION — фикс откатили?")
elif abs(h_max - cfg_max) > 1e-9:
    fails.append(
        f"рассинхрон лимита: харнесс держит {h_max}, а робот грузит "
        f"speech_max_duration={cfg_max} (docker/sound/config/voice_assistant/"
        f"audio_node.yaml). Тест окна VAD проверял бы не то число."
    )
else:
    print(f"  ✅ speech_max_duration={cfg_max}s совпадает с дефолтом харнесса")
if h_ovh is None:
    fails.append("харнесс: не нашёл дефолт E2E_VAD_OVERHEAD")
else:
    print(f"  ✅ VAD-накладка {h_ovh}s задана явно")
overhead = h_ovh if h_ovh is not None else 2.5
# Бюджет реплики ночного марафона (phrase_budget.py) -- то же окно, а не отдельное число: пороги EQ_ERROR_S/EQ_TIGHT_S
# выводятся из него.
if abs(pb.VAD_BUDGET_S - (cfg_max - overhead)) > 1e-9:
    fails.append(
        f"рассинхрон бюджета: scripts/e2e/phrase_budget.py держит VAD_BUDGET_S={pb.VAD_BUDGET_S}, а окно робота "
        f"speech_max_duration={cfg_max} минус накладка харнесса {overhead} даёт {cfg_max - overhead}. "
        "Поправь VAD_BUDGET_S (пороги замера выводятся из него)."
    )
else:
    print(f"  ✅ бюджет реплики марафона VAD_BUDGET_S={pb.VAD_BUDGET_S}s = {cfg_max}s - {overhead}s")

# --- CHECK 2: adelay в EQ совпадает с моделью ------------------------------
print("CHECK 2: adelay в EQ-фильтре совпадает с моделью оценки")
library = pathlib.Path(sys.argv[2]).with_name("e2e_voice_lib.sh").read_text(encoding="utf-8")  # фильтр - eq_filter
adelays = set(re.findall(r"adelay=(\d+)", library))
if adelays == {"1500"}:
    print(f"  ✅ adelay=1500ms ({ADELAY}s), как в модели")
else:
    fails.append(
        f"adelay в харнессе = {sorted(adelays)}, модель оценки считает {int(ADELAY*1000)}ms. "
        "Поправь ADELAY в этом тесте вместе с фильтром, иначе бюджет поедет."
    )

# --- CHECK 3: реплики сценариев влезают в бюджет ---------------------------
budget = cfg_max - overhead - ADELAY
max_chars = int(budget / SEC_PER_CHAR)
print(f"CHECK 3: реплики влезают в бюджет {budget:.2f}s текста (~{max_chars} символов)")
print(f"  (= speech_max_duration {cfg_max}s - VAD-накладка {overhead}s - adelay {ADELAY}s,"
      f" при {SEC_PER_CHAR} с/символ)")

scenarios = sorted(
    p for p in (repo / ".github" / "e2e" / "scenarios").rglob("*.json")
    if "acceptance" not in p.name and "manifest" not in p.name
)
if not scenarios:
    fails.append("не нашёл ни одного сценария — тест сломан?")

phrase_store = pb.load_store(str(repo / "scripts" / "e2e" / "phrase_eq_measured.json"))
night_dir = repo / ".github" / "e2e" / "scenarios" / "night"

checked = over = warned = 0
for path in scenarios:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError as exc:
        fails.append(f"{path.relative_to(repo)}: битый JSON ({exc})")
        continue
    steps = data.get("steps")
    if not isinstance(steps, list):
        continue
    for idx, step in enumerate(steps):
        if not isinstance(step, dict):
            continue
        text = step.get("text") or ""
        if not text:
            continue
        checked += 1
        # Явный отказ от гарда — только осознанно, с причиной в самом сценарии.
        if step.get("vad_budget_waiver"):
            notes.append(
                f"{path.relative_to(repo)} шаг {step.get('label', idx)}: гард отключён "
                f"вручную (vad_budget_waiver: {step['vad_budget_waiver']})"
            )
            continue
        est = len(text) * SEC_PER_CHAR
        sid = step.get("label") or step.get("id") or step.get("name") or f"#{idx}"
        if night_dir in path.parents:
            found = pb.verdict(sid, step.get("voice") or "anton", text, phrase_store)
            if found.level == pb.TOO_LONG:
                over += 1
                fails.append(
                    f"{path.relative_to(repo)} шаг {sid}: {found.describe()} — окно VAD отбросит или впритык "
                    f"(потолок {pb.EQ_ERROR_S:g} с по замеру, {pb.EQ_TIGHT_S:g} с по оценке). Сократи до "
                    f"{pb.char_limit(found.voice)} символов, разбей на два шага или обнови замеры "
                    f"(gen_night_marathon.py --learn)."
                )
            elif found.level == pb.TIGHT:
                warned += 1
                notes.append(f"{path.relative_to(repo)} шаг {sid}: {found.describe()} — запас меньше секунды")
            continue
        if est > budget:
            over += 1
            fails.append(
                f"{path.relative_to(repo)} шаг {sid}: {len(text)} символов "
                f"(~{est:.1f}s синтеза при бюджете {budget:.2f}s) — audio_node "
                f"отбросит фразу до STT. Разбей реплику на два шага или сократи "
                f"до ~{max_chars} символов."
            )
        elif budget - est < WARN_MARGIN:
            warned += 1
            notes.append(
                f"{path.relative_to(repo)} шаг {sid}: {len(text)} символов "
                f"(~{est:.1f}s, запас {budget - est:.1f}s) — на грани окна VAD"
            )

print("  ночной марафон: замер из scripts/e2e/phrase_eq_measured.json либо худший темп голоса (phrase_budget.py)")
print(f"  проверено реплик: {checked}, за бюджетом: {over}, на грани: {warned}")

if notes:
    print("\nПредупреждения (не валят тест):")
    for n in notes:
        print(f"  ⚠️  {n}")

# --- CHECK 4: реплика без wake-слова не может ждать полного цикла ----------
# bug(живой прогон 35667281570, акт 2, 22.09.2026). Разбивая длинные реплики
# регистрации, я получил продолжения, которые НЕ начинаются с «Робот»:
#     "Вчера я всю ночь паял этот несчастный блок питания, ..."
# dialog_node совершенно правильно кладёт такую фразу в бэклог:
#     🗒️ [backlog] accumulated (no_wake_word) speaker='Саша'
# полного LLM-цикла не будет по определению. А харнесс по умолчанию ждёт
# cycle и отдаёт `FAIL no_accept` — диагноз, указывающий на робота, хотя
# робот сделал ровно то, что должен. Восемь шагов акта 2 так и покраснели.
#
# Правило: нет wake-слова — значит либо expect="backlog", либо
# expect="wake-gated"; молчаливый cycle запрещён.
print("CHECK 4: реплика без wake-слова не объявлена как cycle")
WAKE_RE = re.compile(r"^\s*(Робот|Робокс)", re.I)
no_wake_bad = 0
for path in scenarios:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError:
        continue
    for idx, step in enumerate(data.get("steps") or []):
        if not isinstance(step, dict):
            continue
        text = step.get("text") or ""
        if not text or WAKE_RE.match(text):
            continue
        expect = step.get("expect", "")
        if expect in ("backlog", "wake-gated", "wake_gated"):
            continue
        no_wake_bad += 1
        sid = step.get("label") or step.get("id") or f"#{idx}"
        fails.append(
            f"{path.relative_to(repo)} шаг {sid}: реплика без wake-слова, "
            f'а expect={expect!r}. dialogue_node положит её в бэклог '
            f"(no_wake_word), полного цикла не будет, и харнесс отдаст "
            f'FAIL no_accept — диагноз на робота вместо сценария. Поставь '
            f'expect="backlog" (или добавь wake-слово в текст).'
        )
if not no_wake_bad:
    print("  ✅ все реплики без wake-слова объявлены как backlog/wake-gated")

if fails:
    print("\nПроблемы:")
    for f in fails:
        print(f"  ❌ {f}")
    print(f"\ne2e scenario playable: FAIL ({len(fails)})")
    sys.exit(1)

print("\ne2e scenario playable: PASS")
PY
