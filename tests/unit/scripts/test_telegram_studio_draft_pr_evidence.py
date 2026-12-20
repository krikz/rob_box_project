"""Черновик пишется по описанию PR, а не по одному заголовку (20.12).

Черновик о карточке «кто перед роботом» вышел пустым: модели дали только заголовок PR, и она написала
«подробности реализации и проверки пока не выносим в пост». В описании же было, что показывает карточка и
что в шлеме и на роботе она ещё не проверена — без этой строки пост выдал бы симулятор за робота.
"""

import json
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_draft as draft  # noqa: E402
import studio_facts as facts_mod  # noqa: E402
import studio_text as st  # noqa: E402

BODY = """## Что

Карточка «кто перед роботом» (#5767) — по слову владельца 14.12 («пример»).

- **Консоль** (`streams/detections.py`): у узнанного лица в кадре `person_detections` новое поле `pid` (`embedding_id`).
- **Мостик**: карточка в левом нижнем углу видео (0,3 ширины, `scene/front_person_card.ts`) — снимок из базы лиц,
  имя, кличка, сколько встреч.
- **Пульт `?desk=1`**: та же карточка поверх цветной камеры.

```bash
npm test
```

## Проверки

- vitest 136 файлов / 2176 тестов, `tsc --noEmit`; pytest 9 passed.
- Симулятор (VR-эмулятор и пульт): карточка «Вася · 3 встречи» со снимком в углу видео.
- В шлеме и на настоящем роботе не проверено.

Docs: `docs/architecture/captain-bridge.md`

Refs #5767
"""


def test_evidence_says_what_is_shown_and_where_it_was_checked():
    lines = facts_mod.pr_evidence(BODY)
    joined = " ".join(lines)
    assert "Мостик: карточка в левом нижнем углу видео — снимок из базы лиц, имя, кличка, сколько встреч." in lines
    assert "Пульт: та же карточка поверх цветной камеры." in lines
    assert "Симулятор (VR-эмулятор и пульт): карточка «Вася · 3 встречи» со снимком в углу видео." in lines
    assert lines[-1] == "В шлеме и на настоящем роботе не проверено."
    for kitchen in ("`", ".py", ".ts", "person_detections", "npm", "vitest", "Refs", "Docs", "#5767", "владел"):
        assert kitchen not in joined, kitchen


def test_where_checked_is_kept_beyond_the_line_limit():
    body = "\n".join(f"- Пункт номер {index}: что-то поменялось в роботе." for index in range(12))
    body += "\n- На роботе не проверено, только в симуляторе."
    lines = facts_mod.pr_evidence(body)
    assert len(lines) == facts_mod.EVIDENCE_MAX_LINES + 1
    assert lines[-1] == "На роботе не проверено, только в симуляторе."


def test_list_headers_and_empty_body_give_nothing():
    assert facts_mod.pr_evidence("") == []
    assert facts_mod.pr_evidence("Живьём на стенде:\n\n## Проверки\n") == []


def test_old_pr_fact_reads_the_description_once():
    calls = []
    fact = {"kind": "merged_pr", "key": "pr:6166", "claim": "PR #6166 влит в develop: feat(quest): карточка"}

    def fetch(number):
        calls.append(number)
        return BODY

    enriched = draft.with_evidence(fact, fetch=fetch)
    assert calls == ["6166"]
    assert "В шлеме и на настоящем роботе не проверено." in enriched["evidence"]
    assert "evidence" not in fact  # факт сессии не правим на месте
    assert draft.with_evidence(enriched, fetch=fetch) is enriched and calls == ["6166"]


def test_other_facts_and_empty_descriptions_stay_as_they_were():
    run = {"kind": "robot_run", "key": "run:depot", "claim": "Прогон"}
    assert draft.with_evidence(run, fetch=lambda number: BODY) is run
    pr = {"kind": "merged_pr", "key": "pr:1", "claim": "PR #1 влит в develop: x"}
    assert draft.with_evidence(pr, fetch=lambda number: "") is pr


def test_new_pr_facts_carry_the_description(monkeypatch):
    answer = [{"number": 6166, "title": "feat(quest): карточка «кто перед роботом»", "body": BODY,
               "mergedAt": "2026-12-17T21:47:43Z", "files": [], "url": "u", "baseRefName": "develop"}]  # fmt: skip

    def run(cmd, **kwargs):
        return subprocess.CompletedProcess(cmd, 0, json.dumps(answer, ensure_ascii=False), "")

    monkeypatch.setattr(facts_mod.subprocess, "run", run)
    collected = facts_mod.collect_merged_prs("krikz/rob_box_project", "2026-12-17")
    assert "В шлеме и на настоящем роботе не проверено." in collected[0]["evidence"]


def test_prompt_shows_the_description_and_asks_to_say_where_it_was_checked():
    fact = draft.with_evidence(
        {"kind": "merged_pr", "key": "pr:6166", "claim": "PR #6166 влит в develop: карточка", "source": "PR #6166 (u)"},
        fetch=lambda number: BODY,
    )
    prompt = st.build_post_prompt({"title": "Карточка", "show": fact["claim"]}, [fact], "правила")
    assert "  - доказательство: В шлеме и на настоящем роботе не проверено." in prompt
    assert "проверку в симуляторе не выдавай за работу на роботе" in prompt
    assert "Пустых фраз" in prompt


def test_numbers_and_names_from_the_description_pass_the_check():
    fact = draft.with_evidence(
        {"kind": "merged_pr", "key": "pr:6166", "claim": "PR #6166 влит в develop: карточка", "source": "PR #6166 (u)"},
        fetch=lambda number: BODY,
    )
    body = "<b>Карточка «кто перед роботом»</b>\nВ симуляторе: «Вася · 3 встречи». На роботе ещё не проверено."
    assert st.check_against_facts(body, [fact], own_facts=[fact]) == []


SECTIONS = """## Что и зачем

Экран-стена занимает в буфере глаза около 800 точек по ширине. Теперь страница просит кадр под этот размер.

## Проверка

- `pytest src/rob_box_quest/test` — 1001 passed, 82 skipped.
- Мутации: 20 правок (10 в сервере, 10 в странице) — пойманы все.
- Заливки по размерам за 25 с: 640×360 — 163, 1280×720 — 0.
- Эмулятор шлема: кадр на экране после смены размера на месте, не перевёрнут.

## Не проверено

- На консоли площадки с настоящей камерой — после слияния поставлю образ.
- В настоящем шлеме: доля пропущенных тактов и резкость экрана на глаз владельца.
- По слову владельца остальное позже.
"""


def test_from_the_checks_section_only_where_it_was_checked_survives():
    """20.12, заготовка следующего дневника: «20 правок, все проверены мутациями» ушло в текст поста."""
    lines = facts_mod.pr_evidence(SECTIONS)
    assert lines == [
        "Экран-стена занимает в буфере глаза около 800 точек по ширине. Теперь страница просит кадр под этот размер.",
        "Эмулятор шлема: кадр на экране после смены размера на месте, не перевёрнут.",
        "Не проверено: на консоли площадки с настоящей камерой — после слияния поставлю образ.",
        "Не проверено: в настоящем шлеме.",
    ]


def test_unchecked_items_survive_the_line_limit_and_plain_bodies_work_as_before():
    body = "\n".join(f"- Пункт номер {index}: что-то поменялось в роботе." for index in range(12))
    body += "\n\n## Не проверено\n\n- На настоящем роботе.\n"
    lines = facts_mod.pr_evidence(body)
    assert lines[-1] == "Не проверено: на настоящем роботе." and len(lines) == facts_mod.EVIDENCE_MAX_LINES + 1
    assert facts_mod.pr_evidence("Мутации: 20 правок — пойманы все.\n\nРобот объезжает человека справа.") == [
        "Робот объезжает человека справа."
    ]


HYPNO = """По просьбе товарища Шифу добавлена сцена `hypnotoad`. Два зрачка меняют контур с разными фазами. По губам
от центра расходятся цвета, за шесть секунд робот четыре раза делает «бр-р-р». Уголки остаются на месте,
нижняя губа запаздывает.

На физическом роботе не прогонял. Проверка связки двух веток выполнена локально с заглушками ROS. Оба PR
оставлены координатору.
"""


def test_a_sentence_about_the_owner_goes_and_the_description_stays():
    """20.12: из-за «по просьбе Шифу» пропадал весь абзац — и от описания «Гипножабы» оставалось «не прогонял»."""
    lines = facts_mod.pr_evidence(HYPNO)
    assert lines == [
        "Два зрачка меняют контур с разными фазами. По губам от центра расходятся цвета, за шесть секунд робот "
        "четыре раза делает «бр-р-р». Уголки остаются на месте, нижняя губа запаздывает.",
        "На физическом роботе не прогонял. Проверка связки двух веток выполнена локально с заглушками ROS.",
    ]


def test_his_words_after_the_mention_go_with_it():
    """«Он просил…» и длинная цитата после упоминания владельца — тоже его слова: в канал не идут."""
    body = (
        "Владелец написал: «хочу, чтобы робот держал анимацию минутами, а не секундами». Он просил об этом "
        "четыре раза. «Надо, чтобы она не гасла, пока я не скажу» — так и сделано. Теперь анимация держится "
        "минутами, слова «обычное лицо» её снимают."
    )
    assert facts_mod.pr_evidence(body) == ["Теперь анимация держится минутами, слова «обычное лицо» её снимают."]
    assert facts_mod.pr_evidence("Карточка «кто перед роботом» — по слову владельца («пример»).") == []


def test_items_whose_subject_is_code_are_dropped():
    """От «`vibe: off` — шар домой» без кода остаётся обрубок «— шар домой»: такой пункт читателю ничего не говорит."""
    body = (
        "- `vibe: off` — шар домой, обычное лицо сразу;\n"
        "- `docker/sound/config/tool_catalog.json` перегенерирован (`tools/gen_tool_catalog.py`).\n"
        "- `РАМКИ` на экране теперь видны всегда.\n"
        "- Лицо покоя — удерживаемая анимация, пока её не сняли.\n"
    )
    assert facts_mod.pr_evidence(body) == [
        "РАМКИ на экране теперь видны всегда.",
        "Лицо покоя — удерживаемая анимация, пока её не сняли.",
    ]


def test_kitchen_inside_a_line_goes_and_the_sense_stays():
    """20.12, сухой прогон дневника: «стенде HIL 17.12 в 20:30Z, образы №52» и «параметр closer» дошли до текста."""
    body = (
        "Доработка по стенду HIL 17.12, 20:30Z (образы №52, мир «Перемена»): робот не нашёл человека и сказал, где "
        "видел его последний раз.\n\n"
        "Подъехать посмотреть: человек дальше 3 м — подъезд до 2 м и ещё взгляд. Не больше 2 раз за поиск. "
        "Поле `closer`.\n\n"
        "Шлем `Quest` показывает карточку — это название, а не код."
    )
    lines = facts_mod.pr_evidence(body)
    assert lines[0] == "Доработка по стенду HIL 17.12: робот не нашёл человека и сказал, где видел его последний раз."
    assert lines[1] == "Подъехать посмотреть: человек дальше 3 м — подъезд до 2 м и ещё взгляд. Не больше 2 раз за поиск."
    assert lines[2] == "Шлем Quest показывает карточку — это название, а не код."
    middle = facts_mod.pr_evidence("- Релиз под `rollback` не прочитался — сторож молчит (проверено в 09:26Z).")
    assert middle == ["Релиз под rollback не прочитался — сторож молчит (проверено)."], "слово кода в середине остаётся"
    assert facts_mod.pr_evidence("- Вживую проверено руками (09:26Z): новое сообщение пришло.") == [
        "Вживую проверено руками: новое сообщение пришло."
    ], "от времени не остаётся пустых скобок"
    assert facts_mod.pr_evidence("- `running` — список образов всех контейнеров стека.") == [], "код-подлежащее — мимо"
    joined = " ".join(lines)
    for kitchen in ("20:30Z", "№52", "closer"):
        assert kitchen not in joined, kitchen


PIN_BUMP = """Пин ядра диалога `dialog_core` **v0.7.168 → v0.7.170** (5 Dockerfile, дрейфа нет).

**0.7.169** — разворот к людям рядом в ядре (гид):
- фразы исхода: «Повернулся к вам.», «Развернулся: людей рядом не вижу.»;
- правило экскурсии: разворот к людям — этим тулом, иначе `move_direction` 180°.

**0.7.170** — тесты разворота под каталог робота, где тул открыт (поймано прогоном тестов этого пина).

Проверки локально: тесты пина (`tests/unit/dialog`) — падения только окружения; гарды монорепо и `--check` — OK.

На роботе — не проверено: после выкатки — стенд с гостями у `vector` (встреча, разворот к гостям, счёт).
"""


def test_checks_without_a_section_and_lines_about_tests_are_kitchen_but_not_checked_stays():
    """20.12, сухой прогон дневника по PR #6285: во врезку поста ушло «локально тесты пина падали только из-за
    окружения; проверки гардов монорепозитория прошли», а «на роботе не проверено» пропало из-за имени агента."""
    lines = facts_mod.pr_evidence(PIN_BUMP)
    joined = " ".join(lines)
    for kitchen in ("тесты пина", "гарды", "монорепо", "окружения", "каталог робота", "vector"):
        assert kitchen not in joined, kitchen
    assert "фразы исхода: «Повернулся к вам.», «Развернулся: людей рядом не вижу.»;" in lines
    assert lines[-1] == "На роботе — не проверено."


def test_lines_about_tests_stay_when_they_say_where_the_robot_did_it():
    body = (
        "- Тесты на настоящем роботе: разворот к гостям проходит с первого раза.\n"
        "- В симуляторе тесты экскурсии зелёные.\n"
        "- Робот теперь тестирует батарею перед выездом.\n"
        "- Юнит-тесты разворота добавлены.\n"
    )
    assert facts_mod.pr_evidence(body) == [
        "Тесты на настоящем роботе: разворот к гостям проходит с первого раза.",
        "В симуляторе тесты экскурсии зелёные.",
        "Робот теперь тестирует батарею перед выездом.",
    ], "«тестирует» — что делает робот, а не тесты; юнит-тесты без места проверки — кухня"
