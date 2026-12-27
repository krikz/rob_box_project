"""Студия готовит материал каждый день: игнор не останавливает пайплайн.

Разбор 11.11 (issue #4700): три поломки, которые вместе остановили студию.

1. Фильтр «не чаще 48 ч» стоял ПЕРЕД сбором фактов: сессии 10, 11 и 12.11
   вышли с «молчу до окна в 48 ч», не собрав ни одного факта.
2. `attempts` рос на каждый показ, а `MAX_ATTEMPTS=3` уводил факт в
   `deferred` навсегда — игнор приравнивался к отказу (факт `pr:4555`).
3. В пути `draft` факты не попадали в `pending`: проигнорированный черновик
   терял событие целиком.

Здесь — регрессия на каждую из трёх поломок плюс на восстановление.

Разбор 27.11 (issue #5251) — раздел 8: метку появления черновика боевой путь не писал (TTL молча не
работал, а прежние тесты ставили метку руками), кнопка «Пришли пост» при нескольких черновиках не
строилась, нажатие «Опубликовать» прослежено до публикатора.
"""

import json
import sys
import time
from datetime import datetime, timedelta, timezone
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_lib as lib  # noqa: E402
import channel_post  # noqa: E402
import channel_studio as studio  # noqa: E402
import studio_draft as draft_mod  # noqa: E402
import studio_facts as facts_mod  # noqa: E402
import studio_intent as intent  # noqa: E402
import studio_jobs as jobs  # noqa: E402
import studio_messages as messages  # noqa: E402
import studio_state as st  # noqa: E402


def _iso(moment: datetime) -> str:
    return moment.strftime("%Y-%m-%dT%H:%M:%SZ")


def _fact(key: str, claim: str = "") -> dict:
    return {
        "key": key,
        "kind": "merged_pr",
        "claim": claim or f"PR #{key.split(':')[1]} влит в develop: важная правка",
        "source": f"PR #{key.split(':')[1]} (https://github.com/krikz/rob_box_project/pull/{key.split(':')[1]})",
        "visible": True,
    }


# ------------------------------------------------------------------ 1. TTL черновика


def test_ignored_draft_expires_and_returns_fact_to_pending():
    """Молчание — не отказ: протухший черновик возвращает факт в ожидание."""
    state = {
        "posts": {
            "p1": {
                "id": "p1",
                "status": "proposed",
                "created_at": _iso(datetime.now(timezone.utc) - timedelta(hours=49)),
                "fact_keys": ["pr:4555"],
                "fact_dicts": [_fact("pr:4555")],
            }
        },
        "pending": [{"key": "pr:4555", "attempts": 1}],
    }

    expired = st.expire_stale_drafts(state)

    assert expired == ["p1"]
    assert state["posts"]["p1"]["status"] == "expired"
    assert state["posts"]["p1"]["expired_at"]
    # Факт вернулся в ожидание — с полными данными, а не одним ключом.
    pending = {f["key"]: f for f in state.get("pending", [])}
    assert "pr:4555" in pending
    assert pending["pr:4555"]["claim"]


def test_fresh_draft_does_not_expire():
    """Свежий черновик живёт: TTL не вышибает черновик из-под ног."""
    state = {
        "posts": {
            "p1": {
                "id": "p1",
                "status": "proposed",
                "created_at": _iso(datetime.now(timezone.utc) - timedelta(hours=3)),
                "fact_keys": ["pr:4555"],
            }
        },
        "pending": [{"key": "pr:4555"}],
    }

    assert st.expire_stale_drafts(state) == []
    assert state["posts"]["p1"]["status"] == "proposed"


def test_approved_post_is_not_expired():
    """Пост, уже стоящий в очереди, не протухает: он ждёт своего слота."""
    state = {
        "posts": {
            "p1": {
                "id": "p1",
                "status": "approved",
                "created_at": _iso(datetime.now(timezone.utc) - timedelta(hours=100)),
                "queue_file": "/tmp/q/001-post.md",
                "fact_keys": ["pr:4555"],
            }
        },
        "pending": [],
    }

    assert st.expire_stale_drafts(state) == []
    assert state["posts"]["p1"]["status"] == "approved"


def test_expired_draft_button_answers_not_crashes():
    """Нажатие на кнопку протухшего черновика даёт понятный ответ."""
    state = {
        "posts": {"p1": {"id": "p1", "status": "expired", "fact_keys": ["pr:4555"]}}
    }

    answer = studio.apply_post_action(state, "p1", studio.ACTION_PUBLISH)

    assert "протух" in answer.lower()
    # И главное: протухший черновик не должен уехать в очередь канала.
    assert "queue_file" not in state["posts"]["p1"]


# ------------------------------------------------------------------ 2. Игнор ≠ отказ


def test_shown_but_ignored_fact_stays_open():
    """Показ без ответа факта не закрывает.

    Отказ — только явный («Отклонить»). Раньше три показа равнялись отказу, и
    факт `pr:4555` исчез из ленты навсегда.
    """
    facts = [
        {**_fact("pr:4555"), "attempts": 9},
        _fact("pr:4600"),
    ]

    # Факт, который показывали много раз, но НЕ отклоняли, — показывается снова.
    assert [fact["key"] for fact in facts_mod.open_facts(facts, set())] == ["pr:4555", "pr:4600"]
    assert [fact["key"] for fact in facts_mod.open_facts(facts, {"pr:4555"})] == ["pr:4600"]


def test_attempts_do_not_grow_per_show_of_same_post():
    """Один показ — одна попытка, даже если запись шла дважды."""
    state = {}
    fact = _fact("pr:4555")

    st.save_pending(state, [fact], "p1")
    st.save_pending(state, [fact], "p1")

    pending = {f["key"]: f for f in state["pending"]}
    assert pending["pr:4555"]["attempts"] == 1


def test_rejected_fact_stays_closed():
    """Явный отказ («Отклонить») закрывает факт: обратно он не возвращается."""
    state = {"pending": [{"key": "pr:4555"}]}

    st.mark_rejected(state, {"pr:4555"}, _iso(datetime.now(timezone.utc)))

    assert "pr:4555" in st.covered_keys(state)
    assert state.get("pending") == []


# ------------------------------------------------------------------ 3. Факт не теряется


def test_draft_registration_puts_fact_into_pending(tmp_path):
    """Показанный факт ложится в ожидание: без этого игнор = потеря события.

    Путь `draft` (studio_jobs.draft_job → register_post) раньше этого не
    делал — факт `pr:4555` остался только ключом в записи поста.
    """
    state_path = tmp_path / "state.json"
    post = {
        "id": "p1",
        "title": "черновик",
        "body_html": "<b>текст</b>",
        "tags": ["#роббокс"],
        "fact_keys": ["pr:4555"],
        "fact_dicts": [_fact("pr:4555")],
    }

    studio.register_post(state_path, post)

    state = st.load_state(state_path)
    pending = {f["key"]: f for f in state.get("pending", [])}
    assert "pr:4555" in pending
    assert pending["pr:4555"]["claim"]


def test_lost_fact_is_detected_and_refetched():
    """Факт, потерянный вместе с черновиком, находится и восстанавливается."""
    state = {
        "posts": {"p1": {"id": "p1", "status": "proposed", "fact_keys": ["pr:4555"]}},
        "pending": [],
        "covered": {},
        "rejected": {},
    }

    assert facts_mod.lost_fact_keys(state) == {"pr:4555"}


def test_lost_fact_ignored_when_post_was_published():
    """Опубликованный пост — не потеря: его факты закрыты."""
    state = {
        "posts": {"p1": {"id": "p1", "status": "approved", "fact_keys": ["pr:4555"]}},
        "pending": [],
        "covered": {"pr:4555": {"post": "p1", "at": "2026-11-10T10:00:00Z"}},
        "rejected": {},
    }

    assert facts_mod.lost_fact_keys(state) == set()


# ------------------------------------------------------------------ 4. Регрессия сценария


def test_two_facts_one_ignored_other_goes_to_new_draft():
    """Два факта, один проигнорирован — второй всё равно попадает в черновик.

    Сценарий из acceptance: игнор одного черновика не должен блокировать
    подготовку следующего.
    """
    state = {
        "posts": {
            "old": {
                "id": "old",
                "status": "proposed",
                "created_at": _iso(datetime.now(timezone.utc) - timedelta(hours=60)),
                "fact_keys": ["pr:4555"],
                "fact_dicts": [_fact("pr:4555")],
            }
        },
        "pending": [{"key": "pr:4555", "attempts": 2}],
    }

    expired = st.expire_stale_drafts(state)
    assert expired == ["old"]

    # Факт, который игнорировали, снова в ленте…
    pending = {f["key"] for f in state.get("pending", [])}
    assert "pr:4555" in pending

    # …и второй факт при этом не потерян: пайплайн жив.
    other = _fact("pr:4600")
    state["pending"].append(other)
    picked = draft_mod.pick_fact(state["pending"])
    assert picked["key"] in {"pr:4555", "pr:4600"}


# ------------------------------------------------------------------ 5. Фильтр 48 ч — на доставке


def test_session_script_has_no_publish_window_before_facts():
    """Сбор фактов не стоит за 48-часовым фильтром.

    Фильтр переехал на ДОСТАВКУ черновика: готовим каждый день, а сообщение
    Шифу не сыпется чаще раза в 48 ч.
    """
    script = (REPO / "scripts" / "telegram" / "studio_session.sh").read_text(
        encoding="utf-8"
    )

    facts_at = script.index("собираю факты")
    delivery_at = script.index("Частота доставки")
    assert facts_at < delivery_at, "фильтр доставки стоит до сбора фактов"


def test_publisher_keeps_48h_gap():
    """Публикация в канал — не чаще раза в 48 ч (это не менялось)."""
    from channel_lib import MIN_GAP

    assert MIN_GAP == timedelta(hours=48)


# ------------------------------------------------------------------ 6. Материал не утекает


def test_collected_but_not_shown_fact_stays_pending(tmp_path):
    """Собранный, но не показанный факт не теряется.

    Сессия собирает факты, в черновик попадает один. Остальные кладутся в
    ожидание — иначе метка `last_session` сдвинется, повторный сбор их не
    вернёт (фильтр `merged:>=since`), и факт просто исчезнет.
    """
    state_path = tmp_path / "state.json"
    facts = [_fact("pr:4555"), _fact("pr:4600")]

    with st.state_transaction(state_path) as state:
        st.keep_collected(state, facts)

    state = st.load_state(state_path)
    pending = {f["key"]: f for f in state["pending"]}
    assert set(pending) == {"pr:4555", "pr:4600"}
    # Никто не показан — счётчик показов не растёт.
    assert pending["pr:4555"]["attempts"] == 0


def test_showing_fact_counts_one_attempt_over_pending(tmp_path):
    """Показ черновика — одна попытка, даже если факт уже лежал в ожидании."""
    state_path = tmp_path / "state.json"

    with st.state_transaction(state_path) as state:
        st.keep_collected(state, [_fact("pr:4555")])

    post = {
        "id": "p1",
        "title": "черновик",
        "body_html": "<b>текст</b>",
        "tags": ["#роббокс"],
        "fact_keys": ["pr:4555"],
        "fact_dicts": [_fact("pr:4555")],
    }
    studio.register_post(state_path, post)

    state = st.load_state(state_path)
    pending = {f["key"]: f for f in state["pending"]}
    assert pending["pr:4555"]["attempts"] == 1


def test_rejected_fact_not_reoffered_by_next_session(tmp_path):
    """Явный отказ закрывает факт: следующая сессия его не предлагает."""
    state_path = tmp_path / "state.json"

    with st.state_transaction(state_path) as state:
        st.keep_collected(state, [_fact("pr:4600")])
        st.mark_rejected(state, {"pr:4600"}, _iso(datetime.now(timezone.utc)))

    state = st.load_state(state_path)
    covered = st.covered_keys(state)
    reoffered = [f["key"] for f in st.pending_facts(state) if f["key"] not in covered]
    assert "pr:4600" not in reoffered


# ------------------------------------------------------------------ 7. Версия Python


def test_parse_iso_understands_z_suffix():
    """Метки времени пишутся с суффиксом `Z` — разбор обязан их понимать.

    `datetime.fromisoformat` до Python 3.11 такой суффикс не принимает: разбор
    падал ValueError, и черновики НИКОГДА не протухали — TTL молча не работал.
    CI поймал это на Python 3.10 («Offline Unit Tests»).
    """
    moment = st.parse_iso("2026-11-10T21:15:00Z")
    assert moment is not None
    assert moment.tzinfo is not None
    assert moment.year == 2026 and moment.hour == 21


def test_parse_iso_handles_offset_form():
    """Метка со смещением (+00:00) разбирается так же."""
    moment = st.parse_iso("2026-11-10T21:15:00+00:00")
    assert moment is not None
    assert moment.hour == 21


def test_parse_iso_returns_none_on_garbage():
    """Мусор в метке — не протухание, а тишина: черновик живёт дальше."""
    assert st.parse_iso("") is None
    assert st.parse_iso("не дата") is None


def test_delivery_filter_understands_z_suffix():
    """Фильтр доставки разбирает метку `Z` — иначе спам каждый день. Разбор — studio_state.parse_iso."""
    script = (REPO / "scripts" / "telegram" / "studio_session.sh").read_text(
        encoding="utf-8"
    )
    assert "st.delivery_too_soon(sys.argv[1])" in script
    now = datetime(2026, 12, 19, 2, 0, 47, tzinfo=timezone.utc)
    assert st.delivery_too_soon("2026-12-18T02:01:09Z", now=now), "метка с Z разобрана: прошли сутки — рано"


# ------------------------------------------------------------------ 8. Разбор 27.11 (#5251)
#
# Боевое состояние 27.11: четыре proposed-черновика без created_at и proposed_at, возраст по active_at —
# 305.9, 249.8, 79.5 и 8.1 ч при TTL 48 ч. Выбрать «текущий» было нечем, кнопка «Пришли пост» не строилась.


class _Bot:
    """Подставка StudioBot: без сети, помнит отправленное как (метод, текст, клавиатура)."""

    def __init__(self):
        self.sent = []

    def send_message(self, chat_id, text, keyboard=None, parse_mode="HTML", reply_to=None):
        self.sent.append(("sendMessage", text, keyboard))
        return {"ok": True, "result": {"message_id": 900 + len(self.sent)}}

    def edit_message_text(self, chat_id, message_id, text, keyboard=None, parse_mode="HTML"):
        self.sent.append(("editMessageText", text, keyboard))
        return {"ok": True}

    def answer_callback(self, callback_id, text=""):
        self.sent.append(("answerCallbackQuery", text, None))
        return {"ok": True}


class _Runner:
    """Подставка JobRunner: работу только запоминает; run=True — выполняет сразу, в том же потоке."""

    def __init__(self, run: bool = False):
        self.run = run
        self.jobs = []

    def claim(self, key):
        return True

    def submit(self, key, func, *args):
        self.jobs.append((key, func, args))
        return func(*args) if self.run else None


class _Progress:
    """Подставка индикатора шагов: помнит причину отказа."""

    failed = None

    def step(self, text, action="typing"):
        pass

    def note(self, text):
        pass

    def fail(self, reason):
        self.failed = reason


STALE_AGES_H = {"p20261109-810": 305.9, "p20261117-568": 249.8, "p20261124-192": 79.5, "p20261127-107": 8.1}
FRESHEST_FIRST = ["p20261127-107", "p20261124-192", "p20261117-568", "p20261109-810"]
ASK = "Ну покажи теперь что получилось"


def _stale_drafts(now: float) -> dict:
    """Снимок 27.11: черновики без метки появления, возраст известен только по active_at."""
    posts = {}
    for index, (post_id, hours) in enumerate(STALE_AGES_H.items()):
        posts[post_id] = {
            "id": post_id,
            "status": "proposed",
            "title": f"Черновик {index + 1}",
            "body_html": f"<b>Текст {index + 1}</b> #роббокс #дневник",
            "tags": ["#роббокс", "#дневник"],
            "message_id": 200 + index,
            "active_at": now - hours * 3600,
            "fact_keys": [f"pr:{4500 + index}"],
            "fact_dicts": [_fact(f"pr:{4500 + index}")],
        }
    return posts


def _moment(epoch: float) -> str:
    return _iso(datetime.fromtimestamp(epoch, tz=timezone.utc))


def _talk(tmp_path, monkeypatch, posts: dict, text: str = ASK, reply_to=None, offer: str = "post"):
    """Разговорный ответ студии с предложенным действием. Возвращает (путь состояния, текст, клавиатура)."""
    state_path = tmp_path / "state.json"
    st.save_state(state_path, {"posts": posts})
    reply = json.dumps({"answer": "Покажу собранный пост.", "offer": offer})
    monkeypatch.setattr(studio, "run_reply_agent", lambda _text, _idea: reply)
    bot = _Bot()
    assert studio.reply_to_shifu(bot, state_path, text, lambda *a: None, reply_to) is True
    method, answer, keyboard = bot.sent[-1]
    assert method == "editMessageText"  # «Думаю…» заменено ответом
    return state_path, answer, keyboard


def _callbacks(keyboard: dict) -> list:
    return [button["callback_data"] for row in keyboard["inline_keyboard"] for button in row]


# --- метка появления и TTL


def test_registration_stamps_created_at_and_keeps_the_first_one(tmp_path, monkeypatch):
    """Метку появления ставит сама регистрация; вторая регистрация (после отправки) её не переписывает."""
    state_path = tmp_path / "state.json"
    post = {"id": "p1", "title": "черновик", "body_html": "<b>текст</b>", "fact_keys": ["pr:4555"]}

    studio.register_post(state_path, post)
    first = st.load_state(state_path)["posts"]["p1"]["created_at"]
    assert st.parse_iso(first) is not None

    monkeypatch.setattr(st, "now_iso", lambda: "2030-01-01T00:00:00Z")
    studio.register_post(state_path, dict(post, message_id=77, active_at=time.time()))
    assert st.load_state(state_path)["posts"]["p1"]["created_at"] == first


def test_registered_draft_expires_without_a_stamp_set_by_hand(tmp_path):
    """Боевой путь целиком: регистрация → 49 ч тишины → протух, факт вернулся в ожидание.

    Прежние тесты TTL писали created_at в запись сами — и были зелёными, пока в бою TTL не срабатывал
    ни разу: register_post метку не ставил.
    """
    state_path = tmp_path / "state.json"
    post = {
        "id": "p1",
        "title": "черновик",
        "body_html": "<b>текст</b>",
        "fact_keys": ["pr:4555"],
        "fact_dicts": [_fact("pr:4555")],
    }
    studio.register_post(state_path, post)
    state = st.load_state(state_path)
    now = datetime.now(timezone.utc)

    assert st.expire_stale_drafts(state, when=_iso(now + timedelta(hours=47))) == []
    assert st.expire_stale_drafts(state, when=_iso(now + timedelta(hours=49))) == ["p1"]
    pending = {f["key"]: f for f in state["pending"]}
    assert pending["pr:4555"]["claim"] and "post_id" not in pending["pr:4555"]


def test_drafts_of_27_11_expire_by_active_at_and_one_candidate_is_left():
    """Старые записи без created_at оцениваются по active_at: три протухают, один остаётся — выбор однозначен."""
    now = time.time()
    state = {"posts": _stale_drafts(now), "pending": []}
    assert intent.target(state, now=now) == ("", FRESHEST_FIRST)  # как 27.11: выбрать нечем

    expired = st.expire_stale_drafts(state, when=_moment(now))

    assert sorted(expired) == ["p20261109-810", "p20261117-568", "p20261124-192"]
    assert state["posts"]["p20261127-107"]["status"] == "proposed"
    assert intent.target(state, now=now) == ("p20261127-107", [])
    returned = sorted(f["key"] for f in state["pending"])
    assert returned == ["pr:4500", "pr:4501", "pr:4502"]
    # Повторный проход ничего не меняет: факты в ожидании не двоятся.
    assert st.expire_stale_drafts(state, when=_moment(now)) == []
    assert sorted(f["key"] for f in state["pending"]) == returned


def test_touched_draft_lives_48h_after_the_last_touch():
    """Черновику 49 ч, но Шифу правил его час назад: «не ответил за 48 ч» было бы неправдой."""
    now = datetime.now(timezone.utc)
    record = {
        "id": "p1",
        "status": "proposed",
        "created_at": _iso(now - timedelta(hours=49)),
        "active_at": (now - timedelta(hours=1)).timestamp(),
        "fact_keys": ["pr:4555"],
    }
    state = {"posts": {"p1": record}, "pending": []}

    assert st.expire_stale_drafts(state, when=_iso(now)) == []
    assert st.expire_stale_drafts(state, when=_iso(now + timedelta(hours=46))) == []
    assert st.expire_stale_drafts(state, when=_iso(now + timedelta(hours=48))) == ["p1"]


def test_draft_without_any_time_mark_is_reported_and_gets_a_clock():
    """Ни одной метки времени: вечным черновик не остаётся и молча не протухает — отсчёт с первого прохода."""
    now = datetime.now(timezone.utc)
    posts = {
        "p1": {"id": "p1", "status": "proposed", "fact_keys": ["pr:4555"]},
        "p2": {"id": "p2", "status": "proposed", "created_at": "не дата", "active_at": "вчера"},
    }
    state = {"posts": posts, "pending": []}

    undated = []
    assert st.expire_stale_drafts(state, when=_iso(now), undated=undated) == []
    assert sorted(undated) == ["p1", "p2"]
    assert posts["p1"]["created_at"] == posts["p2"]["created_at"] == _iso(now)

    again = []
    assert st.expire_stale_drafts(state, when=_iso(now + timedelta(hours=1)), undated=again) == []
    assert again == []  # отсчёт уже идёт: второй раз в отчёт запись не попадает
    assert sorted(st.expire_stale_drafts(state, when=_iso(now + timedelta(hours=48)))) == ["p1", "p2"]


@pytest.mark.parametrize("active", [True, "1794000000", -5, 0, float("inf"), 1e30, None])
def test_garbage_in_active_at_does_not_break_the_ttl_pass(active):
    """Мусор в отметке — не повод ронять проход TTL: вместе с ним встала бы вся сессия."""
    record = {"created_at": "2026-11-01T00:00:00Z", "active_at": active}
    assert st.draft_seen_at(record) == st.parse_iso("2026-11-01T00:00:00Z")
    assert st.draft_seen_at({"active_at": active}) is None


def test_refine_button_on_expired_draft_says_expired(tmp_path):
    """ADR-0170 §2: любая кнопка протухшего черновика отвечает понятно, правка по нему не идёт."""
    state_path = tmp_path / "state.json"
    record = {"id": "p1", "status": "expired", "body_html": "<b>текст</b>", "message_id": 77}
    st.save_state(state_path, {"posts": {"p1": record}})
    progress = _Progress()

    done = jobs._refine(_Bot(), state_path, "p1", studio.ACTION_SHORTER, progress, studio.SHIFU_CHAT_ID, print)

    assert done is False and "протух" in progress.failed
    assert st.load_state(state_path)["posts"]["p1"] == record


# --- кнопка предпросмотра и reply_to в разговоре


def test_single_live_draft_gets_the_offered_button(tmp_path, monkeypatch):
    """Протухшие сняты, черновик один — кнопка «Пришли пост» строится к нему."""
    now = time.time()
    state = {"posts": _stale_drafts(now), "pending": []}
    st.expire_stale_drafts(state, when=_moment(now))

    _path, answer, keyboard = _talk(tmp_path, monkeypatch, state["posts"])

    assert keyboard == {
        "inline_keyboard": [[{"text": "Пришли пост", "callback_data": "studio:post:p20261127-107:post"}]]
    }
    assert "p20261127-107" in answer


def test_several_drafts_give_pick_buttons_instead_of_nothing(tmp_path, monkeypatch):
    """27.11: модель обещала кнопку, а кнопки не было. Теперь при нескольких черновиках — выбор кнопками."""
    state_path, answer, keyboard = _talk(tmp_path, monkeypatch, _stale_drafts(time.time()))

    assert _callbacks(keyboard) == [f"studio:post:{post_id}:post" for post_id in FRESHEST_FIRST]
    assert all(studio.CALLBACK_RE.match(data) for data in _callbacks(keyboard))
    assert "выбери кнопкой" in answer and "Пришли пост" in answer
    # Слова Шифу запомнены: нажатие выбора выполнит просьбу, а не действие по умолчанию.
    pending = st.load_state(state_path)["pending_request"]
    assert (pending["action"], pending["text"]) == ("post", ASK)


def test_pick_button_runs_the_offer_on_the_chosen_draft(tmp_path, monkeypatch):
    """Нажатие кнопки выбора — работа над выбранным черновиком, со словами Шифу."""
    state_path, _answer, keyboard = _talk(tmp_path, monkeypatch, _stale_drafts(time.time()))
    chosen = FRESHEST_FIRST[1]
    callback = {
        "id": "cb1",
        "data": _callbacks(keyboard)[1],
        "from": {"id": studio.SHIFU_CHAT_ID},
        "message": {"message_id": 501, "chat": {"id": studio.SHIFU_CHAT_ID}},
    }
    runner = _Runner()

    assert studio._on_callback(_Bot(), state_path, None, 8, callback, runner, lambda *a: None) == 1

    key, func, args = runner.jobs[0]
    assert key == f"post:{chosen}" and func is jobs.refine_job
    assert args[2:5] == (chosen, "post", 501) and args[-1] == ASK
    assert "pending_request" not in st.load_state(state_path)  # просьба забрана один раз


def test_reply_to_a_draft_message_picks_that_draft(tmp_path, monkeypatch):
    """reply_to на сообщение черновика выбирает этот черновик, сколько бы их ни было."""
    posts = _stale_drafts(time.time())
    reply_to = posts["p20261117-568"]["message_id"]

    _path, answer, keyboard = _talk(tmp_path, monkeypatch, posts, reply_to=reply_to)

    assert _callbacks(keyboard) == ["studio:post:p20261117-568:post"]
    assert "p20261117-568" in answer


def test_draft_named_in_the_question_is_the_one_talked_about(tmp_path, monkeypatch):
    """Разговор выбирает черновик тем же правилом, что и действия: id черновика в словах Шифу."""
    posts = _stale_drafts(time.time())

    _path, _answer, keyboard = _talk(tmp_path, monkeypatch, posts, text="покажи, что вышло с p20261124-192")

    assert _callbacks(keyboard) == ["studio:post:p20261124-192:post"]


def test_offer_without_any_draft_is_an_honest_no(tmp_path, monkeypatch):
    """Черновиков нет — кнопки нет, и об этом сказано."""
    _path, answer, keyboard = _talk(tmp_path, monkeypatch, {})

    assert keyboard is None and answer.endswith(studio.NO_DRAFT_LINE) and "кнопки нет" in answer


def test_router_hands_reply_to_over_to_the_talk(tmp_path, monkeypatch):
    """Маршрут: reply_to сообщения доезжает до разговорного ответа (терялся в studio_messages.route)."""
    state_path = tmp_path / "state.json"
    st.save_state(state_path, {"posts": _stale_drafts(time.time())})
    seen = {}

    def fake_reply(bot, path, text, out, reply_to=None):
        seen.update(text=text, reply_to=reply_to)
        return True

    monkeypatch.setattr(studio, "reply_to_shifu", fake_reply)
    message = {
        "chat": {"id": studio.SHIFU_CHAT_ID},
        "message_id": 310,
        "text": "Где нажать пост?",
        "reply_to_message": {"message_id": 305},  # ответ на реплику студии, не на черновик
    }

    assert messages.route(_Bot(), state_path, None, 7, message, _Runner(run=True), lambda *a: None) == 1

    assert seen == {"text": "Где нажать пост?", "reply_to": 305}


# --- одно нажатие «Опубликовать»: от кнопки до публикатора


def test_one_publish_press_is_traced_to_the_publisher(tmp_path, monkeypatch):
    """callback → apply_post_action → queue_post → файл approved в очереди → результат публикатора."""
    queue = tmp_path / "queue"
    monkeypatch.setenv("STUDIO_QUEUE_DIR", str(queue))
    record = {
        "id": "p1",
        "status": "proposed",
        "title": "Локализация",
        "body_html": "<b>Робот находит себя на карте</b> #роббокс #навигация",
        "tags": ["#роббокс", "#навигация"],
        "message_id": 77,
        "fact_keys": ["pr:4555"],
    }
    state = {"posts": {"p1": record}, "pending": [{"key": "pr:4555"}]}
    callback = {"data": "studio:post:p1:publish", "from": {"id": studio.SHIFU_CHAT_ID}}

    answer = studio.handle_callback(state, callback)

    files = sorted(queue.glob("*.md"))
    assert len(files) == 1 and "одобрен" in answer
    queued = lib.parse_post(files[0])
    assert queued.status == "approved"
    assert (record["status"], record["queue_file"]) == ("approved", str(files[0]))
    assert "pr:4555" in st.covered_keys(state)

    # Второе нажатие: тот же файл, второго поста в канале не будет.
    assert "уже одобрен" in studio.handle_callback(state, callback)
    assert sorted(queue.glob("*.md")) == files

    # До слота публикатор пропускает — с настоящей причиной и именем файла, код 0.
    out = []
    before_slot = queued.not_before - timedelta(hours=1)
    assert channel_post.run(queue, tmp_path, before_slot, None, False, out=out.append) == 0
    assert "рано" in out[-1] and files[0].name in out[-1]

    # В слот пост уходит, файл очереди помечен posted.
    sent = []

    def transport(method, params, media):
        sent.append(method)
        return {"ok": True, "message_id": 31}

    assert channel_post.run(queue, tmp_path, queued.not_before, transport, False, out=out.append) == 0
    assert sent == ["sendMessage"]
    done = lib.parse_post(files[0])
    assert (done.status, done.message_id) == ("posted", 31)

    # Дальше одобренных нет — публикатор так и говорит, и это не ошибка.
    after = queued.not_before + timedelta(days=2)
    assert channel_post.run(queue, tmp_path, after, None, False, out=out.append) == 0
    assert "нет одобренных постов" in out[-1]
