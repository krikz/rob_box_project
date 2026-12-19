"""Экскурсия: встретить гостей, на каждой точке развернуться к ним и посмотреть, все ли здесь (rob_box_project#6270, шаг 3).

Слово владельца (ТГ 18.12.2026 22:39Z): «интересно глянуть, как он будет вести себя как гид: в дверь заходят два
человека, и он их водит и рассказывает». Проба на стенде с гостями (сим vector, 19.12.2026 03:55Z, ядро 0.7.165, без
правил экскурсии): модель сразу поехала по точкам с готовыми словами «Это столовая… Оба на месте? Отлично, идём
дальше.» - к гостям не подъехала (они остались в холле), ни разу не развернулась, «оба на месте» сказала, не посмотрев.

Правило ``tour``: встреча - разворот и подъезд к гостям с поручением поздороваться; на каждой точке - поездка и шаг
разворота ``move_direction`` 180° с поручением по приезде: посмотреть камерой, все ли здесь, рассказать о месте. Ход
по приезде после разворота знает место - имя поездки перед разворотом (``stop_place``).

Стенд 19.12.2026 06:02Z (ядро 0.7.168, сим с гостями): «Сейчас в холл войдут двое гостей - встреть их… проведи…» -
модель положила в команду только встречу (холл и разворот с поручением поздороваться), экскурсия не началась:
поручение по приезде ехать не может, а хода после вереницы нет. «Проведи этих двух гостей…» - маршрут целиком, но
готовыми словами («Оба со мной?») по правилу ``route`` («ты гид: расскажи про каждую точку»), без взгляда. План кода
звучал «Еду: столовая, аудитория 101, холл. Делаю: поездка.». 0.7.171: правило - вся экскурсия одной командой и почему
пометка, а не готовые слова; у ``route`` пример без гида; поворот на месте у поездок фраза плана не называет.

Стенд №93 19.12.2026 07:08-07:16Z (ядро 0.7.170, ``face_group`` модели виден): «встреть гостей…» - вся экскурсия одной
командой, на точках разворот к людям и счёт «вижу 1 из 2»; но «проведи этих двух гостей…» - ``face_group``,
``face_group(turn=false)`` с пометкой «…потом расскажи» и столовая - и всё: рассказ о столовой прозвучал в холле до
поездки, аудитории и дороги обратно нет. «Позови и подожди наблюдением» в одном ходе неисполнимо: речь закрывает ход.
0.7.172: образец формы экскурсии словами в правиле; меньше гостей - сначала ждать наблюдением, потом рассказ и зов.

Стенд №94 19.12.2026 08:08Z (ядро 0.7.171): «встреть гостей…» - модель поехала встречать в холл (0.7.171 сработал), но
поставила развороты отдельными шагами после поездок: 9 шагов, маршрут не начался - «Это слишком долго за один раз —
давай по частям.». 0.7.174: вереница за лимитом - нарушение ``chain_too_long``, повтор с подсказкой, как ужать.

Стенд 19.12.2026 09:08Z (ядро 0.7.173): «встреть гостей…» - разворот и подъезд у аудитории 101 (к чужому), поездка в
холл после встречи - образец формы 0.7.172 начинался с разворота; в ходе после подъезда - снова разворот, взгляд,
наблюдение 15 с, ещё разворот - Nav2 ABORTED, вслух «Не доехал: навигация прервалась.». 0.7.175: в образце - поездка
туда, где гости, первой; в пометке встречи - без разворота и поиска; отказ разворота - «Не получилось повернуться».
Владелец в ТГ 09:12Z про то же наблюдение: «нафига наблюдать, когда в кадре никого нет? У нас же есть детектор» -
счёт людей - разворот к людям или камера, наблюдение - только о том, кто в кадре.
0.7.176: отказ поворота или шага из-за препятствия (тул: ``blocked``, #6294) - «Не развернулся: тесно…», «Не проехал:
впереди препятствие», у разворота к людям - «Не повернулся к людям: тесно…».

LLM нет: ответы модели - заготовки, владельцы - заглушки (``stop_stand``).
"""

import asyncio

import pytest

from rob_box_dialog import action_chain as ac
from rob_box_dialog import command as cm
from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, parse, validate
from rob_box_dialog.turn import Answer, settle, stop_place
from stop_stand import LOOK, SPEAK, TRIP, Ports, engine_for, trip, words  # noqa: E402 — стенд рядом

TURN = kn.MOVE_DIRECTION_TOOL
LOOK_AROUND = "Посмотри камерой, все ли двое гостей здесь; все - коротко расскажи о месте; меньше - позови их."
ORDER = ("Робот, ты гид: встреть двоих гостей и поезжай с ними в столовую, на месте развернись к ним, проверь, что оба "
         "здесь, расскажи о столовой и вернись в холл.")


@pytest.fixture(autouse=True)
def _quick(monkeypatch):
    monkeypatch.setattr(kn, "STOP_SPEECH_POLL_S", 0.01)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", 0.0)


def turn_around(then=None):
    """Разворот на месте. ``angle`` (#6137) есть в каталоге продукта на роботе, а в каталоге пакета ядра его ещё нет -
    тест не зависит от каталога: поворот по умолчанию."""
    item = {"tool": TURN, "args": {"direction": "направо"}}
    if then is not None:
        item[kn.STOP_BRIEF_FIELD] = then
    return item


def tour():
    """Экскурсия по правилу: разворот, подъезд к гостям с приветствием, столовая и разворот, холл и разворот."""
    meet = {"tool": kn.APPROACH_TOOL, "args": {}, kn.STOP_BRIEF_FIELD: "Поздоровайся с гостями, представься гидом."}
    return parse({"speech": "Встречаю гостей!", "actions": [
        turn_around(), meet, trip("столовая"), turn_around(LOOK_AROUND), trip("холл"),
        turn_around("Попрощайся с гостями."),
    ]})


# --- правило --------------------------------------------------------------------------------------------------------


def _rule(key):
    [rule] = [rule for rule in kn.PROMPT_RULES if rule.key == key]
    return rule.text


def test_the_tour_rule_meets_the_guests_and_turns_to_them_at_each_place():
    text = _rule("tour")
    assert "You lead people who walk behind you" in text
    assert "then `approach_person` with a `then` note: greet them" in text
    assert "else a turn step `move_direction` «направо» with `angle` 180" in text
    assert "put the turn step after the trip and give the note to it" in text
    assert "count the people against how many you lead" in text
    assert "Never say that everyone is here before you have counted." in text
    assert "at most 8 actions" in text and kn.CHAIN_ROUTE_ACTIONS_MAX == 8


def test_the_tour_rule_puts_the_whole_tour_into_one_command():
    """Стенд 06:02Z: команда кончилась встречей - гости остались в холле."""
    text = _rule("tour")
    assert "ONE command with the whole tour" in text
    assert "the meeting, every place in order and the trip back" in text
    assert "a route that ends with the meeting or with the first place leaves the guests standing" in text
    assert "Guests who are only about to come are met the same way, first in the route" in text


def test_the_tour_rule_says_why_notes_and_not_ready_words():
    """Стенд 06:10Z: готовые слова «Оба со мной?» вместо взгляда на гостей."""
    text = _rule("tour")
    assert "At the places these notes, not ready words" in text
    assert "before you see who came along" in text


def test_the_tour_rule_shows_the_shape_of_the_tour():
    """Стенд №93 07:14Z: «проведи этих двух гостей» - в команде два разворота и столовая, рассказ до поездки."""
    text = _rule("tour")
    assert "The shape with the turn-to-people tool: the trip to where the guests are, when you are elsewhere;" in text
    assert "turn to the group; `approach_person` +" in text
    assert "the trip to the first place + «повернись к гостям, посчитай, расскажи об этом месте»" in text
    assert "the trip back + «повернись к гостям, попрощайся»" in text
    assert "every place is a trip with its own note, nothing is told before the trip" in text
    assert "face_group" not in text, "скрытого имени тула в правиле нет - словами"


def test_the_meeting_note_has_no_turn_and_no_search():
    """Стенд 09:09Z: после подъезда ход снова разворачивался, смотрел и наблюдал 15 с - и не поздоровался."""
    text = _rule("tour")
    assert "no turn and no search in this note: you already face them" in text


def test_a_failed_turn_to_people_says_it_did_not_turn():
    """Отказ разворота - о повороте, а не «Не доехал: навигация прервалась.» класса движения; помешало препятствие
    (``blocked``, rob_box_project#6294) - так и сказано."""
    from rob_box_dialog import phrases

    failed = kn.TOOL_PHRASES[kn.FACE_GROUP_TOOL]["rejected"]
    assert failed.key({"reason": "aborted"}) == "face_group.failed"
    assert failed.key({"reason": "aborted", "blocked": True}) == "face_group.blocked"
    assert phrases.text("face_group.failed") == "Не получилось повернуться к людям."
    assert phrases.text("face_group.blocked") == "Не повернулся к людям: тесно, в развороте препятствие."


@pytest.mark.parametrize("direction, key", [
    ("налево", "motion.blocked_turn"), ("направо", "motion.blocked_turn"),
    ("вперёд", "motion.blocked_ahead"), ("назад", "motion.blocked_behind"),
])
def test_a_step_stopped_by_an_obstacle_says_what_was_in_the_way(direction, key):
    """Стенд 09:10:12Z: «Collision Ahead - Exiting Spin» через 1 с - тул кладёт ``blocked``; фраза - о препятствии."""
    rejected = kn.TOOL_PHRASES[kn.MOVE_DIRECTION_TOOL]["rejected"]
    assert rejected.key({"direction": direction, "blocked": True, "reason": "aborted"}) == key


def test_a_step_aborted_without_an_obstacle_keeps_the_class_phrase():
    rejected = kn.TOOL_PHRASES[kn.MOVE_DIRECTION_TOOL]["rejected"]
    assert rejected.key({"direction": "направо", "reason": "aborted"}) is None, "ключ класса motion.rejected.*"


def test_fewer_guests_are_called_with_a_question_not_observed():
    """Владелец в ТГ 19.12.2026 09:12Z (стенд 09:09Z, наблюдение 15 с «сколько людей…» при пустом кадре): «нафига
    наблюдать, когда в кадре никого нет? У нас же есть детектор». Счёт - разворот к людям или камера, не наблюдение;
    меньше гостей - рассказ и зов вопросом (после вопроса робот ждёт дольше). Речь закрывает ход по приезде: «позови и
    подожди» в одном ходе неисполнимо."""
    text = _rule("tour")
    assert "fewer → tell about the place and call whoever is missing with a question" in text
    assert "never the observation tool: it does not count people and has nothing to look at when nobody" in text
    assert "wait with the observation tool" not in text and "call them and wait" not in text


def test_the_stop_rule_observes_only_someone_in_view():
    text = _rule("stop")
    assert "what one glance cannot tell about someone in view" in text
    assert "nobody in view → nothing to observe" in text


def test_the_route_rule_does_not_send_a_guide_to_ready_words():
    """Пример «ты гид: расскажи про каждую точку» у ``route`` вёл гида к готовым словам мимо правила ``tour``."""
    assert "гид" not in _rule("route")
    assert "«расскажи про каждую точку»" in _rule("route")


def test_the_tour_rule_is_in_the_prompt_of_the_personality():
    assert "You lead people who walk behind you" in kn.prompt_rules(kn.AGENTS[0])
    assert "You lead people who walk behind you" not in kn.prompt_rules(kn.TEXT_CHANNEL_AGENT)


# --- план ------------------------------------------------------------------------------------------------------------


def test_the_tour_plan_is_a_valid_chain_within_the_route_limit():
    tools = [TRIP, TURN, kn.APPROACH_TOOL, LOOK, SPEAK]
    checked = validate(tour(), tools)
    assert isinstance(checked, Command), checked
    assert ac.runs_as_chain(checked.actions)
    assert not ac.over_limit(ac.chain_of(checked.actions))


def test_the_code_plan_of_a_tour_names_the_places_without_the_turns():
    """«Еду: столовая, холл.», а не «… Делаю: поездка.»: разворот на точке - часть приезда."""
    plan = ac.code_plan(ac.chain_of(tour().actions))
    assert "Еду: столовая, холл." in plan
    assert "поездка" not in plan and "поворот" not in plan


def test_a_turn_without_trips_is_named_a_turn():
    chain = ac.chain_of(parse({"actions": [turn_around("Поздоровайся с гостями.")]}).actions)
    assert ac.code_plan(chain) == "Делаю: поворот."


def test_a_drive_forward_on_a_route_is_still_named():
    """Вперёд и назад - езда, а не поворот на месте: фраза её называет."""
    forward = {"tool": TURN, "args": {"direction": "вперёд", "distance": 1.0}}
    chain = ac.chain_of(parse({"actions": [trip("кухня"), forward]}).actions)
    assert not ac.turns_in_place(chain.steps[1].call)
    assert ac.code_plan(chain) == "Еду: кухня. Делаю: поездка."


def test_the_summary_of_a_tour_does_not_list_the_turns():
    chain = ac.chain_of(parse({"actions": [trip("столовая"), turn_around(), trip("холл"), turn_around()]}).actions)
    done = [ac.StepOutcome(step, "done") for step in chain.steps]
    assert ac.summary(done) == "Готово. Доехал: столовая, холл."
    failed = done[:3] + [ac.StepOutcome(chain.steps[3], "timeout")]
    assert "поворот" in ac.summary(failed), "не сделанный поворот итог называет"


def test_a_tour_over_the_route_limit_is_a_violation_with_a_hint():
    """Стенд №94 08:08Z: встреча (поездка, разворот, подъезд) и развороты отдельными шагами - 9 шагов."""
    meet = {"tool": kn.APPROACH_TOOL, "args": {}, kn.STOP_BRIEF_FIELD: "Поздоровайся с гостями, позови за собой."}
    cmd = parse({"speech": "Встречаю гостей в холле.", "actions": [
        trip("холл"), turn_around(), meet, trip("столовая"), turn_around(LOOK_AROUND), trip("аудитория 101"),
        turn_around(LOOK_AROUND), trip("холл"), turn_around("Попрощайся с гостями."),
    ]})
    checked = validate(cmd, [TRIP, TURN, kn.APPROACH_TOOL, LOOK, SPEAK])
    assert isinstance(checked, cm.Invalid), checked
    assert kn.VIOLATION_CHAIN_TOO_LONG in [v.reason for v in checked.all]
    hint = cm.HINTS[kn.VIOLATION_CHAIN_TOO_LONG]
    assert f"длиннее {kn.CHAIN_ROUTE_ACTIONS_MAX} действий" in hint and "поручение then этой поездки" in hint
    assert "со всеми местами просьбы" in hint


def test_the_shape_of_the_rule_fits_the_route_limit():
    """Форма из правила с поездкой к месту встречи - в лимите: дела на точках - в пометках поездок."""
    meet = {"tool": kn.APPROACH_TOOL, "args": {}, kn.STOP_BRIEF_FIELD: "Поздоровайся с гостями, позови за собой."}
    cmd = parse({"speech": "Встречаю гостей в холле.", "actions": [
        trip("холл"), turn_around(), meet, trip("столовая", LOOK_AROUND), trip("аудитория 101", LOOK_AROUND),
        trip("холл", "Повернись к гостям, попрощайся."),
    ]})
    checked = validate(cmd, [TRIP, TURN, kn.APPROACH_TOOL, LOOK, SPEAK])
    assert isinstance(checked, Command), checked
    assert ac.runs_as_chain(checked.actions) and not ac.over_limit(ac.chain_of(checked.actions))


def test_the_place_of_a_turn_is_the_trip_before_it():
    chain = ac.chain_of(tour().actions)
    assert stop_place(chain, 3) == "столовая", "разворот после столовой - остановка в столовой"
    assert stop_place(chain, 5) == "холл"
    assert stop_place(chain, 0) == "", "разворот в самом начале - места нет"
    assert stop_place(chain, 2) == "столовая"


# --- вереница --------------------------------------------------------------------------------------------------------


def test_the_stop_after_a_turn_knows_its_place_and_reads_its_notes():
    """После разворота в столовой ход по приезде видит «[приехал: столовая. …]» и читает блокнот столовой."""
    ports = Ports([Answer(tour(), "stub"), words("Здравствуйте! Я ваш гид, идите за мной."),
                   words("Это столовая, здесь обедают."), words("Спасибо, до свидания!")],
                  notes={"столовая": ["Гостям нравится рассказ про пироги."]})

    async def main():
        engine = engine_for(ports)
        await engine.run(Addressed(ORDER, VOICE))
        await asyncio.wait_for(settle(engine), 10.0)

    asyncio.run(main())
    stops = [messages[-1]["content"].splitlines()[-1] for messages, _tools in ports.asked[1:]]
    assert stops[1] == kn.STOP_NOTE.format(place="столовая", brief=LOOK_AROUND)
    assert stops[2].startswith("[приехал: холл.")
    reads = [args["query"] for tool, args, _owner in ports.memory if tool == kn.ROUTE_NOTES_READ_TOOL]
    assert "столовая" in reads and "холл" in reads
    said = [row[1] for row in ports.log if row[0] == "say"]
    assert "Это столовая, здесь обедают." in said
