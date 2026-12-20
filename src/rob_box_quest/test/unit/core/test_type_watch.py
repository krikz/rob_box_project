"""Правило сторожа типов (``core/type_watch.py``, #6302): когда тема молча не идёт из-за версии сообщения."""

from rob_box_quest.core.type_watch import (
    FROM_ROBOT,
    SERVICE,
    TO_ROBOT,
    Endpoint,
    TypeMismatch,
    TypeWatch,
    describe,
    find_mismatch,
    same_type,
)

EVENT = "rob_box_dialog_msgs/msg/SpeechEvent"
OURS = Endpoint(node="/quest_node", type_name=EVENT, type_hash="aa" * 32)
SAME = Endpoint(node="/tts_node", type_name=EVENT, type_hash="aa" * 32)
OTHER_VERSION = Endpoint(node="/tts_node", type_name=EVENT, type_hash="bb" * 32)
OTHER_TYPE = Endpoint(node="/tts_node", type_name="std_msgs/msg/String", type_hash="cc" * 32)


def test_same_name_and_hash_is_the_same_type():
    assert same_type(OURS, SAME)
    assert not same_type(OURS, OTHER_VERSION), "то же имя, другое определение — на Lyrical это другой ключ темы"
    assert not same_type(OURS, OTHER_TYPE)


def test_a_missing_hash_leaves_the_name_to_decide():
    """Граф Humble хеша не отдаёт: там сравниваются только имена типов."""
    humble = Endpoint(node="/tts_node", type_name=EVENT)
    assert same_type(OURS, humble) and same_type(humble, OURS)
    assert same_type(Endpoint("/a", EVENT), Endpoint("/b", EVENT))
    assert not same_type(Endpoint("/a", EVENT), Endpoint("/b", "std_msgs/msg/String"))


def test_no_counterpart_is_not_a_mismatch():
    """Темы просто нет: о молчащем роботе говорят другие индикаторы, сторож типов тут ни при чём."""
    assert find_mismatch("/voice/speech/event", FROM_ROBOT, OURS, []) is None


def test_one_matching_counterpart_is_enough():
    assert find_mismatch("/voice/speech/event", FROM_ROBOT, OURS, [OTHER_VERSION, SAME]) is None


def test_no_matching_counterpart_is_a_mismatch_that_names_the_other_side():
    found = find_mismatch("/voice/speech/event", FROM_ROBOT, OURS, [OTHER_VERSION])
    assert found == TypeMismatch("/voice/speech/event", FROM_ROBOT, OURS, OTHER_VERSION)


def test_the_journal_line_says_who_does_not_hear_whom_and_why():
    version = describe(TypeMismatch("/voice/speech/event", FROM_ROBOT, OURS, OTHER_VERSION))
    assert version == (
        "/voice/speech/event (консоль не слышит робота; rob_box_dialog_msgs/msg/SpeechEvent: "
        "хеш у консоли aaaaaaaaaaaa, у узла /tts_node — bbbbbbbbbbbb)"
    )
    other_type = describe(TypeMismatch("/teleop_heartbeat", TO_ROBOT, OURS, OTHER_TYPE))
    assert other_type == (
        "/teleop_heartbeat (робот не слышит консоль; у консоли rob_box_dialog_msgs/msg/SpeechEvent, "
        "у узла /tts_node — std_msgs/msg/String)"
    )
    service = describe(TypeMismatch("/supervisor/execute", SERVICE, OURS, OTHER_VERSION))
    assert service.startswith("/supervisor/execute (консоль не может вызвать службу; ")


def test_the_watch_reports_only_a_change_of_the_topic_set():
    watch = TypeWatch()
    assert watch.observe([]) is None and watch.topics == ()
    first = TypeMismatch("/voice/speech/event", FROM_ROBOT, OURS, OTHER_VERSION)
    second = TypeMismatch("/teleop_heartbeat", TO_ROBOT, OURS, OTHER_TYPE)

    event = watch.observe([first])
    assert event is not None and event.appeared == (first,) and event.cleared == ()
    assert watch.topics == ("/voice/speech/event",)
    assert watch.observe([first]) is None, "та же беда на следующей сверке — журнал молчит"

    event = watch.observe([second])
    assert event is not None and event.appeared == (second,) and event.cleared == ("/voice/speech/event",)
    assert watch.topics == ("/teleop_heartbeat",)

    event = watch.observe([])
    assert event is not None and event.appeared == () and event.cleared == ("/teleop_heartbeat",)
    assert watch.topics == ()
