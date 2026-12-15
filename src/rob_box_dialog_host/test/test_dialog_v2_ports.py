import asyncio
from types import SimpleNamespace

from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import ToolCall
from rob_box_dialog.session import Session
from rob_box_dialog_host.dialog_v2_ports import V2Ports


class _Performer:
    def __init__(self):
        self.answers = []

    def answer(self, yes):
        self.answers.append(yes)
        return True


def test_answer_perform_forwards_the_answer_to_its_owner():
    performer = _Performer()
    ports = V2Ports(None, None, None, None, performer=lambda: performer)

    assert ports.answer_perform(True) is True
    assert performer.answers == [True]


class _SingleProvider:
    """Один провайдер без цепочки: ``answered_by`` нет, имя — на самом провайдере (колонка, #29)."""

    name = "deepseek"


def test_lone_provider_is_named_by_its_own_name_not_left_blank():
    """Один провайдер — не цепочка, ``answered_by`` он не ставит. Имя берётся с провайдера, как у успешного ответа,
    иначе фраза отказа врёт «долго думаю» (``understand.timeout`` выбирается только при пустом имени)."""
    ports = V2Ports(None, _SingleProvider(), None, None)

    assert ports.provider() == "deepseek"


def test_wrapper_name_is_not_a_provider_name():
    """``health-aware-fallback`` — имя обёртки, одно на всех: человеку оно ничего не говорит."""

    class _Wrapper:
        name = "health-aware-fallback"

    assert V2Ports(None, _Wrapper(), None, None).provider() == ""


class _Driving:
    """Тулы робота, у которых поездка едет, пока тест её не отпустит."""

    def __init__(self):
        self.arrived = asyncio.Event()

    async def execute(self, call):
        await self.arrived.wait()
        return SimpleNamespace(data={"outcome": "succeeded", "arrival": kn.NAV_ARRIVED}, is_error=False, content="")


def test_ports_name_the_trip_on_the_way_until_the_tool_answers(monkeypatch):
    """Порт «в пути» (rob_box_project#5524): по нему ход открывает модели стоп поездки и пишет в снимок, куда робот
    едет. Источник - исполнитель этих же портов: тул поездки ещё не ответил."""
    monkeypatch.setattr(kn, "TRIP_START_WINDOW_S", 0.03)

    async def scenario():
        tools = _Driving()
        ports = V2Ports(None, None, None, tools)
        at_rest = ports.trips_in_flight()
        trip = ToolCall("navigate_to_waypoint", {"waypoint": "кухня"})
        [promise] = await ports.execute([trip], Session("personality").snapshot, "t1")
        on_the_way = ports.trips_in_flight()
        tools.arrived.set()
        for _ in range(200):
            if not ports.trips_in_flight():
                break
            await asyncio.sleep(0.005)
        return at_rest, promise, on_the_way, ports.trips_in_flight()

    at_rest, promise, on_the_way, arrived = asyncio.run(scenario())
    assert at_rest == () and arrived == ()
    assert promise.status == "pending"
    assert [(request.tool, dict(request.args)) for request in on_the_way] == [("navigate_to_waypoint", {"waypoint": "кухня"})]
