"""Путь пения хода Личности до основной модели (#4079, ADR-0158 §2.2; ADR-0148): хост ``TurnEngine(sing=…)``.

Решает ``rob_box_music.source.choose_sing``: маркеры слов (``knowledge.SING_ROUTE_MARKERS`` и слова движка) сужают
кандидатов кодом, голое «спой» — чойсер с перевесом живому. Здесь — то, что знает процесс диалога: здоровье генерации
(``ProviderState`` вида ``music_gen`` на доске провайдеров, его издаёт ``mcp_server``), прошлые реплики человека и
играет ли музыка (их даёт ход), и строка лога для харнесса. Баланса KIE процесс диалога не знает: деньги и лимиты
судит тул генерации (``source.gen_block``) и говорит о них фразой кода. Пакет диалога от ``rob_box_music`` не зависит —
решение уходит ему строкой id кандидата (``live:song``, ``generate:robot_song:V6``; «» — не пение).

Тем же вызовом — путь «правка играющего» (#4029): не пение, музыка играет, реплика правит именно её
(``rob_box_music.track_edit.edit_route``: «сделай бит потяжелее», «Робот, ускорь», «добавь баса» — часть реплики
называет играющее или вся реплика — правка; вопрос — не правка) и другой владелец слов правки не назван
(``knowledge.EDIT_OTHER_OWNER_STEMS``: «читай быстрее» — голос, «иди быстрее» — движение) — id ``edit:<вид>+…``:
форма хода закрывает заказ нового и требует ``edit_music``. Иначе («иди быстрее к двери», «продолжай рассказывать»,
«это тот же трек?») пути нет: ход отвечает как обычно.

Раньше их всех — «чем играть дальше» (#6949): вся реплика — «дальше вживую», «верни готовые», «чередуй»
(``rob_box_music.render_mode.render_route``). Id ``render:<способ>`` — заказ ``edit_music`` собирает код: модель на
«дальше вживую» завела бы второй сет, а «дальше готовые» грамматика читает как пьесу «готовые». Идёт ли сет, говорит
ход (``in_set``): под ним «играй вживую» меняет сет, без него — заказывает музыку. Так же и «следующий трек» под сетом
(``rob_box_music.next_track.next_route``, id ``next:track``): модель обещала переключить и не звала ничего. Сет, который
ждёт конца заказанной песни (``set_break``), — тоже сет: на «следующий трек» посреди неё модель заказала ту же песню ещё
раз, да с платной генерацией, а на «вернись к сету» сказала, что он вернётся сам (26.12). Обе просьбы — один путь.

Третий путь — «заказ пьесы по имени» (#3609): вся реплика — «сыграй калинку» (:func:`.known_piece.named_order`), и пьеса
с этим именем есть в библиотеках робота. Есть ли она, знает процесс музыки: его спрашивает порт ``known``. Id
``play:named`` — форма хода собирает заказ кодом, без модели. Реплика, где просят ещё что-то
(``code_order.asks_more``), и пьеса, которую робот не узнал, идут модели.

Тот же путь у «сыграй X и спой» (#4014, :mod:`.sung_order`), и решается он до пения: слово «спой» увело бы реплику в свой
стишок, а форма пения закрыла бы ``request_music``. Мелодию играет синт, поёт хор по нотам; нот нет — тул так и скажет.
«Включи X и спой» сперва спрашивает библиотеку: включить просят и свет. Каким голосом петь, хор не выбирает: эти слова
просьбы — в строке лога, ``непонятые=[…]``.

И у «спой весну», когда песню с этим названием робот уже пел (:mod:`.own_song`): играет запись, а не свой стишок.
"""

from __future__ import annotations

from typing import Any, Callable, Sequence

from rob_box_dialog.code_order import asks_more
from rob_box_dialog.knowledge import EDIT_OTHER_OWNER_STEMS, PLAY_ROUTE, PROVIDER_USABLE_HEALTH
from rob_box_dialog.words import has_word
from rob_box_music.choice import Chooser
from rob_box_music.next_track import next_route
from rob_box_music.render_mode import render_route
from rob_box_music.source import SingContext, choose_sing
from rob_box_music.track_edit import edit_route

from .known_piece import named_order
from .own_song import SING_VERBS, song_title
from .sung_order import sung_order

#: Вид провайдера генерации музыки на доске (``rob_box_dialog.knowledge.PROVIDER_KINDS``).
GEN_KIND = "music_gen"
#: Id пути «заказ пьесы по имени».
NAMED_ROUTE = f"{PLAY_ROUTE}:named"


def gen_health(states: Sequence[Any]) -> str:
    """Здоровье генерации (``ProviderState.health`` вида ``music_gen``); записи нет — «» (неизвестно: генерация не
    исключается, её проверит тул)."""
    return next((str(s.health) for s in states if getattr(s, "kind", "") == GEN_KIND), "")


#: Метка строк лога пути пения хода Личности (харнесс читает ``🎚️ [source] пение …`` как голосовой путь).
MARK = "🎚️"


def knows_nothing(text: str) -> bool:
    """Процесс без порта к библиотекам музыки: заказ пьесы по имени идёт модели."""
    return False


class SingRouteHost:
    """``(реплика, прошлые реплики, играет ли музыка, назван ли голос реестра, идёт ли сет) -> id пути``: контекст
    процесса диалога → ``choose_sing`` → строка лога
    ``<метка> [source] пение … кандидаты=[…] → <id> (code|chooser:…)``.
    ``states`` — состояния провайдеров (доска ``ProviderStateReporter``), ``chooser`` — тот же выбиратель, что у пути
    музыки (``chooser_from_env``); ``mark`` — метка строки лога: у Личности :data:`MARK`, у чата Telegram — своя
    (:meth:`for_log`, ревью #4153: ход чата не принимается за голосовой путь); ``known`` — порт к библиотекам музыки:
    ``реплика -> назвала ли она пьесу, которую робот знает``; ``live`` — идёт ли вечер вживую
    (``evening.live_evening``, #6949): поёт сам робот, генерация — только названная («сгенерируй песню»); ``waits`` —
    ждёт ли сет конца отдельного заказа (``set_break.set_waits``)."""

    def __init__(
        self, chooser: Chooser, states: Callable[[], Sequence[Any]], log: Callable[[str], Any], mark: str = MARK,
        known: Callable[[str], bool] = knows_nothing, live: Callable[[], bool] = lambda: False,
        waits: Callable[[], bool] = lambda: False,
    ) -> None:
        self._chooser = chooser
        self._states = states
        self._log = log
        self._mark = mark
        self._known = known
        self._live = live
        self._waits = waits

    def for_log(self, mark: str) -> "SingRouteHost":
        """Тот же путь пения (выбиратель, доска провайдеров, порт к музыке, вечер и сет — одни), строки лога — с другой
        меткой: хост чата."""
        return SingRouteHost(self._chooser, self._states, self._log, mark, self._known, self._live, self._waits)

    def __call__(self, text: str, recent: Sequence[str], playing: bool, voiced: bool = False,
                 in_set: bool = False) -> str:
        waits = self._waits()
        in_set = in_set or waits
        skip = next_route(text, in_set, waits)
        if skip:
            what = "сет ждёт конца заказа, зовут обратно" if waits else "идёт сет, просят следующий трек"
            self._log(f"{self._mark} [next] путь хода {skip}: {what}, заказ — кодом")
            return skip
        way = render_route(text, in_set)
        if way:
            what = "сет" if in_set else "музыку"
            self._log(f"{self._mark} [render] путь хода {way}: чем играть {what} дальше, заказ — кодом")
            return way
        if self._sung_by_name(text, voiced):
            return NAMED_ROUTE
        health, live = gen_health(self._states()), self._live()
        gen_ok = not live and (not health or health in PROVIDER_USABLE_HEALTH)
        route = choose_sing(text, SingContext(tuple(recent), playing, gen_ok, health, voiced), self._chooser)
        if route.id:
            why = f"{' голос назван' if voiced else ''}{' вечер вживую' if live else ''}"
            self._log(f"{self._mark} {route.line()}{why}")
            return route.id
        edit = "" if has_word(text, EDIT_OTHER_OWNER_STEMS) else edit_route(text, playing)
        if edit:
            self._log(
                f"{self._mark} [edit] путь хода {edit}: играет музыка, реплика её правит — новый трек не заказываем"
            )
            return edit
        return self._named_piece(text)

    def _sung_piece(self, text: str) -> bool:
        """«Сыграй X и спой» — заказ пьесы: вещь названа или её знает библиотека, и больше ничего не просят."""
        piece = sung_order(text)
        if piece is None or asks_more(text) or not (piece.sure or self._known(piece.order)):
            return False
        missed = f"; непонятые={[piece.voice]}: голоса хор не меняет" if piece.voice else ""
        self._log(
            f"{self._mark} [named] путь хода {NAMED_ROUTE}: «{piece.name}» просят сыграть и спеть, заказ — кодом{missed}"
        )
        return True

    def _sung_by_name(self, text: str, voiced: bool) -> bool:
        """Спеть просят названную вещь, и поёт её хор; голос реестра («голосом Алисы») — живое пение."""
        return not voiced and (self._sung_piece(text) or self._own_song(text))

    def _own_song(self, text: str) -> bool:
        """«Спой весну» — песню с этим названием робот уже пел, и просят только её. «Включи …» — :meth:`_named_piece`."""
        title = song_title(text, SING_VERBS)
        if not title or asks_more(text) or not self._known(text):
            return False
        self._log(f"{self._mark} [named] путь хода {NAMED_ROUTE}: «{title}» — робот знает, заказ — кодом")
        return True

    def _named_piece(self, text: str) -> str:
        """Путь ``play:named``: реплика назвала пьесу, и робот её знает; иначе — «», выбирает модель."""
        order = named_order(text)
        if order is None or asks_more(text) or not self._known(text):
            return ""
        self._log(f"{self._mark} [named] путь хода {NAMED_ROUTE}: пьесу «{order.name}» робот знает, заказ — кодом")
        return NAMED_ROUTE


__all__ = ["GEN_KIND", "MARK", "NAMED_ROUTE", "SingRouteHost", "gen_health", "knows_nothing"]
