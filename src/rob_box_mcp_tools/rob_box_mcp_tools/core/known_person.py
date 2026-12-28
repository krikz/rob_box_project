"""Кого из знакомых назвал человек: «подъедь к Степанычу», «найди Саню» - чистое ядро без ROS (ADR-0182).

Отдельно от ``tools/people``: тот нужен и тулу памяти («забудь меня»), а память грузит консоль без остального пакета тулов."""

from __future__ import annotations

from typing import Sequence

from rob_box_dialog.person_names import is_name, same_person

from .. import waypoint_names


def named(said: str, labels: Sequence[str]) -> waypoint_names.Match:
    """Знакомый из ``labels``. Сначала - по форме слова, как точка карты: «Маше», «Седому усачу». Не вышло - как зовут людей: «Степаныча» -
    «Степан Степанович», «Сане» - «Александр» (``person_names``: тот же разбор, что у «когда встретишь Степаныча…»). Подошли несколько -
    не выбран никто, а в ``candidates`` все они. По форме слова «Марио» - это «Мария», поэтому имя из словаря имён сверяет только второй
    разбор."""
    match = waypoint_names.resolve(said, [label for label in labels if same_person(said, label) or not is_name(label)])
    if match.name is not None or match.candidates:
        return match
    same = tuple(label for label in labels if same_person(said, label))
    return waypoint_names.Match(same[0]) if len(same) == 1 else waypoint_names.Match(None, same)
