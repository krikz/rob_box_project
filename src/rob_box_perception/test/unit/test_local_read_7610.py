"""Надписи без облака: буквы из ответа сети, словарь, строки на кадре, строки одной таблички (#7610, п. 4)."""

import math

import pytest

from rob_box_perception import local_letters, local_read
from rob_box_perception.local_letters import Letters, Speller, WordList, tidy

np = pytest.importorskip("numpy")
cv2 = pytest.importorskip("cv2")

SIGNS = list("ABCEHKMOPTXabcehkmoptx0123456789.-:№АБВГДЕЖЗИЙКЛМНОПРСТУФХЦЧШЩЬЫЭЮЯабвгдежзийклмнопрстуфхцчшщьыэюя")
EMPTY = 0


def _odds(*columns):
    """Ответ сети: столбец - ``{знак: вероятность}``, остальное - «пусто»; между буквами - пустые столбцы."""
    places = {sign: index + 1 for index, sign in enumerate(SIGNS)}
    places[" "] = len(SIGNS) + 1
    answer = np.zeros((len(columns), len(SIGNS) + 2), dtype=np.float32)
    for row, column in zip(answer, columns):
        for sign, odds in column.items():
            row[places[sign]] = odds
        row[EMPTY] = 1.0 - row.sum()
    return answer


def _line(text, sure=0.95, **doubts):
    """Строка ``text`` с пустым столбцом после каждой буквы; ``doubts`` - ``b3={"б": 0.4}``: столбец буквы номер 3."""
    columns = []
    for index, sign in enumerate(text):
        columns += [doubts.get(f"b{index}", {sign: sure}), {}]
    return _odds(*columns)


def _speller(*words):
    return Speller(Letters(SIGNS), WordList.of(words))


@pytest.mark.unit
def test_the_looks_of_one_letter_are_added_up():
    """«О» русская, латинская, строчная и ноль: каждая - понемногу, вместе - уверенно. Иначе взяла бы верх «С»."""
    written = Letters(SIGNS)
    answer = _odds({"О": 0.2, "O": 0.15, "о": 0.1, "o": 0.1, "0": 0.1, "С": 0.3})
    [letter] = written.best(answer, written.odds(answer))
    assert letter.sign == "О" and letter.sure == pytest.approx(0.65, abs=0.01)


@pytest.mark.unit
def test_the_look_may_change_in_the_middle_of_a_letter():
    written = Letters(SIGNS)
    answer = _odds({"О": 0.9}, {"O": 0.9}, {}, {"О": 0.9})
    assert len(written.best(answer, written.odds(answer))) == 2, "столбцы одной буквы, пусто, вторая буква"


@pytest.mark.unit
def test_an_alphabet_of_another_model_is_an_error():
    with pytest.raises(ValueError, match="алфавит"):
        Letters(SIGNS).odds(np.zeros((1, 5), dtype=np.float32))


@pytest.mark.unit
def test_an_unsure_letter_is_a_question_mark():
    text, sure = _speller().spell(_line("Склад", b2={"л": 0.5, "п": 0.4}))
    assert text == "Ск?ад" and sure == pytest.approx(0.8)


@pytest.mark.unit
@pytest.mark.parametrize(
    "line, words, said",
    [
        (_line("РАВОТА", b2={"В": 0.6, "Б": 0.35}), ["работа"], "РАБОТА"),
        (_line("Питания", b0={"Н": 0.5, "П": 0.45}), ["питания"], "Питания"),
        (_line("РАВОТА", b2={"В": 0.9, "Б": 0.05}), ["работа"], "РАВОТА"),  # сеть уверена: может, так и написано
        (_line("Склад", b2={"л": 0.5, "п": 0.4}), ["склад"], "Склад"),  # слово известно - сомнение снято
        (_line("Фуров", b0={"Ф": 0.9, "Г": 0.08}), ["гуров"], "Фуров"),
        (_line("Этаж3"), ["этаж"], "Этаж 3"),
        (_line("Корпус12"), ["корпус"], "Корпус 12"),
        (_line("4К"), ["к"], "4К"),
    ],
)
def test_the_word_list_settles_close_calls(line, words, said):
    text, sure = _speller(*words).spell(line)
    assert text == said and sure >= local_read.SURE_LINE


@pytest.mark.unit
def test_a_lost_letter_comes_back_from_the_list():
    """«АДРЕС» без «Р»: столбец «пусто» чуть вероятнее буквы."""
    columns = [{"а": 0.9}, {}, {"д": 0.9}, {"р": 0.45}, {"е": 0.9}, {}, {"с": 0.9}]
    assert _speller().spell(_odds(*columns))[0] == "адес"
    assert _speller("адрес").spell(_odds(*columns))[0] == "адрес"


@pytest.mark.unit
def test_no_letters_is_no_text():
    assert _speller().spell(_odds({}, {".": 0.9}, {})) == ("", 0.0)


@pytest.mark.unit
def test_words_come_from_the_file(tmp_path):
    (tmp_path / "russian.txt").write_bytes("ёлка\nЗабор\nпо-русски\n".encode("cp1251"))
    words = WordList.from_file(tmp_path / "russian.txt")
    known = ["".join(map(local_letters.face_of, word)) in words for word in ("елка", "ЗАБОР", "онлайн", "абракадабра")]
    assert known == [True, True, True, False]


@pytest.mark.unit
@pytest.mark.parametrize(
    "read, said",
    [
        ("MAME", "МАМЕ"),
        ("OСТAВb", "ОСТАВЬ"),
        ("кОнтеЙнер", "контейнер"),
        ("ВА3А", "ВАЗА"),
        ("194О!", "1940!"),
        ("ПН-ПТ с 9-О0 до 18-О0", "ПН-ПТ с 9-00 до 18-00"),
        ("ЩР-3", "ЩР-3"),
        ("4К", "4К"),
        ("каб. 3О4", "каб. 304"),
        ("Винты МЗх12", "Винты М3х12"),
        ("Касса N2", "Касса № 2"),
        ("Инв. No 0417-Б", "Инв. № 0417-Б"),
        ("Wi-Fi: гость", "Wi-Fi: гость"),
        ("TVK6", "TVK6"),
        ("кВт", "кВт"),
    ],
)
def test_words_are_tidy(read, said):
    assert tidy(read, russian=True) == said


@pytest.mark.unit
def test_a_word_of_twins_follows_its_neighbours():
    assert tidy("ТОР", russian=False) == "TOP" and tidy("TOP", russian=True) == "ТОР"


def _heat(*rows, size=(736, 1280)):
    """Карта вероятностей: строки ``(x, y, ширина, высота, наклон)``."""
    heat = np.zeros(size, dtype=np.float32)
    for x, y, width, height, angle in rows:
        cv2.fillPoly(heat, [cv2.boxPoints(((x, y), (width, height), angle)).astype(np.int32)], 0.9)
    return heat


@pytest.mark.unit
def test_lines_keep_their_place_size_and_tilt():
    [line] = local_read.lines_at(_heat((640, 300, 400, 20, 12)), 1280, 736)
    assert line.centre == pytest.approx((640, 300), abs=2) and line.angle == pytest.approx(12, abs=1)
    grown = 400 * 20 * local_read.FIND_WIDEN / 420
    assert (line.width, line.height) == pytest.approx((400 + grown, 20 + grown), abs=4)


@pytest.mark.unit
def test_the_map_is_stretched_back_to_the_frame():
    [line] = local_read.lines_at(_heat((320, 184, 200, 20, 0), size=(368, 640)), 1280, 736)
    assert line.centre == pytest.approx((640, 368), abs=3)


@pytest.mark.unit
def test_small_and_doubtful_lines_are_not_read():
    faint = _heat((300, 300, 200, 20, 0)) * 0.5
    assert local_read.lines_at(faint, 1280, 736) == []
    assert local_read.lines_at(_heat((300, 300, 60, 4, 0)), 1280, 736) == [], "такие буквы робот читает наугад"


@pytest.mark.unit
def test_a_crowded_frame_gives_its_largest_lines():
    rows = [(200 + 400 * (index % 3), 20 + 40 * (index // 3), 200, 9 + index % 4, 0) for index in range(48)]
    lines = local_read.lines_at(_heat(*rows), 1280, 736)
    assert len(lines) == local_read.LINES_MAX
    assert lines == sorted(lines, key=lambda line: -line.height)


@pytest.mark.unit
def test_a_tilted_line_is_cut_straight():
    """Наклонная белая строка на чёрном: вырезанная - белая целиком."""
    frame = np.zeros((720, 1280, 3), np.uint8)
    cv2.fillPoly(frame, [cv2.boxPoints(((600, 400), (300, 60), -20)).astype(np.int32)], (255, 255, 255))
    picture = local_read.cut(frame, local_read.Line((600.0, 400.0), 280.0, 44.0, -20.0))
    assert picture.shape == (44, 280, 3) and picture.min() > 200


@pytest.mark.unit
def test_a_line_written_downwards_is_laid_on_its_side():
    picture = local_read.cut(np.zeros((720, 1280, 3), np.uint8), local_read.Line((600.0, 300.0), 30.0, 200.0, 0.0))
    assert picture.shape == (30, 200, 3)


@pytest.mark.unit
def test_every_line_is_given_in_one_height():
    assert local_read.for_reading(np.zeros((24, 60, 3), np.uint8)).shape == (1, 3, 48, 320), "короткую дополняем полем"
    assert local_read.for_reading(np.zeros((24, 600, 3), np.uint8)).shape == (1, 3, 48, 1200)


def _written(text, x, y, width=300.0, height=30.0, angle=0.0):
    return local_read.Line((float(x), float(y)), width, height, angle, text)


@pytest.mark.unit
def test_lines_of_one_plate_are_one_sign():
    lines = [
        _written("обед 13:00", 400, 260, 200.0),
        _written("СКЛАД", 1000, 300, 200.0, 60.0),
        _written("пн-пт", 300, 215, 90.0),
        _written("9:00-18:00", 420, 216, 130.0),
        _written("Режим работы", 380, 170),
    ]
    signs = local_read.signs_of(lines, 1280, 720)
    assert [sign["text"] for sign in signs] == ["СКЛАД", "Режим работы пн-пт 9:00-18:00 обед 13:00"]
    assert signs[1]["box"] == pytest.approx([230 / 1280, 155 / 720, 530 / 1280, 275 / 720], abs=0.001)
    assert all(sign["place"] == "" for sign in signs)


@pytest.mark.unit
@pytest.mark.parametrize(
    "other",
    [
        _written("дверь", 400, 400),  # далеко внизу
        _written("дверь", 400, 325, 300.0, 200.0),  # буквы в семь раз крупнее
        _written("дверь", 400, 236, angle=25.0),  # висит под другим углом
        _written("дверь", 900, 200),  # рядом, но не вплотную
    ],
)
def test_neighbours_are_other_signs(other):
    assert len(local_read.signs_of([_written("Склад", 400, 200), other], 1280, 720)) == 2


@pytest.mark.unit
def test_a_number_and_its_caption_are_one_sign():
    """Номер кабинета вчетверо крупнее подписи под ним; в «ЭТАЖ   1» между словом и цифрой - просвет."""
    door = [_written("201", 400, 200, 200.0, 120.0), _written("АУДИТОРИЯ", 400, 285, 200.0)]
    floor = [_written("ЭТАЖ", 900, 500, 200.0, 60.0), _written("1", 1095, 500, 40.0, 60.0)]
    signs = local_read.signs_of([*door, *floor], 1280, 720)
    assert [sign["text"] for sign in signs] == ["201 АУДИТОРИЯ", "ЭТАЖ 1"]
    assert signs[0]["letter"] == pytest.approx(60 / 720, abs=0.001), "высота самой крупной буквы"


@pytest.mark.unit
def test_a_tilted_plate_is_read_from_top_to_bottom():
    """Табличка висит под 20°: вторая строка левее и ниже первой, третья - ещё."""
    turn = math.radians(20)
    lines = [
        _written(word, 640 - 45 * step * math.sin(turn), 300 + 45 * step * math.cos(turn), angle=20.0)
        for step, word in enumerate(["Посторонним", "вход", "воспрещён"])
    ]
    [sign] = local_read.signs_of(lines[::-1], 1280, 720)
    assert sign["text"] == "Посторонним вход воспрещён"


@pytest.mark.unit
def test_the_frame_becomes_signs():
    """Кадр целиком: «сеть» находит светлые полосы и «читает» их по яркости."""
    frame = np.zeros((720, 1280, 3), np.uint8)
    cv2.rectangle(frame, (400, 200), (700, 240), (200, 200, 200), -1)
    cv2.rectangle(frame, (400, 260), (700, 300), (120, 120, 120), -1)
    cv2.rectangle(frame, (900, 600), (1000, 640), (60, 60, 60), -1)
    blurry = _line("Склад", b0={"С": 0.5, "О": 0.4}, b2={"л": 0.5, "п": 0.4})
    answers = {200: _line("Отдел"), 120: _line("кадров"), 60: blurry}

    def find(blob):
        return (blob[0, 0] > -0.9).astype(np.float32)[None, None]

    def read(blob):
        shade = (float(blob[0, 0, 24, 40]) * 0.5 + 0.5) * 255
        return answers[min(answers, key=lambda level: abs(level - shade))][None]

    signs = local_read.LocalReader(find, read, _speller())(frame)
    assert [sign["text"] for sign in signs] == ["Отдел кадров"], "в «Ск?ад» без двух букв уверенности нет - молчим"


@pytest.mark.unit
def test_without_the_models_it_says_so(tmp_path):
    said = []
    reader = local_read.OnDemand(tmp_path, log=said.append)
    assert not reader.ready and "find.onnx" in reader.about
    assert reader(np.zeros((720, 1280, 3), np.uint8)) is None and said == []


@pytest.mark.unit
def test_the_models_are_opened_once(tmp_path, monkeypatch):
    for name in (local_read.FIND_MODEL, local_read.READ_MODEL):
        (tmp_path / name).touch()
    opened = []
    monkeypatch.setattr(local_read, "reader_from", lambda folder: opened.append(folder) or (lambda rgb: []))
    reader = local_read.OnDemand(tmp_path, log=lambda line: None)
    assert reader.ready and opened == [], "пока не спросили, память не занимаем"
    assert reader(None) == [] and reader(None) == [] and opened == [tmp_path]
