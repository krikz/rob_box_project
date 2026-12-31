"""Guards of the procedural LED face (ADR-0150 §5.5, PR-3a #3689).

Кадры лица больше не запекаются в PNG: ``face_node`` рисует сцены
``rob_box_animations.face`` в реальном времени. Этот тест держит то, что
композитор ros2leds и драйвер примут без молчаливых потерь, и то, что
лицо не разъедется после правки генератора:

* каждая сцена рисует все пять логических групп нужного размера, уровни
  арта 0..25 (драйвер на brightness 25 показывает ровно их);
* детерминизм: кадр t=1.0 и весь проход сцены при seed по умолчанию —
  байт в байт (дайджесты ниже; переход из лаборатории проверен против
  старого офлайн-рендера, raw — в PR #3689);
* бюджет тока: светящаяся часть любой сцены при brightness 25 ≤ 1 А;
* раскладка панель лица -> группа и тест-кадр сторон (A27);
* словарь v1 (``KNOWN_ANIMATIONS``, тул ``play_animation``) — всё рисуется.
"""

from __future__ import annotations

import ast
import hashlib
import sys
from pathlib import Path

import pytest
import yaml

from tests.unit.core_source import core_source

np = pytest.importorskip("numpy")

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "src" / "rob_box_animations"))
sys.path.insert(0, str(REPO_ROOT / "src" / "ros2leds" / "led_matrix_effects"))  # эффекты лица (ros2leds)

from rob_box_animations.face import states as S  # noqa: E402
from rob_box_animations.face.face import IDLE_MA, SCENE_LIT_LIMIT_MA, frame_ma, to_wire  # noqa: E402
from rob_box_animations.face.layout import GROUP_OF, GROUP_SIZE  # noqa: E402
from rob_box_animations.face.scene import FaceContext, Scene, clip  # noqa: E402
from rob_box_animations.face.sides import GLYPHS, MARKS, sides_frame  # noqa: E402

COMPOSITOR = REPO_ROOT / "docker" / "vision" / "config" / "led_matrix" / "led_matrix_compositor.yaml"
ORDER = ("eye_l", "eye_r", "mouth", "rear_l", "rear_r")

GOLDEN = {  # name: (sha1 frame t=1.0 seed default, sha1 whole pass)
    'idle_stare': ('2218ddaf40a02db050a1d4051b7872853d5f30c1', '7257ba244ade169a8439e18338a4b5e1734d060c'),
    'idle_bored': ('3729ea489d7e544df0a67ebb9f7325a709a6de6c', '50d33948470c43dabf8b2f1bd1ee08abbff5613a'),
    'listening': ('c1ef23feb8b63ac0b830638b05e6eab7addf039d', 'e6c3c5388313529c4fd055b6fa84cb7f53e15640'),
    'thinking_teeth': ('4a31199473108aa81752c124873e91fd74385b83', '7a15b06f4d16909c51ae1fdd4c6b4c42680d75e0'),
    'thinking_orbit': ('6e4779234325cb19e3561e41788baa0f43a65aa0', 'eb078e93901090fdd74bd89675c3d244b3edc610'),
    'talk': ('a052fbe505f397d6c057d1708fa7d367717e2b1c', 'bbaa4b062b2c74d71291a4e941f5cc5d56829afe'),
    'talk_happy': ('18f42327a0ec6a41b20d1f4ff64fa687e854f87a', 'c15523e9c6f978cf1b5897b8cee7afc3cb40ade8'),
    'happy': ('92d5766624c86c5428204865958423a622080253', '979d96d6361ac1c8f15b14a1d1e975ed234f2998'),
    'in_love': ('16d07f37795ae0fe0935ba9bcabf8106f490cdaf', 'd4f6d6df21ab2686383386f55b905de555d62722'),
    'blooming': ('47b9739906d68bb4cb5ac6ecb2f59fa99e6eeb03', 'f05c9cdda91cbccad32a9c87007ad796b2e67294'),
    'wink': ('36fd4dd8ce611ccaf3a332f478733141c8855f47', 'c8967e287f6dda088fbdadd10809f81db6cfe24c'),
    'sad': ('0dc6d12991e4ee7e5d6b2bc2eeeb22c0b1c1d304', 'e39cc208ddd7d908ac4c9b268ca2885610036784'),
    'crying': ('18aea0755cbc7a84551444ddd91cddd02d4b7248', '178fd0f7f801909cf2507ce06ee22cc3e8f3215f'),
    'angry': ('2bf0f53253dcd4ba7dd98092f23da4a611af11f3', '8497e5c47d866bc6ddb90dfb7c514d1a3fb3deea'),
    'surprised': ('1ec7cbf38fef45a757ca9504b9381f4ae7cf4bb9', '7c5cbdb4b395e0ce97e0aa2a7afc2e7d1873e193'),
    'hypnotoad': ('b45cfbfafe132c83447c0a39488b688890f4408d', '45a6ef001c67bd508d667368401d7a6774e872c2'),
    'victory': ('d1ff7539c7bfe286efe76e4ad9515263c41e909a', '3f0d0e000d49cfbd619ddb506fdf4bb12ab56744'),
    'music_groove': ('7fc6a1603f2f03021f09cd77f08974bdaeec5068', '1b3a190817bcbf89dd14df93fc68bc43ff15ee6d'),
    'music_shades': ('7bc1b17d986b4703075df94afa7e5dfb44f4fed6', '82b405ebdcee85c8cbd6786e563a0cdf33d2542f'),
    'music_vibe': ('9788579f0d92b0e9db589b03306bc0e4420f2ddc', '76074005473f88c8d3be030814909e08c5640283'),
    'police_lights': ('ea03620d7d5c621b5971757b65263cb407d7d0e4', 'a963673f67963ddc94fc93879c876db70a6dd923'),
    'fire_truck': ('f1d7e9c6d208e184ba3dffd2e981f83631f04610', '8dec6201f0a2c57b8cee2b299fa1b82ca37ebc92'),
    'ambulance': ('d847d21f25104f5c2f99728c47a94fd20d2cf03b', '1c441742bb1936ea3edacd63fef1c248dbf104f3'),
    'road_service': ('f1603814ef4b64ea5f33c76eacfe492f63c718bb', '661f311ab1c4072dcf5f5fa37fe24e949c12e2c0'),
    'roadworks_beacon': ('8df36d5149844f1db965b259768481936781cc2e', 'f53d7ccc3923fc70f2501664590d2d84eb5a39ad'),
    'turn_left': ('ad9944c6f0bd42e75152f1f1b9ed9dea6a62cbe1', 'ca0ed5da8965ff57567ebc7a3b3f370d9a71c70b'),
    'turn_right': ('34c7663631f942773177b9aa878579c02993eac0', '8a605642436f565b1e4acf23691e7e347612c61e'),
    'brake': ('6e0fb340e6d8e837d39e690517d583fafdd20f47', 'ba161f3d3f2af9d2b1343e3b83ac4ae79be5d7c1'),
    'accelerating': ('8b865ffdc07139a981104c36c8add3846d592e8d', 'e3530cc5641b8c3b91a9fce66c7ba093bb7afef2'),
    'sleep': ('94420f73d0c91695280f03d7f650fcb9debd308e', 'c86b700a86cf701224e3285f05b6eb8c22863ba8'),
    'sleepy': ('124b6fc8e0732bf03cec6cb3171b086a070aaeb2', 'f6c125795841e2d14cc02061771675caf7523459'),
    'taped_mouth': ('6cf879a46fcb10df2823d421fb9ee2f4309df2fb', '16d9361eec952a37e0042a61e508abfb3ca996a5'),
    'wakeup': ('697c0c0a48cd3b22891c31b752cc607b6facabca', 'e8c98d5079fc04fda68bdb6a082c601f7723ebd6'),
    'error': ('534f4d610dee7328115e24a8939300d0c50ab393', '6fdafd195698af529774e38a0ccb039e3ea22eb7'),
    'low_battery': ('15d05d59a475029ac422d5bbb34d3ab47891741c', '052d45720d9330d6b299d194c430ed72fdd673bd'),
    'charging': ('0f0aad34d5542b660f45e17bb5fc53ebcd2cd491', '4213466c7cc8fd861bee03ff8352c99798dbdcf9'),
    'new_year_eve': ('ef4d3f872121a6dc16daf5c40cf6ae15ddfc2f58', 'fde43b8eceadbf9266809eb0f245fa18edcad7de'),
}


def wire_bytes(f) -> bytes:
    p = f.panels()
    return b"".join(to_wire(p[k]).tobytes() for k in ORDER)


def test_every_scene_has_a_golden():
    assert set(GOLDEN) == set(S.SCENES)


@pytest.mark.parametrize("name", sorted(S.SCENES))
def test_scene_draws_every_group_in_size_and_levels(name):
    scene = Scene(S.SCENES[name])
    for i in range(0, int(S.SCENES[name].period * 25), 5):
        f = scene.frame(i / 25, FaceContext(mouth_level=0.7, gaze_deg=-30.0, bpm=128.0, beat_phase=i / 10))
        for panel, arr in f.panels().items():
            w, h = GROUP_SIZE[GROUP_OF[panel]]
            assert arr.shape == (h, w, 3), (name, panel, arr.shape)
            assert float(arr.min()) >= 0.0, (name, panel)
            # на ленте — уровни 0..25 (арт пожарной во рту доходит до 25.3, to_wire режет)
            assert int((to_wire(arr).astype(int) * 25 // 255).max()) <= 25, (name, panel)


@pytest.mark.parametrize("name", sorted(S.SCENES))
def test_scene_is_deterministic_byte_for_byte(name):
    t1, whole = GOLDEN[name]
    scene = Scene(S.SCENES[name])
    for i in range(26):
        f = scene.frame(i / 25)
    assert hashlib.sha1(wire_bytes(f)).hexdigest() == t1
    assert hashlib.sha1(b"".join(wire_bytes(f) for f in clip(S.SCENES[name]))).hexdigest() == whole


@pytest.mark.parametrize("name", sorted(S.SCENES))
def test_scene_lit_current_stays_under_one_amp(name):
    scene = Scene(S.SCENES[name])
    lit = max(frame_ma(scene.frame(i / 25)) - IDLE_MA for i in range(int(S.SCENES[name].period * 25)))
    assert lit <= SCENE_LIT_LIMIT_MA, f"{name}: {lit:.0f} mA lit at brightness 25"


def test_hypnotoad_warps_both_pupils_independently():
    spec = S.SCENES["hypnotoad"]
    frames = clip(spec)
    for side in ("eye_l", "eye_r"):
        eyes = np.array([to_wire(getattr(f, side)) for f in frames])
        assert not eyes[:, 3:5, 3:5].any()  # dark centre, no blink
        pupils = (eyes == 0).all(axis=-1)
        assert len({mask.tobytes() for mask in pupils}) > 10
    assert any(not np.array_equal(f.eye_l, f.eye_r) for f in frames)
    assert wire_bytes(Scene(spec).raw(spec.period)) == wire_bytes(frames[0])


def test_hypnotoad_lips_flutter_and_close_between_bursts():
    mouths = np.array([to_wire(f.mouth) for f in clip(S.SCENES["hypnotoad"])])
    centre = mouths[:, :, 12].any(axis=-1)
    opened = ~centre[:, 2]
    assert np.all(centre[opened, 0] & centre[opened, 4])
    assert np.count_nonzero(opened & ~np.roll(opened, 1)) >= 12
    assert np.flatnonzero(centre[:, 0])[0] < np.flatnonzero(centre[:, 4])[0]
    assert any(not pause.any() for pause in np.lib.stride_tricks.sliding_window_view(opened, 10))


def test_hypnotoad_rainbow_flows_outwards_across_both_lips():
    frames = clip(S.SCENES["hypnotoad"], T=2.0)  # one colour cycle
    mouths = np.array([to_wire(f.mouth) for f in frames])
    assert np.array_equal(mouths, mouths[:, :, ::-1])
    # Sum over the lip motion. Blue reaches the centre before the corners.
    rgb = mouths[:, :, [14, 21]].astype(int).sum(axis=1)
    assert (rgb.max(axis=0) > 0).all()
    blue = rgb[:, :, 2] - rgb[:, :, 0] - rgb[:, :, 1]
    assert blue[:, 0].argmax() < blue[:, 1].argmax()


def test_wire_level_survives_driver_brightness():
    levels = np.arange(26, dtype=float)
    assert ((to_wire(levels).astype(int) * 25 // 255) == levels).all()


def test_layout_table_is_pinned_and_matches_the_compositor():
    assert GROUP_OF == {
        "eye_l": "wheel_front_right",   # левая фара робота у зрителя справа
        "eye_r": "wheel_front_left",
        "mouth": "main_display",
        "rear_l": "wheel_rear_left",
        "rear_r": "wheel_rear_right",
    }
    cfg = yaml.safe_load(COMPOSITOR.read_text(encoding="utf-8"))["led_matrix_compositor"]["ros__parameters"]
    panels = cfg["physical_panels"]
    for g in cfg["logical_groups"]:
        cols, rows = g["arrangement"]
        idx = g["physical_indices"]
        w, h = panels[idx[0]]["width"] * cols, panels[idx[0]]["height"] * rows
        assert GROUP_SIZE[g["name"]] == (w, h), g["name"]


def test_side_frame_marks_every_board():
    f = sides_frame()
    panel_of = {group: panel for panel, group in GROUP_OF.items()}
    for group, (side, num) in MARKS.items():
        arr = getattr(f, panel_of[group])
        lit = arr.sum(axis=2) > 0
        want = np.zeros((8, 8), bool)
        for x0, glyph in ((0, GLYPHS[side]), (4, GLYPHS[num])):
            for y, row in enumerate(glyph):
                for x, ch in enumerate(row):
                    want[1 + y, x0 + x] = ch == "#"
        assert (lit == want).all(), group
    # стрелка во рту смотрит вправо (к левой фаре робота): остриё у правого края
    mouth = f.mouth.sum(axis=2) > 0
    assert mouth[2, 22] and not mouth[2, 24] and mouth[0, 19] and not mouth[0, 0]


def _known_animations():
    """Словарь тула ``play_animation`` - один источник ``rob_box_dialog.knowledge.KNOWN_ANIMATIONS`` (#4103; тулы
    берут его через ``rob_box_mcp_tools.animations``). Литерал читается без импорта пакета; файл - из пакета ядра
    по пину (#4932), без пакета - из копии в чекауте."""
    path = core_source("src/rob_box_dialog/rob_box_dialog/knowledge.py")
    for node in ast.parse(path.read_text(encoding="utf-8")).body:
        if isinstance(node, ast.AnnAssign) and getattr(node.target, "id", "") == "KNOWN_ANIMATIONS":
            return ast.literal_eval(node.value)
    raise AssertionError(f"KNOWN_ANIMATIONS не найден в {path}")


def test_v1_vocabulary_resolves_to_scenes():
    """Каждое имя, которое тул ``play_animation`` предлагает LLM, лицо рисует."""
    missing = [n for n in _known_animations() if S.resolve(n) is None]
    assert not missing, missing
    assert S.resolve("talking") == "talk"
    assert S.resolve("thinking", thinking="thinking_orbit") == "thinking_orbit"
    assert S.resolve("no_such_scene") is None
