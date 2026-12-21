"""YAML узлов робота ↔ ``declare_parameter`` (сторож #1004) и значения YAML ↔ константы кода.

Issue #1004: вложенные секции ``<node>:`` в общем YAML давали dotted-имена, которые узлы не читали, — весь конфиг молча
игнорировался (rclpy отбрасывает необъявленные ключи без ошибки). С ADR-0004 у каждого узла свой ``<узел>.yaml``; здесь
стережётся инвариант: каждый ключ YAML узла объявлен этим узлом, иначе ключ снова молча игнорируется.

Конфиг узлов один — у робота, ``docker/sound/config/voice_assistant`` (#6302, rob_box_project#6650). До переноса сюда
сторож лежал в ``test/test_yaml_param_consistency.py``, а ``test/conftest.py`` все ``test/test_*.py`` из сбора исключает
(``collect_ignore_glob``) — CI его не гонял, и он сгнил: на ``feature/lyrical`` @ ``79c781570`` пять ложных падений
(объявления через константу и через помощника он не видел, ещё одно ждало давно удалённый ``voice_assistant.yaml``).

Объявления ищутся статически (``ast``, без ROS): литерал первым аргументом ``declare_parameter`` в файле узла;
имя-константа (из файла узла или из модуля пакета, откуда она импортирована, — ``sound_node``: ``CLIP_DIR_PARAM``);
литералы ``declare_parameter`` в модулях пакета, которые узел импортирует (помощники вроде
``core/voice_owner.attach_voice_owner`` у ``tts_node``) — один уровень импортов. Помощник может объявлять и чужие
ключи: проверка нестрогая в эту сторону.
"""

from __future__ import annotations

import ast
from pathlib import Path

import pytest
import yaml


def _repo_root() -> Path:
    here = Path(__file__).resolve()
    return next(p for p in here.parents if (p / "docker").is_dir() and (p / "src").is_dir())


REPO_ROOT = _repo_root()
DOCKER_CONFIG = REPO_ROOT / "docker" / "sound" / "config" / "voice_assistant"
PACKAGE = REPO_ROOT / "src" / "rob_box_voice" / "rob_box_voice"

NODES = (
    "audio_node", "command_node", "dialog_node", "led_node", "sound_node", "speaker_id_node", "stt_node", "tts_node",
)


# ── разбор объявлений ──────────────────────────────────────────────────────


def _module_file(module: str | None, level: int, current: Path) -> Path | None:
    """Файл модуля пакета ``rob_box_voice`` по ``from … import``; чужой модуль — ``None``."""
    if level:
        base = current.parent
        for _ in range(level - 1):
            base = base.parent
        parts = module.split(".") if module else []
    else:
        if not module or not (module == "rob_box_voice" or module.startswith("rob_box_voice.")):
            return None
        base = PACKAGE
        parts = module.split(".")[1:]
    candidate = base.joinpath(*parts)
    if candidate.with_suffix(".py").is_file():
        return candidate.with_suffix(".py")
    if (candidate / "__init__.py").is_file():
        return candidate / "__init__.py"
    return None


def _string_constants(tree: ast.Module) -> dict[str, str]:
    """Строковые константы модуля: ``NAME = "…"`` и ``NAME: str = "…"``."""
    found: dict[str, str] = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and isinstance(node.value, ast.Constant) and isinstance(node.value.value, str):
            for target in node.targets:
                if isinstance(target, ast.Name):
                    found[target.id] = node.value.value
        elif (isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name)
              and isinstance(node.value, ast.Constant) and isinstance(node.value.value, str)):
            found[node.target.id] = node.value.value
    return found


def _declared_names(tree: ast.Module, constants: dict[str, str]) -> set[str]:
    names = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, "attr", None) == "declare_parameter" and node.args:
            first = node.args[0]
            if isinstance(first, ast.Constant) and isinstance(first.value, str):
                names.add(first.value)
            elif isinstance(first, ast.Name) and first.id in constants:
                names.add(constants[first.id])
    return names


def _declared_params(node_file: Path) -> set[str]:
    """Имена параметров, которые узел объявляет сам, через константу или через помощника пакета."""
    tree = ast.parse(node_file.read_text(encoding="utf-8"))
    constants = _string_constants(tree)
    helpers: dict[Path, ast.Module] = {}
    for node in ast.walk(tree):
        if not isinstance(node, ast.ImportFrom):
            continue
        module_file = _module_file(node.module, node.level, node_file)
        if module_file is not None:
            helpers.setdefault(module_file, ast.parse(module_file.read_text(encoding="utf-8")))
            module_constants = _string_constants(helpers[module_file])
            for alias in node.names:
                if alias.name in module_constants:
                    constants[alias.asname or alias.name] = module_constants[alias.name]
        for alias in node.names:  # from .core import voice_owner — подмодуль
            sub = _module_file(f"{node.module}.{alias.name}" if node.module else alias.name, node.level, node_file)
            if sub is not None:
                helpers.setdefault(sub, ast.parse(sub.read_text(encoding="utf-8")))
    declared = _declared_names(tree, constants)
    for helper in helpers.values():
        declared |= _declared_names(helper, _string_constants(helper))
    return declared


def _module_constant(path: Path, name: str):
    """Значение константы модуля статически (``ast``): узлы тянут rclpy, модули — pyaudio и numpy."""
    for node in ast.parse(path.read_text(encoding="utf-8")).body:
        if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == name for t in node.targets):
            return ast.literal_eval(node.value)
        if isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name) and node.target.id == name:
            return ast.literal_eval(node.value)
    raise AssertionError(f"{name} не найден в {path.name}")


def _yaml_keys(node_name: str, cfg: dict) -> set[str]:
    """Ключи ``ros__parameters`` узла; вложенный словарь — dotted-имена на один уровень (``colors.idle``)."""
    params = cfg.get(node_name, {}).get("ros__parameters", {})
    keys = set()
    for key, value in params.items():
        if isinstance(value, dict):
            keys.update(f"{key}.{sub}" for sub in value)
        else:
            keys.add(key)
    return keys


def _load_config(path: Path) -> dict:
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    assert "/**" not in data, (
        f"{path.name}: запрещён старый формат '/**' — он создаёт dotted-имена, которые узлы не читают (issue #1004)"
    )
    return data


def _robot_params(node_name: str) -> dict:
    return _load_config(DOCKER_CONFIG / f"{node_name}.yaml")[node_name]["ros__parameters"]


# ── сам разбор: видит константы и помощников, не видит лишнего ─────────────


def test_parser_sees_declarations_through_a_constant_and_a_helper():
    """Два бывших ложных падения: ``sound_node`` — через ``CLIP_DIR_PARAM``/``MANIFEST_PARAM`` из ``core/sound_answer``,
    ``tts_node`` — ``voice_state_file`` в ``core/voice_owner.attach_voice_owner``."""
    assert {"sound_answer_clip_dir", "sound_answer_manifest"} <= _declared_params(PACKAGE / "sound_node.py")
    assert "voice_state_file" in _declared_params(PACKAGE / "tts_node.py")


def test_parser_reports_a_key_nobody_declares(tmp_path):
    node_file = tmp_path / "fake_node.py"
    node_file.write_text(
        'NAME = "from_constant"\n'
        "class Fake:\n"
        "    def __init__(self):\n"
        '        self.declare_parameter("literal", 1)\n'
        "        self.declare_parameter(NAME, 2)\n",
        encoding="utf-8",
    )
    declared = _declared_params(node_file)
    assert declared == {"literal", "from_constant"}
    assert {"literal", "nobody_declares_me"} - declared == {"nobody_declares_me"}


# ── сторож #1004 на конфиге робота ─────────────────────────────────────────


@pytest.mark.parametrize("node_name", NODES)
def test_robot_yaml_keys_are_declared_by_the_node(node_name: str):
    path = DOCKER_CONFIG / f"{node_name}.yaml"
    undeclared = sorted(_yaml_keys(node_name, _load_config(path)) - _declared_params(PACKAGE / f"{node_name}.py"))
    assert not undeclared, (
        f"{path.name}: ключи {undeclared} не объявлены в {node_name}.py (ни литералом, ни константой, ни помощником "
        f"пакета) — rclpy их молча игнорирует (issue #1004). Объявите параметр или уберите ключ из YAML."
    )


# ── значения YAML робота ↔ решения и константы кода ────────────────────────


def test_dialogue_routes_to_deepseek_first():
    """DeepSeek — primary LLM, MiniMax — запасной (#3746, решение О5)."""
    llm_providers = _robot_params("dialog_node")["llm_providers"]
    assert llm_providers.startswith("deepseek"), (
        f"llm_providers={llm_providers!r} — DeepSeek должен быть primary (#3746)"
    )


def test_tts_routes_to_minimax():
    provider = _robot_params("tts_node")["provider"]
    assert provider == "minimax", f"tts_node provider={provider!r} — должен быть minimax"


def test_stt_provider_chain_matches_code_default():
    """Issue #2866: порядок STT в YAML совпадает с дефолтом кода — иначе дефолт молча врёт (класс #2440, дефект A)."""
    default_chain = list(_module_constant(PACKAGE / "stt_node.py", "DEFAULT_STT_PROVIDER_CHAIN"))
    assert default_chain[0] == "yandex", (
        f"DEFAULT_STT_PROVIDER_CHAIN={default_chain} — по решению товарища Шифу (issue #2866, 23.09.2026) "
        f"primary STT — Yandex"
    )
    chain = _robot_params("stt_node")["stt_provider_chain"]
    assert list(chain) == default_chain, (
        f"stt_provider_chain={chain!r} не совпадает с stt_node.DEFAULT_STT_PROVIDER_CHAIN={default_chain} (issue #2866)"
    )


def test_speaker_thresholds_match_module_constants():
    """Issue #2440 (дефект A): ``IDENTIFY_THRESHOLD`` откалибровали в коде, а YAML не тронули — прод жил на старом
    числе. Сверяются ЗНАЧЕНИЯ, а не только имена ключей."""
    embeddings = PACKAGE / "utils" / "speaker_embeddings.py"
    params = _robot_params("speaker_id_node")
    identify = _module_constant(embeddings, "IDENTIFY_THRESHOLD")
    register = _module_constant(embeddings, "REGISTER_MATCH_THRESHOLD")
    assert float(params["identify_threshold"]) == identify, (
        f"identify_threshold={params['identify_threshold']!r} ≠ "
        f"speaker_embeddings.IDENTIFY_THRESHOLD={identify} (#2440)"
    )
    assert float(params["register_match_threshold"]) == register, (
        f"register_match_threshold={params['register_match_threshold']!r} ≠ "
        f"speaker_embeddings.REGISTER_MATCH_THRESHOLD={register} (#2440)"
    )


def test_gallery_warmup_size_matches_module_constant():
    """Issue #2747: тот же регресс-паттерн для ``gallery_warmup_size``. ``gallery_growth_session_gap_sec`` не
    сверяется — у него константы нет (параметр непрерывности сессии узла, не акустическая калибровка)."""
    warmup = _module_constant(PACKAGE / "utils" / "speaker_embeddings.py", "GALLERY_WARMUP_SIZE")
    params = _robot_params("speaker_id_node")
    assert int(params["gallery_warmup_size"]) == warmup, (
        f"gallery_warmup_size={params['gallery_warmup_size']!r} ≠ "
        f"speaker_embeddings.GALLERY_WARMUP_SIZE={warmup} (#2747)"
    )
