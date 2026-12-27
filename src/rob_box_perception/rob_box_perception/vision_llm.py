#!/usr/bin/env python3
"""vision_llm.py — вызов облачной vision-LLM по снимку лица (ADR-0164 §4.1, этап 6).

OpenAI-совместимый ``/chat/completions``: текст запроса и JPEG как ``image_url`` (data URL), ответ —
JSON-объект (``response_format=json_object``). Без сторонних зависимостей (urllib), чтобы образ
``vision-hailo`` не тянул SDK.

Провайдер выбирает ``FACE_PERSONA_VLM_PROVIDER`` (``minimax`` по умолчанию | ``deepseek``); пресеты
(адрес, модель, имя переменной с ключом) — таблица ``PROVIDER_PRESETS`` в этом модуле, единственная.
Шифу 05.11: модель зовём только по событиям (новое лицо, новая Встреча), не по кадрам.

Явные переменные перекрывают пресет:

* ``FACE_PERSONA_VLM_API_KEY`` — ключ (иначе ключ пресета: ``MINIMAX_API_KEY`` / ``DEEPSEEK_API_KEY``;
  нет ни того ни другого → облака нет, лицо получает словарную кличку);
* ``FACE_PERSONA_VLM_BASE_URL`` — адрес OpenAI-совместимого API;
* ``FACE_PERSONA_VLM_MODEL`` — модель с поддержкой изображений;
* ``FACE_PERSONA_VLM_MAX_PER_HOUR`` — предохранитель: потолок вызовов в час (пусто →
  ``persona.VISION_CALLS_PER_HOUR``). Основной ограничитель — события, а не этот потолок.

Ключ в лог не пишется.
"""

from __future__ import annotations

import base64
import json
import time
import urllib.request
from typing import Any, Callable, Dict, Mapping, NamedTuple, Optional, Tuple

from rob_box_core import persona

ENV_API_KEY = 'FACE_PERSONA_VLM_API_KEY'
ENV_BASE_URL = 'FACE_PERSONA_VLM_BASE_URL'
ENV_MODEL = 'FACE_PERSONA_VLM_MODEL'
ENV_MAX_PER_HOUR = 'FACE_PERSONA_VLM_MAX_PER_HOUR'
ENV_PROVIDER = 'FACE_PERSONA_VLM_PROVIDER'

DEFAULT_PROVIDER = 'minimax'


class ProviderPreset(NamedTuple):
    """Пресет облака: адрес, модель с картинками, имя переменной с ключом и модель чтения надписей."""

    base_url: str
    model: str
    key_env: str
    #: Читает ``read_text``: отвечает сразу, без рассуждения.
    reader: str


#: Единственная таблица пресетов. MiniMax: клички - тяжёлая M4 (``rob_box_llm.providers.minimax.HEAVY_MODEL``,
#: решение владельца 16.12.2026 «тяжёлые - где не важна скорость»; проба 16.12 запросом этого модуля: 4 из 4 - JSON,
#: 2,2-3,5 с против 1,6 у M3); картинки понимают M3 и M4 (M2.x - текст).
#: DeepSeek: обычный ``deepseek-v4-flash`` на картинку отвечает 400; vision-модель —
#: ``deepseek-v4-flash-vision-exp`` (по стороннему гайду её заменил ``deepseek-flash`` — официально не
#: подтверждено; имя меняется через ``FACE_PERSONA_VLM_MODEL``).
#: Читает M3: на кадре, где надписей много, M4 тратит на рассуждение и 3000 токенов, 45 с, и не отвечает вовсе
#: (проба 27.12 на кадрах этажа), а M3 без рассуждения отвечает за 3-5 с.
PROVIDER_PRESETS: Dict[str, ProviderPreset] = {
    'minimax': ProviderPreset('https://api.minimax.io/v1', 'MiniMax-M4', 'MINIMAX_API_KEY', 'MiniMax-M3'),
    'deepseek': ProviderPreset('https://api.deepseek.com', 'deepseek-v4-flash-vision-exp', 'DEEPSEEK_API_KEY',
                               'deepseek-v4-flash-vision-exp'),
}

#: Добавочные поля тела запроса по имени модели (единственная таблица). MiniMax-M3 по умолчанию думает и кладёт
#: ``<think>…</think>`` прямо в ``content`` перед JSON (замер 05.11: 231 из 283 токенов ответа — рассуждение,
#: проверка схемы отклоняла ответ). ``thinking: disabled`` по документации MiniMax (text-openai-api) у M3
#: отключает рассуждение; у ``MiniMax-M3.1-Flash`` то же поле даёт 400, поэтому ключ — модель (в нижнем регистре),
#: а не провайдер. Источник знания о моделях — ``rob_box_llm.providers.minimax`` (``model_always_thinks``); в образ
#: ``vision-hailo`` ``rob_box_llm`` не входит, поэтому таблица здесь, а согласие с ним держит тест.
MODEL_EXTRA_BODY: Dict[str, Dict[str, Any]] = {
    'minimax-m3': {'thinking': {'type': 'disabled'}},
    # M4 думание не выключает (400 на disabled), рассуждение кладёт в reasoning_content, а не в content:
    # минимальная глубина - 54-151 токен рассуждения из лимита MAX_TOKENS (проба 16.12).
    'minimax-m4': {'reasoning_effort': 'low'},
}

DEFAULT_TIMEOUT_SEC = 20.0
#: Потолок токенов ответа — рассуждение M4 (``reasoning_content``) и JSON вместе. Было 400: за сутки 16–17.12 из 78
#: вызовов кличек 14 вернули пустой ``content`` и 12 — JSON, оборванный посреди строки (``{"appearance":"Светлые
#: прямые волосы до плеч, … Видна тёмно-бор``), — 33 % ответов съел лимит. Платим за сказанные токены, не за потолок.
MAX_TOKENS = 1200
#: Потолок ответа чтения: надпись с местом и рамкой - около 40 токенов, рассуждения у читающей модели нет.
READING_MAX_TOKENS = 2000


#: Цена моделей за 1 млн токенов, $: (вход, выход). Платформа MiniMax, прайс на 18.12.2026
#: (https://platform.minimax.io/docs/pricing/overview). Модели нет в таблице - строка расхода без цены.
PRICE_PER_MTOK: Dict[str, Tuple[float, float]] = {
    'minimax-m4': (0.80, 3.10),
    'minimax-m3': (0.30, 1.20),
}


def usage_line(model: str, payload: Mapping[str, Any], seconds: float) -> str:
    """Строка расхода вызова (вопрос владельца 18.12.2026 19:07Z «сколько стоит наблюдать»): модель, токены
    входа и выхода (из них рассуждение), время ответа и цена по :data:`PRICE_PER_MTOK`, если модель в таблице."""
    usage = payload.get('usage') or {}
    prompt = int(usage.get('prompt_tokens') or 0)
    completion = int(usage.get('completion_tokens') or 0)
    reasoning = (usage.get('completion_tokens_details') or {}).get('reasoning_tokens')
    line = f'vision-LLM расход: {model} вход={prompt} выход={completion}'
    if reasoning is not None:
        line += f' (рассуждение {reasoning})'
    line += f' {seconds:.1f} с'
    price = PRICE_PER_MTOK.get(model.strip().lower())
    if price is not None:
        line += f' ≈{(prompt * price[0] + completion * price[1]) / 1e4:.2f} ¢'
    return line


def _report_usage(on_usage: Optional[Callable[[str], None]], model: str, payload: Mapping[str, Any],
                  seconds: float) -> None:
    """Строка расхода - тому, кто её ждёт (лог узла); её сбой вызов модели не роняет."""
    if on_usage is None:
        return
    try:
        on_usage(usage_line(model, payload, seconds))
    except Exception:  # noqa: BLE001 — журнал вторичен: ответ модели важнее строки о расходе
        pass


class TruncatedAnswer(RuntimeError):
    """Ответ модели оборван лимитом токенов (``finish_reason: length``): не JSON, а обрезок — честная строка лога
    вместо «не JSON», с расходом токенов."""


def _content(payload: Mapping[str, Any], max_tokens: int) -> str:
    """Текст ответа; оборванный лимитом — :class:`TruncatedAnswer` с расходом токенов (рассуждение отдельно)."""
    choice = payload['choices'][0]
    if choice.get('finish_reason') == 'length':
        usage = payload.get('usage') or {}
        reasoning = (usage.get('completion_tokens_details') or {}).get('reasoning_tokens')
        raise TruncatedAnswer(
            f'ответ оборван лимитом {max_tokens} токенов: completion={usage.get("completion_tokens")}, '
            f'рассуждение={reasoning}, текста {len(str(choice["message"].get("content") or ""))} знаков'
        )
    return str(choice['message']['content'] or '')


def make_describer(
    base_url: str,
    api_key: str,
    model: str,
    *,
    timeout: float = DEFAULT_TIMEOUT_SEC,
    opener: Callable[..., Any] = urllib.request.urlopen,
    on_usage: Optional[Callable[[str], None]] = None,
    max_tokens: int = MAX_TOKENS,
    detail: str = '',
) -> Callable[[bytes, str, Dict[str, Any]], str]:
    """Вернуть ``describer(jpeg, prompt, schema) -> текст ответа модели``. Ошибки сети — исключением. ``on_usage`` —
    строка расхода каждого ответа (:func:`usage_line`), в том числе оборванного лимитом: за него тоже платим.
    ``detail`` — насколько подробно модель смотрит картинку (``high`` — без уменьшения); пусто — как решит сама."""
    url = base_url.rstrip('/') + '/chat/completions'
    look = {'detail': detail} if detail else {}

    def describe(jpeg: bytes, prompt: str, schema: Dict[str, Any]) -> str:
        image = 'data:image/jpeg;base64,' + base64.b64encode(jpeg).decode('ascii')
        body = {
            'model': model,
            'temperature': 0.3,
            'max_tokens': max_tokens,
            'response_format': {'type': 'json_object'},
            'messages': [{
                'role': 'user',
                'content': [
                    {'type': 'text', 'text': prompt + '\nСхема ответа: '
                     + json.dumps(schema, ensure_ascii=False)},
                    {'type': 'image_url', 'image_url': {'url': image, **look}},
                ],
            }],
            **MODEL_EXTRA_BODY.get(model.strip().lower(), {}),
        }
        request = urllib.request.Request(
            url, data=json.dumps(body, ensure_ascii=False).encode('utf-8'),
            headers={'Content-Type': 'application/json', 'Authorization': f'Bearer {api_key}'},
            method='POST',
        )
        started = time.monotonic()
        with opener(request, timeout=timeout) as resp:
            payload = json.loads(resp.read().decode('utf-8'))
        _report_usage(on_usage, model, payload, time.monotonic() - started)
        return _content(payload, max_tokens)

    return describe


def describer_from_env(
    env: Mapping[str, str],
    *,
    reading: bool = False,
    opener: Callable[..., Any] = urllib.request.urlopen,
    on_usage: Optional[Callable[[str], None]] = None,
) -> Tuple[Optional[Callable[[bytes, str, Dict[str, Any]], str]], str]:
    """``(describer, пояснение)``; без ключа, адреса или модели — ``(None, почему)`` для честного лога. ``reading`` —
    чтение надписей: своя модель пресета и подробный взгляд. ``on_usage`` — строка расхода каждого вызова
    (:func:`usage_line`)."""
    provider = (env.get(ENV_PROVIDER) or '').strip().lower() or DEFAULT_PROVIDER
    preset = PROVIDER_PRESETS.get(provider)
    if preset is None:
        return None, (f'vision-LLM не настроена: неизвестный {ENV_PROVIDER}={provider!r} '
                      f'(есть: {", ".join(sorted(PROVIDER_PRESETS))})')
    key = (env.get(ENV_API_KEY) or env.get(preset.key_env) or '').strip()
    base = (env.get(ENV_BASE_URL) or '').strip() or preset.base_url
    model = (env.get(ENV_MODEL) or '').strip() or (preset.reader if reading else preset.model)
    if not key:
        return None, (f'vision-LLM не настроена (провайдер {provider}: нет ключа, '
                      f'пусто {ENV_API_KEY} и {preset.key_env})')
    closely = {'max_tokens': READING_MAX_TOKENS, 'detail': 'high'} if reading else {}
    describer = make_describer(base, key, model, opener=opener, on_usage=on_usage, **closely)
    return describer, f'vision-LLM: {provider} {model} @ {base}'


def budget_from_env(
    env: Mapping[str, str], name: str = ENV_MAX_PER_HOUR, default: int = persona.VISION_CALLS_PER_HOUR,
) -> persona.CallBudget:
    """Потолок вызовов в час из переменной ``name``; пусто или мусор — ``default``."""
    raw = (env.get(name) or '').strip()
    try:
        per_hour = int(raw) if raw else default
    except ValueError:
        per_hour = default
    return persona.CallBudget(per_window=max(0, per_hour))


__all__ = [
    'ENV_API_KEY',
    'ENV_BASE_URL',
    'ENV_MAX_PER_HOUR',
    'ENV_MODEL',
    'ENV_PROVIDER',
    'MODEL_EXTRA_BODY',
    'PRICE_PER_MTOK',
    'PROVIDER_PRESETS',
    'ProviderPreset',
    'TruncatedAnswer',
    'budget_from_env',
    'describer_from_env',
    'make_describer',
    'usage_line',
]
