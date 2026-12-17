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
    """Пресет облака: адрес, модель с картинками и имя переменной с ключом."""

    base_url: str
    model: str
    key_env: str


#: Единственная таблица пресетов. MiniMax: клички - тяжёлая M4 (``rob_box_llm.providers.minimax.HEAVY_MODEL``,
#: решение владельца 16.12.2026 «тяжёлые - где не важна скорость»; проба 16.12 запросом этого модуля: 4 из 4 - JSON,
#: 2,2-3,5 с против 1,6 у M3); картинки понимают M3 и M4 (M2.x - текст).
#: DeepSeek: обычный ``deepseek-v4-flash`` на картинку отвечает 400; vision-модель —
#: ``deepseek-v4-flash-vision-exp`` (по стороннему гайду её заменил ``deepseek-flash`` — официально не
#: подтверждено; имя меняется через ``FACE_PERSONA_VLM_MODEL``).
PROVIDER_PRESETS: Dict[str, ProviderPreset] = {
    'minimax': ProviderPreset('https://api.minimax.io/v1', 'MiniMax-M4', 'MINIMAX_API_KEY'),
    'deepseek': ProviderPreset('https://api.deepseek.com', 'deepseek-v4-flash-vision-exp', 'DEEPSEEK_API_KEY'),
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


class TruncatedAnswer(RuntimeError):
    """Ответ модели оборван лимитом токенов (``finish_reason: length``): не JSON, а обрезок — честная строка лога
    вместо «не JSON», с расходом токенов."""


def _content(payload: Mapping[str, Any]) -> str:
    """Текст ответа; оборванный лимитом — :class:`TruncatedAnswer` с расходом токенов (рассуждение отдельно)."""
    choice = payload['choices'][0]
    if choice.get('finish_reason') == 'length':
        usage = payload.get('usage') or {}
        reasoning = (usage.get('completion_tokens_details') or {}).get('reasoning_tokens')
        raise TruncatedAnswer(
            f'ответ оборван лимитом {MAX_TOKENS} токенов: completion={usage.get("completion_tokens")}, '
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
) -> Callable[[bytes, str, Dict[str, Any]], str]:
    """Вернуть ``describer(jpeg, prompt, schema) -> текст ответа модели``. Ошибки сети — исключением."""
    url = base_url.rstrip('/') + '/chat/completions'

    def describe(jpeg: bytes, prompt: str, schema: Dict[str, Any]) -> str:
        image = 'data:image/jpeg;base64,' + base64.b64encode(jpeg).decode('ascii')
        body = {
            'model': model,
            'temperature': 0.3,
            'max_tokens': MAX_TOKENS,
            'response_format': {'type': 'json_object'},
            'messages': [{
                'role': 'user',
                'content': [
                    {'type': 'text', 'text': prompt + '\nСхема ответа: '
                     + json.dumps(schema, ensure_ascii=False)},
                    {'type': 'image_url', 'image_url': {'url': image}},
                ],
            }],
            **MODEL_EXTRA_BODY.get(model.strip().lower(), {}),
        }
        request = urllib.request.Request(
            url, data=json.dumps(body, ensure_ascii=False).encode('utf-8'),
            headers={'Content-Type': 'application/json', 'Authorization': f'Bearer {api_key}'},
            method='POST',
        )
        with opener(request, timeout=timeout) as resp:
            payload = json.loads(resp.read().decode('utf-8'))
        return _content(payload)

    return describe


def describer_from_env(
    env: Mapping[str, str],
    *,
    opener: Callable[..., Any] = urllib.request.urlopen,
) -> Tuple[Optional[Callable[[bytes, str, Dict[str, Any]], str]], str]:
    """``(describer, пояснение)``; без ключа, адреса или модели — ``(None, почему)`` для честного лога."""
    provider = (env.get(ENV_PROVIDER) or '').strip().lower() or DEFAULT_PROVIDER
    preset = PROVIDER_PRESETS.get(provider)
    if preset is None:
        return None, (f'vision-LLM не настроена: неизвестный {ENV_PROVIDER}={provider!r} '
                      f'(есть: {", ".join(sorted(PROVIDER_PRESETS))}) — только словарные клички')
    key = (env.get(ENV_API_KEY) or env.get(preset.key_env) or '').strip()
    base = (env.get(ENV_BASE_URL) or '').strip() or preset.base_url
    model = (env.get(ENV_MODEL) or '').strip() or preset.model
    if not key:
        return None, (f'vision-LLM не настроена (провайдер {provider}: нет ключа, '
                      f'пусто {ENV_API_KEY} и {preset.key_env}) — только словарные клички')
    return make_describer(base, key, model, opener=opener), f'vision-LLM: {provider} {model} @ {base}'


def budget_from_env(env: Mapping[str, str]) -> persona.CallBudget:
    """Потолок вызовов в час из окружения; пусто или мусор — значение по умолчанию из ``persona``."""
    raw = (env.get(ENV_MAX_PER_HOUR) or '').strip()
    try:
        per_hour = int(raw) if raw else persona.VISION_CALLS_PER_HOUR
    except ValueError:
        per_hour = persona.VISION_CALLS_PER_HOUR
    return persona.CallBudget(per_window=max(0, per_hour))


__all__ = [
    'ENV_API_KEY',
    'ENV_BASE_URL',
    'ENV_MAX_PER_HOUR',
    'ENV_MODEL',
    'ENV_PROVIDER',
    'MODEL_EXTRA_BODY',
    'PROVIDER_PRESETS',
    'ProviderPreset',
    'TruncatedAnswer',
    'budget_from_env',
    'describer_from_env',
    'make_describer',
]
