"""cries - зверь в сказке подаёт голос: готовая запись вместо синтеза (ADR-0175 §1.1).

Сказка назвала слона - за абзацем ядро ставит реплику с голосом ``крик:слон`` и подписью «(трубит слон)»
(``rob_box_dialog.plan.cries``). Вслух подпись не читается: по ней выбирается крик из поставки ``sound_pack/chimera``.
Дальше это обычная речь робота - та же очередь, те же «стоп» и эхоподавление, рот открывается по громкости.
"""

from __future__ import annotations

import os
import wave
from typing import Any, Dict, Optional

import numpy as np

from rob_box_dialog.plan.cries import CRY_VOICE
from rob_box_mcp_tools.chimera_package import RATE_HZ, package_dir, pick_cry, read_cries

#: Крики поставки сведены к громким звукам набора (0,17 для уха: кривая А, без низа), голос робота - 0,07. В сказке крик
#: звучит вровень с рассказчиком.
LEVEL = 0.42
#: Крика нет или файл битый - миг тишины: реплика кончается, сказка идёт дальше.
SILENCE = np.zeros(RATE_HZ // 10, dtype=np.float32)


def take(node: Any, voice: Optional[str], caption: str, ctx: Dict[str, Any]) -> bool:
    """Реплика - крик зверя: его звук кладётся в ``ctx``, синтез не нужен. Обычная реплика - ``False``.

    Провайдера у крика нет: голос робота от него не меняется, и ``/voice/tts/provider_state`` о нём молчит."""
    if not (voice or "").startswith(CRY_VOICE):
        return False
    creature = voice[len(CRY_VOICE):]
    last = node.__dict__.setdefault("_last_cries", {})
    cry = pick_cry(read_cries(), creature, caption, last.get(creature, ""))
    audio = SILENCE
    if cry is None:
        node.get_logger().warning(f"🐾 Крика нет: {creature} - вместо него тишина")
    else:
        last[creature] = cry.name
        with wave.open(os.path.join(package_dir(), cry.file), "rb") as record:
            samples = np.frombuffer(record.readframes(record.getnframes()), dtype="<i2")
        audio = samples.astype(np.float32) / 32768 * LEVEL
        node.get_logger().info(f"🐾 {caption} - {cry.name}, {len(audio) / RATE_HZ:.1f} с")
    ctx.update(audio_np=audio, sample_rate=RATE_HZ, used_provider="", used_voice=voice)
    return True
