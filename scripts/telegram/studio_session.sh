#!/bin/bash
# Сессия анализа студии: собрать факты → написать пост → прислать Шифу черновик с кнопками.
#
# Cron (no-agent): агента в контуре нет. Факты собирает код, текст пишет MiniMax (studio_text.py),
# проверяет код, и только проверенный черновик уходит Шифу с кнопками «Опубликовать» и «Отклонить».
# Нечего показать — сессия молчит: лишних сообщений у Шифу не бывает.
#
# Секреты — из docker/studio/.env.secrets (в git не попадает).
set -euo pipefail

# Системный Python хоста, а не интерпретатор крона Hermes (studio_env.sh): на нём работают studio-watch
# и тесты, и только у него есть numpy (подложка карты в роликах прогонов).
# shellcheck source=scripts/telegram/studio_env.sh
. "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/studio_env.sh"

STUDIO_REPO="${STUDIO_REPO:-/home/builder/hermes-share/rob_box_project}"
SECRETS="$STUDIO_REPO/docker/studio/.env.secrets"
WORK="$STUDIO_REPO/docker/studio/run"

if [ ! -f "$SECRETS" ]; then
    echo "[studio-session] FATAL: нет файла секретов: $SECRETS" >&2
    exit 1
fi

set +e
# set -a: переменные из файла секретов должны попасть в ОКРУЖЕНИЕ дочерних процессов.
# Без него python3 внутри скрипта не видит TG_STUDIO_BOT_TOKEN — ровно так и падал опрос.
set -a
# shellcheck disable=SC1090
. "$SECRETS"
set +a
set -e

if [ -z "${TG_STUDIO_BOT_TOKEN:-}" ] || [ -z "${MINIMAX_API_KEY:-}" ]; then
    echo "[studio-session] FATAL: нет TG_STUDIO_BOT_TOKEN или MINIMAX_API_KEY" >&2
    exit 1
fi

cd "$STUDIO_REPO"
mkdir -p "$WORK"

# Подготовка материала — каждый день, пока есть логи.
#
# Разбор 11.11: фильтр «не чаще 48 ч» стоял ПЕРЕД сбором фактов, и сессии
# 10, 11 и 12.11 вышли с «молчу до окна в 48 ч», не собрав ни одного факта.
# Правило 48 ч — это про ВЫХОД в канал, и его держит публикатор
# (channel_lib.MIN_GAP / pick_next). Дублировать его перед подготовкой
# значило запрещать готовить материал, а не публиковать его.
#
# Что осталось от ограничения: сообщение товарищу Шифу не должно сыпаться.
# Поэтому частота ограничена на ДОСТАВКЕ готового черновика, а сбор фактов
# идёт каждый день. Черновик, на который не ответили, протухает по TTL
# (studio_state.expire_stale_drafts): молчание — не отказ, факт возвращается
# в pending, и следующая сессия берётся за него снова.

# 1) Протухшие черновики — в expired, их факты — обратно в pending.
echo "[studio-session] 0/3 проверяю протухшие черновики"
"$STUDIO_PYTHON" - "$STUDIO_REPO/docker/studio/state.json" "$STUDIO_REPO/scripts/telegram" <<'PY'
import sys

sys.path.insert(0, sys.argv[2])
import studio_state as st

path = sys.argv[1]
undated = []
with st.state_transaction(path) as state:
    expired = st.expire_stale_drafts(state, undated=undated)
if expired:
    print(f"  протухло черновиков: {len(expired)} → {', '.join(expired)}")
else:
    print("  протухших черновиков нет")
if undated:
    # Возраст такого черновика узнать не из чего. Вечным он не остаётся: 48 ч считаются с этого прохода.
    print(f"  без метки времени: {len(undated)} → {', '.join(undated)} — отсчёт 48 ч начат сейчас")
PY

FACTS="$WORK/facts.json"

echo "[studio-session] 1/3 собираю факты"
"$STUDIO_PYTHON" scripts/telegram/studio_facts.py --state "$STUDIO_REPO/docker/studio/state.json" > "$FACTS"

VISIBLE=$("$STUDIO_PYTHON" - "$FACTS" <<'PY'
import json
import sys

# Путь — через argv: подстановка в код превращает имя файла в исполняемый код.
with open(sys.argv[1], encoding="utf-8") as handle:
    print(len(json.load(handle).get("visible_facts", [])))
PY
)
echo "[studio-session] видимых фактов: $VISIBLE"
if [ "$VISIBLE" = "0" ]; then
    echo "[studio-session] показывать нечего — Шифу ничего не шлю"
    exit 0
fi

# Материал не должен утекать: в черновик попадает один факт, а остальные
# собранные — кладутся в ожидание. Иначе метка last_session сдвинется, и
# повторный сбор их уже не вернёт (фильтр merged:>=since): факт просто
# исчезнет (разбор 11.11).
"$STUDIO_PYTHON" - "$FACTS" "$STUDIO_REPO/docker/studio/state.json" "$STUDIO_REPO/scripts/telegram" <<'PY'
import json
import sys

sys.path.insert(0, sys.argv[3])
import studio_state as st

with open(sys.argv[1], encoding="utf-8") as handle:
    payload = json.load(handle)
facts = payload.get("visible_facts") or []
# Прогоны, которые по счёту достигнутых целей — не материал: их факты, собранные по старому счёту, — из ожидания.
withdrawn = set(payload.get("withdrawn") or [])
with st.state_transaction(sys.argv[2]) as state:
    st.keep_collected(state, facts)
    st.drop_pending(state, withdrawn)
print(f"  собрано в ожидание: {len(facts)}" + (f"; снято не-материала: {len(withdrawn)}" if withdrawn else ""))
PY

# Частота доставки: не чаще раза в 48 ч. Это ограничение сообщений Шифу,
# а не подготовки: факты собраны, и если доставка сейчас не положена —
# они остаются в pending и уйдут в следующий раз (черновик протухнет по TTL).
LAST_DELIVERY=$("$STUDIO_PYTHON" - "$STUDIO_REPO/docker/studio/state.json" <<'PY'
import json
import sys

try:
    with open(sys.argv[1], encoding="utf-8") as handle:
        print(json.load(handle).get("last_delivery") or "")
except (OSError, ValueError):
    print("")
PY
)

TOO_SOON=$("$STUDIO_PYTHON" - "$LAST_DELIVERY" "$STUDIO_REPO/scripts/telegram" <<'PY'
import sys

sys.path.insert(0, sys.argv[2])
import studio_state as st

# Считается от часа прошлой доставки, а не от секунды (studio_state.delivery_too_soon): метка ставится
# в конце прошлой сессии (02:01), и через двое суток выходило 47:59 — черновик приходил раз в трое суток.
# Метки нет или она битая — доставка положена.
print("yes" if st.delivery_too_soon(sys.argv[1]) else "no")
PY
)

if [ "$TOO_SOON" = "yes" ]; then
    echo "[studio-session] факты собраны, но доставка черновика не положена раньше 48 ч — Шифу не спамим"
    exit 0
fi

echo "[studio-session] 2/3 готовый пост: текст (MiniMax) → проверка кодом → медиа → Шифу"
# Один шаг с индикатором: Шифу видит этапы в одном сообщении, черновик приходит с графикой.
# Не собралось — индикатор показывает, на каком шаге и почему; сессия выходит с кодом 1.
if ! "$STUDIO_PYTHON" scripts/telegram/channel_studio.py --state "$STUDIO_REPO/docker/studio/state.json" \
    draft --facts "$FACTS"; then
    echo "[studio-session] черновик не собран или не отправлен — причина в индикаторе у Шифу"
    exit 1
fi

# Метку сессии двигаем только после успешной отправки: иначе пропавшая сессия потеряла бы факты.
# Пишем через studio_state: там атомарная запись и блокировка, а в этом heredoc
# state.json переписывался целиком мимо обоих — и затирал правки опроса.
# Второй аргумент — каталог модулей: без него sys.argv[2] падал IndexError и метка не двигалась.
"$STUDIO_PYTHON" - "$STUDIO_REPO/docker/studio/state.json" "$STUDIO_REPO/scripts/telegram" <<'PY'
import sys
from datetime import datetime, timezone

sys.path.insert(0, sys.argv[2])
import studio_state as st

path = sys.argv[1]
now = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
with st.state_transaction(path) as state:
    state["last_session"] = now
    # Метка доставки: с неё считается лимит 48 ч на сообщения Шифу.
    state["last_delivery"] = now
print("  метка сессии обновлена")
PY
