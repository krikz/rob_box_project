#!/usr/bin/env bash
# ============================================================================
# board_ssh.sh — вопрос плате по ssh, который переживает обрыв сети.
#
# Подключается через source (check_container_status.sh, wait_nav2_active.sh),
# сам не запускается. Нужны PI_HOST, PI_USER, PI_PASSWORD, PI_SSH_OPTS и функция
# log вызывающего скрипта.
#
# Код 255 — это сам ssh: связи нет или она оборвалась. О контейнерах такой
# замер не говорит ничего. В run 51742133981 (25.12.2026) Wi-Fi робота молчал
# 80 с посреди проверок, пустой ответ прочитался как «стек лежит», и карточка
# #7176 назвала пропавшими 13 контейнеров, которые всё это время работали.
# Поэтому на 255 ждём и спрашиваем снова, а когда ожидание кончилось — честно
# отвечаем «плата не ответила». Любой другой код — ответ самой платы, его не
# переспрашиваем.
#
# Команда обязана только читать: при обрыве посреди ответа она выполнится
# дважды. Звать board_ask не из $(…) — счётчик ожидания один на весь скрипт, а
# подоболочка его потеряет.
# ============================================================================

# Обрывы Wi-Fi в мастерской длятся 60–115 с, перезагрузка платы — около двух минут.
BOARD_SILENT_WAIT_S="${BOARD_SILENT_WAIT_S:-180}"
BOARD_SILENT_POLL_S="${BOARD_SILENT_POLL_S:-5}"
# Сколько секунд плата уже молчала за этот запуск — на все вопросы вместе.
BOARD_SILENT_SPENT_S=0
BOARD_ANSWER=""

# Спросить плату. stdout команды — в BOARD_ANSWER, код возврата — её же;
# 255 — плата так и не ответила, BOARD_ANSWER пуст.
# shellcheck disable=SC2034,SC2086  # BOARD_ANSWER читает вызывающий; PI_SSH_OPTS — список опций ssh
board_ask() {  # $1=команда на плате
    local rc started step_s
    while :; do
        rc=0
        started="$SECONDS"
        # Текст ошибки не печатаем: журнал открытый, а compose может процитировать в ней .env.secrets.
        BOARD_ANSWER="$(sshpass -p "$PI_PASSWORD" ssh $PI_SSH_OPTS "${PI_USER}@${PI_HOST}" "$1" 2>/dev/null)" || rc=$?
        if [ "$rc" -ne 255 ]; then
            return "$rc"
        fi
        # Связь могла оборваться посреди ответа: половина списка хуже, чем ничего.
        BOARD_ANSWER=""
        if [ "$BOARD_SILENT_SPENT_S" -ge "$BOARD_SILENT_WAIT_S" ]; then
            return 255
        fi
        log "📡 плата не отвечает по ssh (молчит ${BOARD_SILENT_SPENT_S} с из ${BOARD_SILENT_WAIT_S}); повтор через ${BOARD_SILENT_POLL_S} с"
        sleep "$BOARD_SILENT_POLL_S"
        # Не меньше секунды за проход: при нулевой паузе цикл иначе не кончится.
        step_s=$((SECONDS - started))
        if [ "$step_s" -lt 1 ]; then
            step_s=1
        fi
        BOARD_SILENT_SPENT_S=$((BOARD_SILENT_SPENT_S + step_s))
    done
}
