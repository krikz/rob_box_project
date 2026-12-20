# Окружение скриптов студии, которые запускает крон Hermes (#6310). Подключается через `source`.
#
# Hermes запускает .sh со своим окружением: первым в PATH стоит его собственный Python 3.14 без numpy
# и Pillow, в PYTHONPATH — его пакеты. Движок feed-studio под ним не стартует («No module named 'numpy'»):
# так каждый час падал крон медиатеки, и так упал бы первый автоматический сюжет. Студия работает на
# системном Python хоста (на нём же сервис кнопок studio-watch); STUDIO_PYTHON задаёт другой.
STUDIO_PYTHON="${STUDIO_PYTHON:-/usr/bin/python3}"
if [ ! -x "$STUDIO_PYTHON" ]; then
    STUDIO_PYTHON="$(command -v python3 || true)"
fi
if [ -z "$STUDIO_PYTHON" ]; then
    echo "[studio-env] FATAL: нет интерпретатора Python (STUDIO_PYTHON)" >&2
    exit 1
fi
# чужие пакеты не подмешиваются к системному интерпретатору
unset PYTHONPATH PYTHONHOME VIRTUAL_ENV
export STUDIO_PYTHON
