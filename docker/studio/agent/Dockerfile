# Песочница терминала агента студии (#6765, ADR-0177 фаза 2): чем агент рисует и собирает ролики.
# Ключей и токенов здесь нет; сеть контейнеру не даётся (docker_network: none в профиле studio-agent).
FROM ubuntu:22.04
ENV DEBIAN_FRONTEND=noninteractive LANG=C.UTF-8 LC_ALL=C.UTF-8 PYTHONDONTWRITEBYTECODE=1
RUN apt-get update \
    && apt-get install -y --no-install-recommends python3 python3-numpy python3-pil python3-scipy ffmpeg \
       fonts-dejavu-core fonts-noto-color-emoji imagemagick file bc jq ca-certificates \
    && rm -rf /var/lib/apt/lists/*
COPY assets/fonts/PTSans-Bold.ttf /usr/share/fonts/truetype/ptsans/PTSans-Bold.ttf
RUN fc-cache -f >/dev/null 2>&1 || true
WORKDIR /work
