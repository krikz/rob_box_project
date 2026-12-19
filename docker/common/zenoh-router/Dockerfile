# syntax=docker/dockerfile:1
# Роутер zenoh с исправлением возврата ExprId (eclipse-zenoh/zenoh#2825, PR #2835) — ADR-0179, карточка #5242.
#
# Итог — штатный образ eclipse/zenoh, в котором заменены три файла: /zenohd и два плагина. Alpine, busybox, пути и
# /entrypoint.sh остаются штатными: docker/common/scripts/zenoh-router/start_zenoh_router.sh и healthcheck роутера
# работают без правок.
#
# Сборка идёт без эмуляции. Стадия build запускается на архитектуре сборщика ($BUILDPLATFORM) и собирает под целевую
# ($TARGETPLATFORM) через clang и lld (помощники tonistiigi/xx). В последней стадии команд нет, только COPY.
#
# Версии закреплены: тег исходников сверяется с коммитом, патч обязан лечь без конфликтов. Другая версия zenoh или
# другой патч — другое имя образа (ADR-0179 §2.3), а не правка на месте.
ARG ZENOH_VERSION=1.10.2

FROM --platform=$BUILDPLATFORM tonistiigi/xx:1.6.1 AS xx

FROM --platform=$BUILDPLATFORM rust:alpine AS build
COPY --from=xx / /
RUN apk add --no-cache build-base clang cmake git linux-headers lld perl
ARG TARGETPLATFORM
# Заголовки и библиотеки целевой архитектуры: musl и libgcc.
RUN xx-apk add --no-cache gcc g++ linux-headers musl-dev
ARG ZENOH_VERSION
ARG ZENOH_COMMIT=cc839802639e3b7ebea50990f7a819fe8990b0fe
RUN git clone --depth 1 --branch "$ZENOH_VERSION" https://github.com/eclipse-zenoh/zenoh.git /zenoh \
    && test "$(git -C /zenoh rev-parse HEAD)" = "$ZENOH_COMMIT"
WORKDIR /zenoh
COPY patches/zenoh-pr2835-reclaim-expr-ids.patch /patches/
RUN git apply --check /patches/zenoh-pr2835-reclaim-expr-ids.patch \
    && git apply /patches/zenoh-pr2835-reclaim-expr-ids.patch
# Динамическая musl: плагины грузятся через dlopen, статический zenohd их не загрузит.
# rustc ставит rustup по rust-toolchain.toml исходников — тот же, что у штатного образа.
ENV RUSTFLAGS="-C target-feature=-crt-static"
# zenohd и плагины собираются одной командой: плагин от другой сборки zenohd не загрузит.
RUN xx-cargo build --release -p zenohd -p zenoh-plugin-rest -p zenoh-plugin-storage-manager --target-dir /out \
    && triple="$(xx-cargo --print-target-triple)" \
    && xx-verify "/out/$triple/release/zenohd" \
    && mkdir /dist \
    && cp "/out/$triple/release/zenohd" "/out/$triple/release/libzenoh_plugin_rest.so" \
          "/out/$triple/release/libzenoh_plugin_storage_manager.so" /dist/

FROM eclipse/zenoh:${ZENOH_VERSION}
COPY --from=build /dist/zenohd /zenohd
COPY --from=build /dist/libzenoh_plugin_rest.so /libzenoh_plugin_rest.so
COPY --from=build /dist/libzenoh_plugin_storage_manager.so /libzenoh_plugin_storage_manager.so
LABEL org.opencontainers.image.title="zenoh-router" \
      org.opencontainers.image.description="eclipse/zenoh с исправлением возврата ExprId (PR #2835), ADR-0179" \
      org.opencontainers.image.source="https://github.com/krikz/rob_box_project"
