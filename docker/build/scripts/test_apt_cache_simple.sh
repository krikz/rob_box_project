#!/bin/bash
# Проба кеша apt: собрать маленький образ через apt-cacher-ng сборочной машины и показать, что кеш отвечает.
# Образ — docker/build/test/Dockerfile (Ubuntu 26.04, git и curl), в реестр ничего не кладётся.
# Подробности — docker/build/APT_CACHER_NG_GUIDE.md.
set -euo pipefail

BUILD_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# Адрес кеша для контейнера сборки: машина katana в сети 192.168.2.0/24 (с 10.12.2026).
APT_PROXY_URL="${APT_PROXY_URL:-http://192.168.2.122:3142}"

echo "🧪 Проба кеша apt через $APT_PROXY_URL"

if ! curl -fsS "${APT_PROXY_URL}/acng-report.html" > /dev/null; then
    echo "❌ кеш не отвечает: ${APT_PROXY_URL}/acng-report.html"
    echo "   запустить: cd $BUILD_DIR && docker compose up -d apt-cacher-ng"
    exit 1
fi

docker buildx build \
    --build-arg APT_PROXY="$APT_PROXY_URL" \
    --platform linux/amd64 \
    --file "$BUILD_DIR/test/Dockerfile" \
    --tag apt-cache-test:latest \
    --load \
    "$BUILD_DIR/test/"

echo "✅ сборка прошла"
echo "📊 отчёт кеша: ${APT_PROXY_URL}/acng-report.html"
echo "📁 размер кеша:"
du -sh "$BUILD_DIR/data/apt-cache/" 2>/dev/null || sudo -n du -sh "$BUILD_DIR/data/apt-cache/" || echo "   (нет доступа — sudo du -sh $BUILD_DIR/data/apt-cache/)"
