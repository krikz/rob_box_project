#!/bin/bash
# Clean up old images from local registry
# Usage: ./cleanup_registry.sh [--all] [--keep N] [--dry-run]
#
# --all      удалить ВСЕ теги (полный сброс registry)
# --keep N   оставить последние N sha-версий на каждый сервис-вариант,
#            остальные удалить. Rolling-теги (без sha-суффикса: dev/latest/
#            local/test и т.п.) НЕ удаляются. Default N=5.
# --dry-run  только показать, что было бы удалено, ничего не удалять
#
# Группировка сервис-варианта: у тега вида
#   voice-assistant-humble-dev-8c1090b9
# отбрасывается sha-суффикс → группа voice-assistant-humble-dev.
# У тега с платформой (quest-humble-dev-2fb4209-amd64) группа — quest-humble-dev-amd64.
# Внутри группы сортируем по времени создания образа (created из image
# config), оставляем N самых свежих, остальные удаляем. Теги без
# sha-суффикса (rolling: voice-assistant-humble-dev, supercollider-local,
# dev, latest, ...) никогда не удаляются в режиме --keep.
#
# Защита по digest (#3540): удаление манифеста идёт по digest, а у
# неизменённого образа плавающий тег (<svc>-humble-dev, *-humble-latest,
# *-local, supercollider-dev, score-library-*, ...) указывает на ТОТ ЖЕ
# digest, что и старый sha-тег. Поэтому манифест, чей digest держит любой
# тег, не попавший в кандидаты на удаление, НЕ удаляется
# (лог "skip: digest держит тег X").
#
# Защита релиза канала (#4375): подписанный release.yaml называет образы по
# digest, а не по тегу. Указатель канала (тег dev/test/stable в репозитории
# krikz/rob_box/release) двигает только полная сборка L: Build All Services,
# а sha-теги сервиса плодит и L: Build Single Service. После N сборок одного
# сервиса образ из релиза канала стал бы N+1-м и был бы удалён: указатель и
# подпись на месте, а скачать релиз нельзя. Поэтому манифест, чей digest
# назван в release.yaml под указателем канала, НЕ удаляется
# (лог "skip: ... образ релиза канала dev → <релиз>"). Указатель не читается
# (реестр ответил ошибкой) — в этом запуске не удаляется ничего.
# RELEASE_REPO и RELEASE_CHANNELS переопределяют репозиторий и список каналов.
#
# Ручные указатели (#6302): кроме каналов сборки dev/test/stable умолчание
# держит релизы под rollback и humble-final. Их ставит руками
# `scripts/build/release.py point` — на релиз, который надо уметь скачать и
# после того, как канал ушёл вперёд: точка возврата перед сменой дистрибутива
# ROS и последний релиз на Humble. Без указателя образ изменившегося сервиса
# уходит из реестра через --keep сборок, и откат падает на шаге Pull.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="$(dirname "$SCRIPT_DIR")"

# Load environment
if [ -f "$BUILD_DIR/.env" ]; then
    # shellcheck disable=SC1091
    source "$BUILD_DIR/.env"
fi

REGISTRY_URL="${REGISTRY_URL:-http://localhost:${REGISTRY_PORT:-5000}}"
REGISTRY_CONTAINER="${REGISTRY_CONTAINER:-build-registry}"
DRY_RUN=false
DELETE_ALL=false
KEEP_N=5

# Parse arguments
while [ $# -gt 0 ]; do
    case "$1" in
        --dry-run)
            DRY_RUN=true
            shift
            ;;
        --all)
            DELETE_ALL=true
            shift
            ;;
        --keep)
            KEEP_N="$2"
            shift 2
            ;;
        --keep=*)
            KEEP_N="${1#*=}"
            shift
            ;;
        *)
            shift
            ;;
    esac
done

# Валидация KEEP_N
if ! [[ "$KEEP_N" =~ ^[0-9]+$ ]] || [ "$KEEP_N" -lt 0 ]; then
    echo "❌ Invalid --keep value: '$KEEP_N' (expected non-negative integer)"
    exit 2
fi

echo "🧹 Registry Cleanup"
echo "==================="
echo ""

if [ "$DRY_RUN" = true ]; then
    echo "🔍 DRY RUN MODE - no images will be deleted"
    echo ""
fi

if [ "$DELETE_ALL" = true ]; then
    echo "⚠️  MODE: --all (delete EVERYTHING)"
else
    echo "ℹ️  MODE: --keep $KEEP_N (rolling tags are preserved)"
fi
echo ""

# Check if registry is accessible
if ! curl -s "$REGISTRY_URL/v2/" > /dev/null 2>&1; then
    echo "❌ Registry is not accessible at $REGISTRY_URL"
    echo "   Make sure the registry service is running."
    exit 1
fi

# Get list of repositories
echo "📦 Repositories in registry:"
REPOS=$(curl -s "$REGISTRY_URL/v2/_catalog" | jq -r '.repositories[]' 2>/dev/null || echo "")

if [ -z "$REPOS" ]; then
    echo "   No repositories found"
    exit 0
fi

echo "$REPOS" | sed 's/^/   - /'
echo ""

DELETED=0

# For each repository, compute candidates to delete
for repo in $REPOS; do
    TAGS=$(curl -s "$REGISTRY_URL/v2/$repo/tags/list" | jq -r '.tags[]' 2>/dev/null || echo "")

    if [ -z "$TAGS" ]; then
        continue
    fi

    echo "📂 Repository: $repo ($(echo "$TAGS" | wc -l) tags)"

    # Build candidate list:
    #  - --all: every tag
    #  - --keep: sha-versions beyond the newest N per service-variant
    CANDIDATES=$(KEEP_N="$KEEP_N" DELETE_ALL="$DELETE_ALL" REGISTRY_URL="$REGISTRY_URL" \
        python3 -c '
import json, os, re, sys, urllib.request
from collections import defaultdict
from urllib.error import HTTPError, URLError

keep_n = int(os.environ.get("KEEP_N", "5"))
delete_all = os.environ.get("DELETE_ALL", "false") == "true"
base = os.environ["REGISTRY_URL"]

def fetch(path):
    req = urllib.request.Request(
        base + path,
        headers={"Accept": "application/vnd.docker.distribution.manifest.v2+json, application/vnd.oci.image.manifest.v1+json"},
    )
    try:
        with urllib.request.urlopen(req, timeout=20) as r:
            return json.load(r)
    except HTTPError as e:
        # 404 = тег ссылается на уже удалённый manifest (битый тег) — кандидат на удаление
        if e.code == 404:
            return "BROKEN"
        return None
    except Exception:
        # сетевая ошибка/таймаут — не трогаем (не можем определить возраст)
        return None

repo = sys.argv[1]
tags = [t.strip() for t in sys.stdin.read().splitlines() if t.strip()]
if not tags:
    sys.exit(0)

# sha-версия: <группа>-<sha> или <группа>-<sha>-<платформа>. Второй вид — образы amd64 (консоль площадки
# quest-humble-dev-<sha>-amd64): раньше суффикс -amd64 делал тег «плавающим», и чистка их не трогала
# (16.12.2026: 43 тега). Группа второго вида — <группа>-<платформа>: amd64 и arm64 считаются отдельно.
sha_re = re.compile(r"^(.*)-([0-9a-f]{7,40})(-(?:amd64|arm64))?$")

HEAD_ACCEPTS = (
    # тот же Accept, что у curl -I ниже в bash (по нему считается digest при DELETE)
    "application/vnd.docker.distribution.manifest.v2+json",
    "application/vnd.docker.distribution.manifest.v2+json, application/vnd.oci.image.manifest.v1+json",
    "application/vnd.oci.image.index.v1+json, application/vnd.docker.distribution.manifest.list.v2+json",
)

def digests_for(tag):
    """Все варианты digest тега (разные Accept могут дать разный digest)."""
    found = set()
    for accept in HEAD_ACCEPTS:
        req = urllib.request.Request(
            base + f"/v2/{repo}/manifests/{tag}", method="HEAD", headers={"Accept": accept}
        )
        try:
            with urllib.request.urlopen(req, timeout=20) as r:
                d = r.headers.get("Docker-Content-Digest")
                if d:
                    found.add(d.strip())
        except Exception:
            pass
    return found

def created_for(tag):
    """created timestamp from image config.
    Returns:
      "BROKEN" — manifest 404 (dangling tag), safe to delete
      ""       — no created in config
      None     — registry unreachable / unknown (do NOT delete)
    """
    m = fetch(f"/v2/{repo}/manifests/{tag}")
    if m == "BROKEN":
        return "BROKEN"
    if not m:
        return None
    cfg = m.get("config") or {}
    cfg_digest = cfg.get("digest")
    if not cfg_digest:
        manifests = m.get("manifests") or []
        if manifests:
            return created_for_digest(manifests[0].get("digest", ""))
        return ""
    return created_for_digest(cfg_digest)

def created_for_digest(digest):
    if not digest:
        return ""
    b = fetch(f"/v2/{repo}/blobs/{digest}")
    if b == "BROKEN" or b is None:
        return ""
    return b.get("created") or ""

RELEASE_REPO = os.environ.get("RELEASE_REPO", "krikz/rob_box/release")
RELEASE_CHANNELS = os.environ.get("RELEASE_CHANNELS", "dev test stable rollback humble-final").split()
MT_RELEASE = "application/vnd.robbox.release.manifest.v1+yaml"
PINNED_RE = re.compile(r"@(sha256:[0-9a-f]{64})")

def fetch_bytes(path):
    """Тело ответа; "MISSING" при 404; None, если реестр не ответил по делу."""
    req = urllib.request.Request(
        base + path, headers={"Accept": "application/vnd.oci.image.manifest.v1+json"}
    )
    try:
        with urllib.request.urlopen(req, timeout=20) as r:
            return r.read()
    except HTTPError as e:
        return "MISSING" if e.code == 404 else None
    except Exception:
        return None

def channel_release_digests():
    """digest образа -> "канал → релиз" для релизов под указателями каналов (#4375).

    None — указатель есть, но прочитать релиз не удалось: что защищать, неизвестно.
    """
    held = {}
    for channel in RELEASE_CHANNELS:
        raw = fetch_bytes(f"/v2/{RELEASE_REPO}/manifests/{channel}")
        if raw == "MISSING":
            continue  # такого канала в реестре ещё нет
        if raw is None:
            return None
        try:
            layers = json.loads(raw).get("layers") or []
        except ValueError:
            return None
        layer = next((l for l in layers if l.get("mediaType") == MT_RELEASE), None)
        if layer is None:
            return None  # под именем канала лежит не релиз — не гадаем
        blob = layer.get("digest") or ""
        body = fetch_bytes(f"/v2/{RELEASE_REPO}/blobs/{blob}")
        if not isinstance(body, bytes):
            return None
        text = body.decode("utf-8", "replace")
        name = re.search(r"(?m)^release:\s*[\x22\x27]?([^\x22\x27\s]+)", text)
        label = f"{channel} → {name.group(1) if name else chr(63)}"
        for digest in PINNED_RE.findall(text):
            held.setdefault(digest, label)
    return held

if delete_all:
    for t in sorted(tags):
        print(t)
    sys.exit(0)

# Group only sha-versions; rolling tags (no -sha suffix) are never touched
groups = defaultdict(list)
for t in tags:
    m = sha_re.match(t)
    if m:
        groups[m.group(1) + (m.group(3) or "")].append(t)

out = []
for prefix, group in sorted(groups.items()):
    if len(group) <= keep_n:
        continue
    # sort by created desc, then by tag name for determinism;
    # "BROKEN" and "" (unknown age) sort last → deleted first when over keep_n
    with_created = []
    for t in group:
        c = created_for(t)
        if c is None:
            # registry недоступен для этого тега — не рискуем, пропускаем группу
            with_created = None
            break
        with_created.append((c, t))
    if with_created is None:
        print(f"WARN: registry unreachable for {prefix} — skipping group", file=sys.stderr)
        continue
    with_created.sort(key=lambda x: (x[0], x[1]), reverse=True)
    for c, t in with_created[keep_n:]:
        out.append(t)

# Защита по digest (#3540): не удаляем кандидата, чей digest держит любой
# тег вне списка удаления (плавающий или свежий sha).
out_set = set(out)
protected = {}
for t in tags:
    if t in out_set:
        continue
    ds = digests_for(t)
    if not ds:
        # битый/недоступный тег: digest не держит ничего
        continue
    for d in ds:
        protected.setdefault(d, t)

# Защита релиза канала (#4375): релиз читается, только когда есть что удалять.
release_held = channel_release_digests() if out else {}
if release_held is None:
    print(
        f"WARN: {repo}: релиз под указателем канала не прочитан — в этом запуске ничего не удаляю",
        file=sys.stderr,
    )
    sys.exit(0)

final = []
for t in sorted(out):
    holder = None
    release = None
    for d in digests_for(t):
        if d in protected:
            holder = protected[d]
            break
        if d in release_held:
            release = release_held[d]
            break
    if holder:
        print(f"   skip: digest {t} держит тег {holder} (не удаляю)", file=sys.stderr)
        continue
    if release:
        print(f"   skip: {t} — образ релиза канала {release} (не удаляю)", file=sys.stderr)
        continue
    final.append(t)

for t in final:
    print(t)
' "$repo" <<< "$TAGS") || true

    COUNT=$(echo "$CANDIDATES" | sed '/^$/d' | wc -l)
    echo "   → $COUNT tag(s) to delete"

    while IFS= read -r tag; do
        [ -z "$tag" ] && continue
        DIGEST=$(curl -s -I -H "Accept: application/vnd.docker.distribution.manifest.v2+json" \
                 "$REGISTRY_URL/v2/$repo/manifests/$tag" 2>/dev/null | \
                 grep -i "Docker-Content-Digest:" | awk '{print $2}' | tr -d '\r' || true)
        if [ -z "$DIGEST" ]; then
            echo "   ⚠️  No digest for $repo:$tag (dangling tag) — skip (use delete_image_from_registry.sh for fs cleanup)"
            continue
        fi
        if [ "$DRY_RUN" = true ]; then
            echo "   [DRY RUN] Would delete: $repo:$tag"
        else
            if curl -s -X DELETE "$REGISTRY_URL/v2/$repo/manifests/$DIGEST" > /dev/null 2>&1; then
                DELETED=$((DELETED+1))
            else
                echo "   ⚠️  Failed to delete: $repo:$tag"
            fi
        fi
    done <<< "$CANDIDATES"
    echo ""
done

# Сборка мусора (#5938).
#
# 1. Реестр на время сборки мусора остановлен. На работающем реестре сборка мусора удаляет слои образа, который
#    заливают в эту минуту: манифеста ещё нет, слои ни на что не «помечены». Сухой прогон 16.12.2026 в 01:18Z
#    поймал ровно это (заливка образа консоли во время прогона). Остановленный реестр заливку отклоняет —
#    сборка падает явно и перезапускается, а не получает молча битый образ.
# 2. Если за GC_QUIET_MINUTES в реестр писали (идёт сборка), сборка мусора ждёт тишины до GC_WAIT_MINUTES, проверяя
#    раз в GC_QUIET_MINUTES; тишины не дождалась — пропускается до следующего запуска. 18.12.2026 сборка мусора так
#    пропала на сутки: в 04:00 МСК шла заливка, через несколько минут реестр был бы свободен.
# 3. --delete-untagged убирает прежние версии плавающих тегов (*-buildcache, *-humble-dev): без него они копятся
#    вечно (16.12.2026: 3361 манифест, ~98 ГБ из 135 ГБ). Флаг включается, только если registry_gc_guard.py не
#    нашёл, что он удалит зря (дети индекса, образы релизов по digest). GC_DELETE_UNTAGGED=never выключает его.
# 4. Полный вывод — в GC_LOG; в журнал cron — итог и свободное место до/после.
GC_LOG="${GC_LOG:-/tmp/cleanup_registry_gc.log}"
GC_QUIET_MINUTES="${GC_QUIET_MINUTES:-10}"
GC_WAIT_MINUTES="${GC_WAIT_MINUTES:-60}"
#: пауза между проверками тишины; тесты ставят 0
GC_RETRY_SECONDS="${GC_RETRY_SECONDS:-$((GC_QUIET_MINUTES * 60))}"
GC_DELETE_UNTAGGED="${GC_DELETE_UNTAGGED:-auto}"

registry_storage() {
    # каталог docker/registry/v2 на хосте — из точки монтирования /var/lib/registry
    local data_dir
    data_dir=$(docker inspect -f '{{range .Mounts}}{{if eq .Destination "/var/lib/registry"}}{{.Source}}{{end}}{{end}}' \
        "$REGISTRY_CONTAINER" 2>/dev/null || true)
    [ -n "$data_dir" ] && echo "$data_dir/docker/registry/v2"
}

free_gb() {
    df -B1 --output=avail "$1" 2>/dev/null | tail -n 1 | awk '{printf "%.1f", $1 / 1e9}'
}

registry_gc_preview() {
    local storage
    storage=$(registry_storage) || true
    if [ -z "$storage" ]; then
        echo "   ⚠️  контейнер $REGISTRY_CONTAINER не найден — проверку --delete-untagged пропускаю"
        return 0
    fi
    python3 "$SCRIPT_DIR/registry_gc_guard.py" "$storage" 2>&1 | sed 's/^/   /' || true
}

registry_writes() {
    # запросы записи в реестр (заливка образа) за последние GC_QUIET_MINUTES минут
    docker logs --since "${GC_QUIET_MINUTES}m" "$REGISTRY_CONTAINER" 2>&1 | grep -cE '"(PUT|PATCH|POST) /v2/' || true
}

registry_gc() {
    if ! docker inspect "$REGISTRY_CONTAINER" > /dev/null 2>&1; then
        echo "   ⚠️  контейнер $REGISTRY_CONTAINER не найден — сборку мусора пропускаю"
        return 0
    fi
    local writes waited=0
    writes=$(registry_writes)
    while [ "${writes:-0}" -gt 0 ] && [ "$waited" -lt "$GC_WAIT_MINUTES" ]; do
        echo "   ⏳ за $GC_QUIET_MINUTES мин в реестр писали ($writes запросов) — идёт сборка, жду тишины" \
            "(прошло $waited из $GC_WAIT_MINUTES мин)"
        sleep "$GC_RETRY_SECONDS"
        waited=$((waited + GC_QUIET_MINUTES))
        writes=$(registry_writes)
    done
    if [ "${writes:-0}" -gt 0 ]; then
        echo "   ⚠️  за $GC_QUIET_MINUTES мин в реестр писали ($writes запросов) — тишины за $GC_WAIT_MINUTES мин не было," \
            "сборку мусора пропускаю до следующего запуска"
        return 0
    fi
    local image storage free_before
    image=$(docker inspect -f '{{.Config.Image}}' "$REGISTRY_CONTAINER")
    storage=$(registry_storage) || true
    free_before=$(free_gb "${storage:-/}")
    local -a gc_args=()

    echo "   ⏸  реестр остановлен на время сборки мусора"
    docker stop "$REGISTRY_CONTAINER" > /dev/null
    trap 'docker start "$REGISTRY_CONTAINER" > /dev/null 2>&1 || true' EXIT

    if [ "$GC_DELETE_UNTAGGED" = "auto" ] && [ -n "$storage" ]; then
        if python3 "$SCRIPT_DIR/registry_gc_guard.py" "$storage" 2>&1 | sed 's/^/   /'; then
            gc_args+=(--delete-untagged)
        else
            echo "   ⚠️  --delete-untagged не включаю (причины выше)"
        fi
    fi
    echo "   garbage-collect ${gc_args[*]:-без --delete-untagged}; полный вывод — $GC_LOG"
    if docker run --rm --volumes-from "$REGISTRY_CONTAINER" "$image" \
        garbage-collect ${gc_args[@]+"${gc_args[@]}"} /etc/docker/registry/config.yml > "$GC_LOG" 2>&1; then
        echo "   удалено манифестов: $(grep -c 'manifest eligible for deletion' "$GC_LOG" || true)," \
            "блобов: $(grep -c 'blob eligible for deletion' "$GC_LOG" || true)"
    else
        echo "   ⚠️  garbage-collect failed (continue): $(tail -n 1 "$GC_LOG")"
    fi

    docker start "$REGISTRY_CONTAINER" > /dev/null
    trap - EXIT
    local attempt
    for attempt in $(seq 1 30); do
        curl -sf "$REGISTRY_URL/v2/" > /dev/null 2>&1 && break
        sleep 2
    done
    if curl -sf "$REGISTRY_URL/v2/" > /dev/null 2>&1; then
        echo "   ▶  реестр снова отвечает (попытка $attempt)"
    else
        echo "   ❌ реестр не ответил после запуска — проверьте: docker ps --filter name=$REGISTRY_CONTAINER"
    fi
    echo "   свободно на диске: $free_before → $(free_gb "${storage:-/}") ГБ"
}

if [ "$DRY_RUN" = true ]; then
    echo "🔍 DRY RUN — nothing deleted (preview only)"
    echo "🔎 --delete-untagged при сборке мусора:"
    registry_gc_preview
else
    if [ "$DELETE_ALL" = true ] || [ "$DELETED" -gt 0 ]; then
        echo "✅ Deleted $DELETED tag(s)"
    else
        echo "ℹ️  Nothing deleted (all groups are within keep=$KEEP_N)"
    fi
    # Сборка мусора — каждый запуск: прежние версии плавающих тегов появляются с каждой сборкой.
    echo "🔄 Running garbage collection..."
    registry_gc
    echo "✅ GC done"
fi
