"""Снимок показанного для feed-studio. Только чтение очереди и состояния бота."""

from __future__ import annotations

import argparse
import json
from datetime import datetime, timedelta, timezone
from pathlib import Path

import channel_lib as lib


# Запись «занято сейчас» ставим чуть в прошлое: окно сюжета кончается моментом раньше, чем снят снимок,
# а события позже конца окна движок не учитывает.
PAST_MARGIN = timedelta(minutes=5)


def bound_manifest(value, media: str) -> dict:
    """Связь с исходным роликом теряется, если редактор заменил медиа."""
    if not isinstance(value, dict) or not media or value.get("media") != media:
        return {}
    if value.get("kind") not in ("story", "digest", "post"):
        return {}
    for key in ("board", "channel"):
        if not isinstance(value.get(key), str) or not value[key].strip():
            return {}
    for key in ("topics", "clips"):
        if not isinstance(value.get(key), list) or any(not isinstance(item, str) for item in value[key]):
            return {}
    return {key: value[key] for key in ("board", "kind", "channel", "topics", "clips", "media")}


def from_board(board: dict, media: str) -> dict:
    return bound_manifest({
        "board": board.get("id"),
        "kind": board.get("kind"),
        "channel": board.get("channel"),
        "topics": board.get("topics", []),
        "clips": board.get("clips", []),
        "media": media,
    }, media)


def _entry(manifest: dict, at: str, status: str) -> dict:
    return {key: value for key, value in manifest.items() if key != "media"} | {"at": at, "status": status}


def published_entries(queue_dir: Path, channel: str, out=print) -> list:
    entries = []
    for path in sorted(queue_dir.glob("[0-9]*-*.md")):
        if lib.queue_number(path.name) is None:
            continue
        try:
            post = lib.parse_post(path)
            if post.status != "posted" or not post.posted_at or not post.message_id or post.message_id < 1:
                continue
            if not post.feed_studio:
                continue
            manifest = bound_manifest(json.loads(post.feed_studio), post.media)
        except (OSError, ValueError) as exc:
            out(f"[studio-ledger] пропускаю запись очереди {path.name}: {type(exc).__name__}")
            continue
        if manifest.get("channel") == channel:
            entry = _entry(manifest, post.posted_at.isoformat(), "published")
            entries.append({**entry, "message_id": post.message_id})
    return entries


def approved_entries(queue_dir: Path, channel: str, now: datetime, out=print) -> list:
    """Одобренные посты, которые ждут слота: тема и клипы уже заняты, хотя в канале их ещё нет.

    В снимок журнала (``snapshot``) они не входят: журнал движка считает показом только подтверждённую
    публикацию. Этим списком пользуются выбор темы дневника (``story_leads``) и слот сюжета/дайджеста
    (``main``) — чтобы не предложить ту же тему и тот же клип, что уже ждут выхода. Время записи — чуть
    раньше «сейчас»: будущую дату выхода движок не учитывает.
    """
    entries = []
    for path in sorted(queue_dir.glob("[0-9]*-*.md")):
        if lib.queue_number(path.name) is None:
            continue
        try:
            post = lib.parse_post(path)
            if post.status != "approved" or not post.feed_studio:
                continue
            manifest = bound_manifest(json.loads(post.feed_studio), post.media)
        except (OSError, ValueError) as exc:
            out(f"[studio-ledger] пропускаю запись очереди {path.name}: {type(exc).__name__}")
            continue
        if manifest.get("channel") == channel:
            entries.append(_entry(manifest, (now - PAST_MARGIN).isoformat(), "published"))
    return entries


def delivered_entries(state: dict, channel: str) -> list:
    entries = []
    for post in (state.get("posts") or {}).values():
        if post.get("status") != "proposed":
            continue
        media = post.get("media_ref") or post.get("media_path") or ""
        manifest = bound_manifest(post.get("feed_studio"), media)
        receipt = post.get("feed_studio_delivered") or {}
        if manifest.get("channel") == channel and receipt.get("media") == media and receipt.get("at"):
            entries.append(_entry(manifest, receipt["at"], "delivered"))
    return entries


def open_entries(state_path: Path, channel: str, now: datetime, out=print) -> list:
    """Черновики сюжета и дайджеста у Шифу, которые ещё ждут решения: их тема и клипы заняты, как у одобренных.

    Журнал движка даёт личному черновику только короткую паузу (12 ч), и следующий слот присылал тот же
    сюжет вторым черновиком: 22.12 сухой прогон сюжета выбрал ту же тему, заголовок и клип, что черновик
    вт s20261222, который ещё ждал ответа. Пока черновик открыт, его сюжет «стоит на столе» — повторять его
    незачем. Черновик протух (``studio_state.DRAFT_TTL_HOURS``), отклонён или вышел — запись пропадает, и
    хороший сюжет может вернуться следующим слотом (feed-studio#1). Время — чуть раньше «сейчас», как у
    ``approved_entries``; в снимок журнала (``snapshot``) эти записи не входят.
    """
    try:
        state = json.loads(Path(state_path).read_text(encoding="utf-8"))
    except FileNotFoundError:
        return []
    except (OSError, ValueError) as exc:
        out(f"[studio-ledger] без открытых черновиков: не прочитал состояние ({type(exc).__name__})")
        return []
    taken = (now - PAST_MARGIN).isoformat()
    return [entry | {"at": taken, "status": "published", "open": True} for entry in delivered_entries(state, channel)]


def snapshot(queue_dir: Path, state_path: Path, channel: str, out=print) -> list:
    entries = published_entries(queue_dir, channel, out)
    try:
        state = json.loads(state_path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return entries
    except (OSError, ValueError) as exc:
        out(f"[studio-ledger] без личных черновиков: не прочитал состояние ({type(exc).__name__})")
        return entries
    return entries + delivered_entries(state, channel)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--queue", type=Path, required=True)
    parser.add_argument("--state", type=Path, required=True)
    parser.add_argument("--profile", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    channel = json.loads(args.profile.read_text(encoding="utf-8"))["id"]
    entries = snapshot(args.queue, args.state, channel)
    # Слот видит тот же журнал, что дневник: одобренный пост ждёт выхода — его тема и клип заняты. Иначе 22.12
    # сюжет в 07:00Z мог повторить тему и клип поста, который выходит в 10:00Z, а дневник, взявший второй сюжет
    # в расчёте, что первый уйдёт слоту, и слот считали бы по разным журналам.
    now = datetime.now(timezone.utc)
    waiting = approved_entries(args.queue, channel, now)
    pending = open_entries(args.state, channel, now)
    entries_out = entries + waiting + pending
    args.out.write_text(json.dumps({"entries": entries_out}, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    count = sum(entry["status"] == "published" for entry in entries)
    print(
        f"[studio-ledger] {channel}: подтверждено в канале {count}, ждут слота {len(waiting)}, "
        f"частных черновиков {len(entries) - count}, из них ждут решения {len(pending)}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
