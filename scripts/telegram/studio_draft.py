#!/usr/bin/env python3
"""Собрать готовый пост из фактов: тема → текст → проверка кодом.

По решению Шифу (06.11) на обсуждение уходит готовый пост, а не план
и не список идей. Модель пишет текст, код проверяет: числа и имена —
по фактам, разметку — по правилам Telegram HTML.

Вход:  facts.json (собран studio_facts.py)
Выход: post.json — заготовка поста, готовый к отправке и кнопкам правки.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import sys
from pathlib import Path
from typing import Optional

sys.path.insert(0, str(Path(__file__).resolve().parent))

import studio_state  # noqa: E402
import studio_text as st  # noqa: E402
import studio_topic as topic  # noqa: E402

# Какой вид факта взять за основу поста, если интерес всех фактов одинаков.
# Порядок — по «плотности» события: влитый PR говорит читателю больше,
# чем закрытый issue. Основной выбор делает studio_topic.rank — по интересности.
KIND_PRIORITY = ("merged_pr", "media", "adr", "decisions", "run", "closed_issue")
# Сюжеты движка, из которых дневник выбирает тему: второй по силе, затем третий; сильнейший — слоту сюжета.
LEADS_ASKED = 3


def pick_fact(facts: list) -> dict:
    """Выбрать факт-тему для поста: интерес решает код (ADR-0148).

    Разбор 13.11 (issue #4702): сессия собрала 44 факта, а пост вышел один и
    самый скучный — свежая мелкая правка голоса. Тему выбирал «первый в
    списке» плюс свежесть. Теперь выбор делает studio_topic.rank: вид события,
    масштаб, интерес читателя, своя графика; свежесть — только последний
    признак, когда баллы равны.

    Короткое утверждение (<20 знаков) темой быть не может — как и раньше.
    """
    ranked = topic.rank(facts)
    if ranked:
        return ranked[0]
    # Ни один факт не годится по длине утверждения — берём первый, как раньше.
    for fact in facts:
        if len((fact.get("claim") or "").strip()) >= topic.MIN_CLAIM_CHARS:
            return fact
    return facts[0] if facts else {}


def pick_topic(facts: list, state: Optional[dict] = None, leads: Optional[list] = None, refetch=None) -> dict:
    """Тема дневника: главное событие сюжета, который выбрал редактор движка feed-studio; иначе — ``pick_fact``.

    Разбор 20.12 (#6307): по одному факту следующей темой выходила правка производительности недельной давности
    («кадр камеры приходит в шлем размером под экран»), а в ленте были экскурсия и подъезд к людям — их видит
    редактор движка, который собирает сюжеты и дайджест. Берём ВТОРОЙ по силе непоказанный сюжет: сильнейший
    в то же утро уйдёт слоту сюжета, и два черновика об одном не нужны. Главное событие второго уже было — третий;
    сильнейший — только когда заняты оба: черновик дневника даёт слоту лишь слабый штраф (множитель 0,895),
    и сильнейшую тему слот взял бы всё равно. Сюжет один — берём его.
    Событие уже показано или отклонено, движка нет — выбор по фактам, как раньше.
    """
    if leads is None:
        import studio_feed_reel

        leads = studio_feed_reel.story_leads(LEADS_ASKED)
    closed = set(studio_state.covered_keys(state or {}))
    for record in ((state or {}).get("posts") or {}).values():
        # одобренный пост ждёт слота, черновик ждёт решения: второй раз ту же тему не предлагаем
        if isinstance(record, dict) and record.get("status") in ("approved", "proposed"):
            closed.update(key for key in record.get("fact_keys") or [] if key)
    by_key = {fact.get("key"): fact for fact in facts or []}
    for lead in list(leads[1:]) + list(leads[:1]):
        key = str(lead.get("key") or "")
        if not key or key in closed:
            continue
        fact = by_key.get(key)
        if fact is None:
            if refetch is None:
                import studio_facts

                def refetch(wanted):
                    return studio_facts.refetch_fact_by_key(studio_facts.DEFAULT_REPO, wanted)

            fact = refetch(key)
        if fact and len((fact.get("claim") or "").strip()) >= topic.MIN_CLAIM_CHARS:
            return {**fact, "key": key, "story_topics": list(lead.get("topics") or []), "story_channel": lead.get("channel") or ""}
    return pick_fact(facts)


def story_manifest(post: dict, fact: dict) -> dict:
    """Запись для журнала показанного: тему дневника редактор движка не возьмёт в сюжет следом."""
    media = str(post.get("media_path") or "")
    if not media or not fact.get("story_topics") or not fact.get("story_channel"):
        return {}
    return {
        "board": f"{fact['story_channel']}-post-{post.get('id')}",
        "kind": "story",
        "channel": fact["story_channel"],
        "topics": list(fact["story_topics"]),
        "clips": [],
        "media": media,
    }


def pick_media(facts: list, fact: Optional[dict] = None) -> str:
    """Материал поста — из его же факта или из того же PR (правило — ``studio_media.own_media``).

    Раньше бралась любая картинка сессии: пост про конфиг (#4507) получал
    график дрейфа из другой правки, и текст не соответствовал картинке
    (Шифу, 07.11: «текст не соответствует видео»).
    """
    if fact and fact.get("kind") == "media" and fact.get("source"):
        return fact["source"]
    if not fact or not fact.get("key"):
        return ""
    import studio_media

    own = studio_media.own_media({"fact_keys": [fact["key"]]}, facts)
    return own[0]["source"] if own else ""


def with_evidence(fact: dict, fetch=None) -> dict:
    """Тема — PR, собранный без описания (до 20.12): дочитать описание, чтобы текст было из чего писать.

    20.12 черновик по одному заголовку PR вышел пустым: «Подробности реализации и проверки пока не выносим
    в пост», — а в описании было, что показывает карточка и что на роботе она ещё не проверена.
    Нет сети или описания — факт как был.
    """
    match = re.fullmatch(r"pr:(\d+)", str(fact.get("key") or ""))
    if fact.get("kind") != "merged_pr" or fact.get("evidence") or not match:
        return fact
    import studio_facts

    read = fetch or (lambda number: studio_facts.pr_body(studio_facts.DEFAULT_REPO, number))
    evidence = studio_facts.pr_evidence(read(match.group(1)))
    return {**fact, "evidence": evidence} if evidence else fact


def write_text(idea: dict, facts: list, model: str = st.DEFAULT_MODEL, repo_root: Path = st.REPO_ROOT) -> tuple:
    """Текст по идее: модель пишет, код проверяет; не прошло — один повтор с причиной. (итог, сколько попыток).

    Черновик уходит всегда с медиа (решение Шифу 06.11): лимит — подпись 1024 знака.
    """
    produced = st.produce_post(idea, facts, model=model, repo_root=repo_root, has_media=True)
    if produced.get("error") or produced.get("ok"):
        return produced, 1
    # Бриф: «не прошло — один повтор с причиной». Причину строит код (problems).
    reason = "; ".join((produced.get("problems") or [])[:4])
    instruction = f"Прошлая версия не прошла проверку кодом: {reason}. Исправь именно это."
    idea["current_body"] = produced.get("body_html") or ""
    return st.produce_post(idea, facts, model=model, repo_root=repo_root, instruction=instruction, has_media=True), 2


def build_post(
    facts: list,
    model: str = st.DEFAULT_MODEL,
    repo_root: Path = st.REPO_ROOT,
    shifu_rules: Optional[list] = None,
    fact: Optional[dict] = None,
) -> dict:
    """Собрать готовый пост: факт → идея → текст → проверка. ``fact`` — уже выбранная тема (``pick_topic``)."""
    if not facts and not fact:
        return {"error": "нет фактов"}
    fact = fact or pick_fact(facts)
    if not fact:
        return {"error": "нечего показывать"}
    fact = with_evidence(fact)
    import studio_media

    claim = (fact.get("claim") or "").strip()
    title = studio_media.reader_title(claim) if claim else "Что нового в проекте"
    idea = {
        "title": title,
        # «Что показать» — сам факт: пост не должен выдумывать сюжет.
        "show": claim,
        "deadline": "",
        "media_ref": pick_media(facts, fact),
        "fact_keys": [fact.get("key")] if fact.get("key") else [],
        # Правила Шифу к постам (studio_rules) — в задание каждого текста.
        "shifu_rules": shifu_rules or [],
    }
    produced, attempts = write_text(idea, [fact], model=model, repo_root=repo_root)
    if produced.get("error"):
        return {"error": produced["error"], "attempts": attempts}
    if not produced.get("ok"):
        return {"error": "не прошёл проверку", "problems": produced.get("problems") or [], "attempts": attempts}
    return {
        "title": title,
        "body_html": produced.get("body_html") or "",
        "tags": produced.get("tags") or [],
        "media_ref": idea["media_ref"],
        "fact_keys": idea["fact_keys"],
        # Полный факт — чтобы черновик, на который не ответили, можно было
        # вернуть в ожидание целиком (claim, source, kind), а не один ключ.
        "fact_dicts": [fact],
        "show": claim,
        "source": fact.get("source", ""),
        "why": produced.get("why") or "",
        "why_problems": produced.get("why_problems") or [],
        "checks": produced.get("checks") or {},
        "model": produced.get("model") or model,
        "attempts": attempts,
    }


def post_id_for(post: dict, day: str = "") -> str:
    """Идентификатор поста задаёт код: p<день>-<NNN> по стабильному хэшу источника и темы.

    hash() в Python рандомизируется между процессами — поэтому md5.
    """
    if not day:
        from datetime import datetime, timezone

        day = os.environ.get("STUDIO_POST_DATE") or datetime.now(timezone.utc).strftime("%Y%m%d")
    digest = hashlib.md5((post.get("source", "") + post.get("title", "")).encode("utf-8")).hexdigest()
    return f"p{day}-{int(digest[:6], 16) % 900 + 100}"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--facts", type=Path, required=True, help="файл фактов сессии")
    ap.add_argument("--out", type=Path, required=True, help="куда писать заготовку поста")
    ap.add_argument("--model", default=st.DEFAULT_MODEL)
    ap.add_argument("--repo-root", type=Path, default=st.REPO_ROOT)
    args = ap.parse_args()

    try:
        data = json.loads(args.facts.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        print(f"факты не прочитаны: {exc}", file=sys.stderr)
        return 1
    facts = data.get("visible_facts") or data.get("facts") or []
    post = build_post(facts, model=args.model, repo_root=args.repo_root)
    if post.get("error"):
        print(f"пост не собран: {post.get('error')} {post.get('problems') or ''}", file=sys.stderr)
        return 1

    # Идентификатор задаёт код, а не модель: у поста должен быть один id.
    post_id = post_id_for(post)
    post["id"] = post_id
    post["status"] = "draft"

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps({"post": post}, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"  пост собран: {post_id} ({len(post['body_html'])} знаков)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
