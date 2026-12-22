---
name: github-actions-runner
description: >
  Skill for triggering GitHub Actions workflows in the rob_box_project repository.
  Use when the user asks to run, launch, trigger, or start any CI/CD workflow:
  build images, deploy to robot, run tests, lint code, validate Docker Compose,
  or build a single service.
---

# Запуск workflow

Репозиторий: **github.com/krikz/rob_box_project**.

Не держите в голове ни имён, ни входов — они меняются. Сначала прочитайте:

- [`.github/workflows/README.md`](../../../.github/workflows/README.md) — все workflow: файл, чем запускается, что
  делает;
- [`docs/CI_CD_PIPELINE.md`](../../../docs/CI_CD_PIPELINE.md) — как собирают, выкатывают и откатывают;
- `on: workflow_dispatch: inputs:` в самом файле — какие входы есть. Незнакомый вход GitHub отклоняет.

## Что запускать

| Нужно | Файл |
|---|---|
| Собрать образы трёх плат | `L-Build-All-Services.yml` |
| Собрать образы одной платы | `L-Build Pi Services.yml`, вход `pi` |
| Собрать одну службу | `L-Build Single Service.yml` |
| Собрать консоль площадки | `L-Build Site Image.yml` |
| Выкатить на робота | `L-Deploy and Verify.yml` |
| Проверить сеть раннера | `L-Diagnose Runner Network.yml` |
| Проверки PR | запускаются сами; у себя — `make lint`, `make ci WF="G-Run Tests"` |

## Как запускать

Ветку задаёт `--ref`. У `L-Build Single Service.yml` ветка названа дважды, `--ref` и `branch` — одинаково.

```bash
gh workflow run "L-Build Single Service.yml" --ref develop \
  -f branch=develop -f pi_type=sound -f service=voice-assistant
gh run list --workflow "L-Build Single Service.yml" --limit 3
gh run watch <номер запуска>
```

Ответ HTTP 500 от `gh workflow run` обходит `scripts/dev/gh-workflow-dispatch.sh`:

```bash
scripts/dev/gh-workflow-dispatch.sh "L-Build Single Service.yml" develop branch=develop pi_type=sound service=voice-assistant
```

Нет `gh` — кнопка «Run workflow» на странице
`https://github.com/krikz/rob_box_project/actions/workflows/<файл>`.

## Сборка и выкатка — не одному

Раннер, реестр и робот общие. Прежде чем собирать или выкатывать:

1. скажите об этом остальным (доска агентов или владелец) и убедитесь, что никто не собирает, не выкатывает
   и не держит стенд HIL;
2. перед выкаткой — `python scripts/robot_dev/deploy_gate.py pre <номер PR>`; ответ «НЕЛЬЗЯ» значит нельзя;
3. запустите workflow, в `triggered_by_agent` и `triggered_by_reason` напишите, кто и зачем;
4. после выкатки — `python scripts/robot_dev/deploy_gate.py post <коммит>`.

Пока идут испытания Lyrical, develop на робота не выкатывают — порядок в `docs/runbooks/lyrical-first-trial.md`,
раздел 3.4. Мёрж PR сам ничего на робота не ставит.
