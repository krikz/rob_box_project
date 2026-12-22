# Разработка

Правила работы — в [AGENTS.md](../../AGENTS.md), это единственная точка входа. Здесь лежат справочники, на которые
он ссылается.

| Документ | О чём |
|---|---|
| [DOCKER_STANDARDS.md](DOCKER_STANDARDS.md) | что монтируется, а что копируется в образ; как останавливается контейнер; команда ROS в работающем контейнере; порядок для нового сервиса |
| [DOCKER_SUBMODULE_CACHE.md](DOCKER_SUBMODULE_CACHE.md) | как сборка замечает новый коммит субмодуля и что дописать, если субмодуль новый |
| [DOCKER_TAG_MANAGEMENT.md](DOCKER_TAG_MANAGEMENT.md) | прежний порядок с тегами образов, 2025 год; сейчас теги пишет CI — [DEPLOYMENT_WORKFLOW.md](../deployment/DEPLOYMENT_WORKFLOW.md) |
| [LINTING_GUIDE.md](LINTING_GUIDE.md) | линтеры: как запустить у себя, частые замечания |
| [PYTHON_STYLE_GUIDE.md](PYTHON_STYLE_GUIDE.md) | стиль Python |

## Рядом

| Нужно | Куда смотреть |
|---|---|
| Собрать образ на своей машине | [CI_CD_PIPELINE.md](../CI_CD_PIPELINE.md#локальная-сборка-docker-образов) |
| Как код попадает на робота | [DEPLOYMENT_WORKFLOW.md](../deployment/DEPLOYMENT_WORKFLOW.md) |
| Процесс: координатор, воркеры, приёмка | [claude-coordinator-robot-flow.md](../process/claude-coordinator-robot-flow.md) |
| Как устроена система | [SYSTEM_OVERVIEW.md](../architecture/SYSTEM_OVERVIEW.md) |
| Скрипты репозитория | [scripts/README.md](../../scripts/README.md) |
| Пробы без робота: консоль, движение, метки, RTAB-Map | [tools/dev/README.md](../../tools/dev/README.md) |
| Питание платы и USB-устройства | `scripts/diagnostics/power/power_help.sh` |
| Битые ссылки в документах | `scripts/diagnostics/check_links.py` |

**Навигация:** [← Назад в docs/](../README.md)
