# Права на руль и голос — контракт сервисов арбитра

Как устроено сейчас: сервисы `/avatar_arbiter/acquire_floor` и `/avatar_arbiter/release_floor` узла `avatar_arbiter` на
типах `src/rob_box_supervisor_msgs/srv/{AcquireFloor,ReleaseFloor}.srv`. Источник истины — код и `.srv`; при расхождении
правится этот файл. Почему так — [ADR-0028](../adr/0028-avatar-supervisor.md) §4.2–§4.5.

## Сервисы

| Сервис | Запрос | Ответ |
|---|---|---|
| `acquire_floor` | `client_id`, `floor` | `granted`, `held_by`, `reason`, `applied` |
| `release_floor` | `client_id`, `floor` | `success`, `reason`, `applied` |

`floor` — `teleop` (руль) или `voice` (голос). Просьба — поля запроса; JSON внутри строки сервер не принимает.

Клиенты зовут не арбитр, а `/supervisor/execute` (`ExecuteCommand.srv`): `avatar_supervisor` передаёт просьбу арбитру и
возвращает его ответ.

## Причины в ответе

Строки постоянные, клиент сравнивает их как есть.

| `reason` | Что случилось |
|---|---|
| `granted` | право выдано; повторная просьба того же клиента — тоже оно |
| `held_by_other` | право у другого, `held_by` называет его |
| `released` | держатель отпустил право |
| `permission_denied` | отпустить просит не держатель |
| `bad_request` | пустой `client_id` или незнакомый `floor` |
| `supervisor_in_monitor_mode` | узел наблюдает: просьба принята, но ничего не изменено, `applied=false` |

## Если типы не собраны

Пакета `rob_box_supervisor_msgs` нет в образе — узел пишет одно предупреждение, объявляет те же имена на
`std_srvs/Trigger` и на любую просьбу отвечает `applied=false`, `supervisor_in_monitor_mode`. Прав в таком состоянии он не
выдаёт: по сети нельзя отличить верную просьбу от мусора.

## Чего больше нет

- `set_avatar_mode` и режимы аватара — сняты 27.12.2026, их никто не просил ([ADR-0028](../adr/0028-avatar-supervisor.md)
  §4.1).
- Разбор JSON из `request.data` — снят осенью 2026 (#1904).
