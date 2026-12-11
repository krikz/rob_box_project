# Проба Э1: консоль Quest с площадки — подъём и снятие (ADR-0178)

> **Состояние.** Порядок составлен 11.12.2026 по пробе на ПК (ADR-0178 §7). На роботе и на katana он
> **не исполнялся**. Первое исполнение делают вместе: тот, кто ведёт сервис обновления, и тот, кто ведёт
> навигацию и стенд HIL. После первого исполнения этот абзац заменяют записью о нём.
>
> **Чего здесь нет.** Порядка замеров Э1 (полоса сеанса, задержка от стика до `cmd_vel`, время остановки
> при обрыве). Его пишут до пробы отдельным разделом; без него проба отвечает только на вопрос
> «консоль открывается с площадки и управляет роботом».

## 1. Что получается

```
шлем, ПК ──https, wss──▶ katana: консоль (quest) ──tcp 127.0.0.1──▶ katana: роутер площадки
                                                                            ▲ ws/7448
робот: узлы ──▶ роутер Main Pi ◀──tcp── шлюз на Main Pi ────────────────────┘
```

- Роутер Main Pi не меняется и не перезапускается.
- Через шлюз проходит только белый список `docker/main/config/site_gateway/whitelist.yaml`.
- Консоль на площадке в Э1 — образ робота (`linux/arm64`) под эмуляцией. Задержка завышена.

## 2. Условия начала

1. Main Pi обновлён (#5369) и принят.
2. Стенд HIL свободен. Тот, кто ведёт навигацию, участвует в пробе.
3. Владелец у робота. Робот стоит на подставке: колёса не касаются пола.
4. На katana и на трёх платах чекаут `develop` не старше PR со стеком площадки.
5. Известны значения:

| Имя | Что это | Где взять |
|---|---|---|
| `ZENOH_SITE_IP` | адрес katana в сети площадки | `ip -4 -br addr` на katana |
| адрес роутера робота в сети площадки | с него приходит соединение шлюза | `docs/runbooks/katana-address-move.md` |
| `ROBOT_ID` | ID робота | `docker/sound/.env` на Sound Pi |
| `QUEST_TAG` | тег образа `quest` на роботе | `docker inspect rob-box-quest --format '{{.Config.Image}}'` на Sound Pi |
| `SERVICE_IMAGE_PREFIX` | реестр образов | та же строка, часть до `:quest-` |
| `QUEST_PIN` | PIN входа в консоль | назначает владелец; в репозиторий не записывать |

## 3. Подъём

Каждый шаг заканчивается проверкой. Проверка не прошла — перейдите к разделу 4.

### 3.1. katana: закрыть порт роутера площадки от всех, кроме робота

В Э1 у роутера площадки нет проверки подлинности. Любой узел сети площадки, который дошёл до `ws/7448`, может
публиковать в 12 тем белого списка, в том числе в `/cmd_vel_quest`. Поэтому порт открывают только роутеру робота.

```bash
sudo iptables -I INPUT 1 -p tcp --dport 7448 ! -s <адрес роутера робота> -j DROP
sudo iptables -S INPUT | grep 7448
```

Проверка: вторая команда печатает правило. Правило живёт до перезагрузки katana.

### 3.2. katana: роутер площадки

```bash
cd ~/rob_box_project/docker/site
export ZENOH_SITE_IP=<адрес katana> ROBOT_ID=<ID робота> QUEST_PIN=<PIN>
export SERVICE_IMAGE_PREFIX=<реестр>/krikz/rob_box QUEST_TAG=<тег>
docker compose -p site -f compose.site.yaml up -d zenoh-site-router
docker inspect zenoh-site-router --format '{{.State.Health.Status}}'
ss -ltn | grep -E ':(7447|7448)\s'
```

Проверка: состояние `healthy`; порт 7447 слушает `127.0.0.1`, порт 7448 — адрес katana.

С машины оператора порт 7448 закрыт (PowerShell):

```powershell
Test-NetConnection <адрес katana> -Port 7448
```

Проверка: `TcpTestSucceeded : False`.

### 3.3. Sound Pi: остановить консоль робота

Два узла `quest_node` на одном роботе одновременно не работают: оба публикуют `cmd_vel_quest`.

```bash
docker stop rob-box-quest
docker ps --filter name=rob-box-quest --format '{{.Names}}'
```

Проверка: вторая команда ничего не печатает. Сторож контейнеров может сообщить владельцу об остановленном
`rob-box-quest`; во время пробы это ожидаемо.

### 3.4. Main Pi: шлюз

```bash
cd ~/rob_box_project/docker/main
docker ps --format '{{.Names}} {{.Status}}' | sed 's/ (.*//; s/Up .*/Up/' | sort > /tmp/before-gateway.txt
ZENOH_SITE_ENDPOINT=ws/<адрес katana>:7448 docker compose -p site-gateway -f compose.site-gateway.yaml up -d
docker inspect zenoh-site-gateway --format '{{.State.Health.Status}}'
curl -s http://127.0.0.1:8001/@/local/router | grep -o -E '"whatami": ?"router"' | wc -l
docker ps --format '{{.Names}} {{.Status}}' | sed 's/ (.*//; s/Up .*/Up/' | sort | diff /tmp/before-gateway.txt -
```

Проверка: состояние `healthy`; у шлюза два соседа-роутера (четвёртая команда печатает `2`): роутер Main Pi и роутер
площадки. Последняя команда печатает одну добавленную строку — `zenoh-site-gateway Up`: основной стек не изменился.

### 3.5. katana: консоль

```bash
cd ~/rob_box_project/docker/site
docker compose -p site -f compose.site.yaml up -d quest
docker logs --tail 30 rob-box-quest-site
docker inspect rob-box-quest-site --format '{{.State.Health.Status}}'
```

Образ под эмуляцией стартует медленно: ждите `healthy` до пяти минут.

Проверка: состояние `healthy`; в журнале есть строка `Запуск ros2 run rob_box_quest quest_node` и нет
строки `quest_node завершился`.

### 3.6. Оператор: открыть консоль

1. С ПК оператора откройте `https://<адрес katana>/`. Примите самоподписанный сертификат.
2. Введите PIN.
3. Проверка: консоль показывает состояние робота (заряд, одометрию). Камеры открываются.
4. Повторите со шлема.

Только после этого двигайте стик. Робот стоит на подставке.

## 4. Снятие

Выполняйте все шаги, в этом порядке, и после удачной пробы, и после неудачной.

```bash
# katana
cd ~/rob_box_project/docker/site
docker compose -p site -f compose.site.yaml down
sudo iptables -D INPUT -p tcp --dport 7448 ! -s <адрес роутера робота> -j DROP

# Main Pi
cd ~/rob_box_project/docker/main
docker compose -p site-gateway -f compose.site-gateway.yaml down

# Sound Pi
docker start rob-box-quest
docker inspect rob-box-quest --format '{{.State.Health.Status}}'
```

Проверка: на Main Pi нет контейнера `zenoh-site-gateway`; на katana нет `zenoh-site-router` и `rob-box-quest-site`;
на Sound Pi `rob-box-quest` в состоянии `healthy`; консоль робота открывается из Wi-Fi робота, как до пробы.

Для `compose down` на katana нужны те же переменные окружения, что для подъёма (раздел 3.2).

## 5. Если не работает

| Что видно | Что посмотреть |
|---|---|
| шлюз не `healthy` | `docker logs zenoh-site-gateway`: стартовый скрипт называет неверную переменную |
| у шлюза один сосед-роутер | адрес и порт в `ZENOH_SITE_ENDPOINT`; правило `iptables` на katana (раздел 3.1) |
| консоль открылась, данных робота нет | `docker logs rob-box-quest-site`; имя темы в `docker/main/config/site_gateway/whitelist.yaml` |
| карты в консоли нет | ожидаемо: истории у `/rtabmap/map` через шлюз нет, большое сообщение в линк не проходит (ADR-0178 §2.4) |
| после обрыва связи действие в консоли не завершается | ожидаемо: вызов, сделанный во время обрыва, остаётся без ответа (ADR-0178 §5) |

## 6. Что записать после пробы

В #5408: время, чекаут, вывод проверок разделов 3 и 4, что открылось в консоли с ПК и со шлема, что не открылось.
Замеры — по своему разделу, когда он будет написан.
