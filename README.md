<div align="center">
  <img src="assets/logo.svg" alt="РОББОКС" width="420"/>

  **Робот на четырёх колёсах: ездит сам, разговаривает, узнаёт людей, читает таблички и поёт.**

  [![Тесты](https://github.com/krikz/rob_box_project/actions/workflows/G-Run%20Tests.yml/badge.svg)](https://github.com/krikz/rob_box_project/actions/workflows/G-Run%20Tests.yml)
  [![Проверка кода](https://github.com/krikz/rob_box_project/actions/workflows/G-Lint%20Code.yml/badge.svg)](https://github.com/krikz/rob_box_project/actions/workflows/G-Lint%20Code.yml)
  [![Сборка](https://github.com/krikz/rob_box_project/actions/workflows/L-Build-All-Services.yml/badge.svg)](https://github.com/krikz/rob_box_project/actions/workflows/L-Build-All-Services.yml)

  <img src="docs/assets/readme/hero.webp" alt="РОББОКС слушает, думает, говорит, поёт, радуется и засыпает" width="100%"/>
</div>

РОББОКС — образовательный проект робота для помещений: три Raspberry Pi 5 на борту, ROS 2 Lyrical, Docker и Zenoh. Ведёт его
товарищ Шифу; код и документы пишут люди и AI-агенты по правилам из [AGENTS.md](AGENTS.md).

[Что умеет](#скажите-ему) · [Лицо](#лицо) · [Как устроен](#как-устроен) · [Как думает](#как-он-понимает-фразу) · [Кто рулит](#кто-рулит) · [Мостик](#мостик) · [Стенд](#стенд) · [Куда дальше](#куда-дальше)

## Скажите ему…

| Скажите | И он |
|---|---|
| «Робот, поезжай к дивану у кухни» | едет по карте, на которой помнит мебель, и объезжает людей. Доехал — скажет; не доехал — тоже скажет ([ADR-0169](docs/adr/0169-semantic-map-layer-static-objects.md)) |
| «Объедь столовую и холл» | собирает маршрут и слушает по дороге: «подожди», «поехали», «не надо туда» ([ADR-0165](docs/adr/0165-action-chain-after-answer.md)) |
| «Иди за мной» | едет следом, пока не скажут «стой» |
| «Что тут написано?» | читает таблички, вывески и листы перед камерой и помнит, где они висят |
| «Понаблюдай, курит ли он» | смотрит за человеком и рассказывает, что увидел |
| «Меня зовут Аня» | в другой раз узнает по голосу и лицу, а незнакомцу сам придумает кличку ([ADR-0164](docs/adr/0164-person-identity-face-voice-nickname.md)) |
| «Спой про весну», «включи клубняк» | поёт своим голосом и сочиняет музыку на своём синтезаторе ([ADR-0175](docs/adr/0175-chimera-audio-integration.md), [ADR-0149](docs/adr/0149-arranger-v2-dj-engine.md)) |
| «Какая завтра погода?» | погоду, новости и курсы берёт из источников, а не из памяти модели |

То же самое можно написать ему в [Telegram](src/rob_box_telegram/README.md) — или сесть за руль в [шлеме](#мостик).

### Одно поручение от начала до конца

<div align="center">
  <img src="docs/assets/readme/story.webp" alt="Робот едет проверять санузел, узнаёт курящего сантехника и докладывает начальнику" width="840"/>
</div>

Запись из шлема оператора, 18.12.2026: настоящий робот на [стенде](#стенд). Просьба была одной фразой; ехать, смотреть, узнавать и
докладывать он решал сам.

## Лицо

Глаза, губы и задние огни — 381 светодиод и 37 сцен. Кадр рисует код, 25 раз в секунду: губы идут за гласными речи, зрачки — за тем, кто
говорит, эквалайзер — за музыкой.

<div align="center">
  <img src="docs/assets/readme/faces.webp" alt="Двенадцать выражений лица" width="100%"/>
</div>

Все сцены — в [галерее](src/rob_box_animations/docs/ANIMATIONS.md), код — [`rob_box_animations`](src/rob_box_animations/README.md), драйвер
панелей — [ros2leds](https://github.com/krikz/ros2leds).

## Как устроен

<div align="center">
  <img src="docs/assets/readme/architecture.svg" alt="Три платы на борту и то, что снаружи" width="100%"/>
</div>

| Плата | Адрес | Службы |
|---|---|---|
| **Main Pi** | `10.1.1.10` | [`docker/main`](docker/main/docker-compose.yaml) |
| **Vision Pi** | `10.1.1.11` | [`docker/vision`](docker/vision/docker-compose.yaml) |
| **Sound Pi** | `10.1.1.12` | [`docker/sound`](docker/sound/docker-compose.yaml) |
| **Площадка** | сервер katana | [`docker/site`](docker/site/compose.site.yaml) |

- **Одна функция — один контейнер**; узлы говорят по ROS 2 через Zenoh. Что делает каждая служба — [SYSTEM_OVERVIEW.md](docs/architecture/SYSTEM_OVERVIEW.md#4-службы).
- **Всё, чем он едет и тормозит, — на Main Pi.** Пропали сеть, модель или соседняя плата — препятствия он видит и останавливается.
- **Привод:** четыре мотор-колеса от электросамоката и четыре VESC на CAN, драйвер [vesc_nexus](https://github.com/krikz/vesc_nexus).
- **Датчики:** лидар LSLIDAR N10, камера OAK-D Lite, камера в потолок, микрофоны ReSpeaker.
- **Питание:** две батареи Li-ion на 36 В. Стоя робот живёт без провода 34 минуты — замер 27.12.2026 — и заранее просит зарядку.

Схемы, размеры и подключение — [HARDWARE.md](docs/architecture/HARDWARE.md), сеть — [NETWORK_TOPOLOGY.md](docs/architecture/NETWORK_TOPOLOGY.md).

## Как он понимает фразу

<div align="center">
  <img src="docs/assets/readme/phrase.svg" alt="Слух, знакомая просьба кодом или новая моделью, дело, ответ об исходе" width="100%"/>
</div>

**Код решает, модель говорит** ([ADR-0148](docs/adr/0148-code-decides-llm-speaks.md)). Модель выбирает, что сделать; делает код, и он же следит, чем
кончилось. Поэтому робот не говорит «поехал», если стоит. Ядро диалога — отдельный пакет, на нём работают и робот, и Telegram, и ТАРС, помощник
оператора ([как идёт реплика](docs/architecture/dialog-v2-overview.md)).

## Кто рулит

<div align="center">
  <img src="docs/assets/readme/wheel.svg" alt="Стоп, пульт, шлем, Telegram, доворот, навигация" width="100%"/>
</div>

Порядок один на всех: ни модель, ни навигация не обойдут того, кто выше ([ADR-0081](docs/adr/0081-teleop-floor-twist-mux-bridge.md)). Перед
препятствием тормозит отдельный узел — по лидару и сам по себе.

## Мостик

<div align="center">
  <img src="docs/assets/readme/bridge.webp" alt="Капитанский мостик: экран с камерой робота, карта под ногами, стена «Голова робота»" width="100%"/>
</div>

Консоль оператора для шлема Quest и обычного браузера: на экране — глаза робота, под ногами — карта и лучи лидара, справа — что он услышал,
что решил и что делает. На снимке — симулятор мостика: он запускается без робота, `npm run dev:sim`
([как](src/rob_box_quest/webxr_client/README.md)). Устройство — [captain-bridge.md](docs/architecture/captain-bridge.md).

## Стенд

<div align="center">
  <img src="docs/assets/readme/floor.webp" alt="Новогодний холл в симуляторе: робот выезжает из коридора мимо ёлки и людей, на губах — 2027" width="840"/>
</div>

Прежде чем ехать по полу, робот едет по нарисованному этажу: Gazebo считает мир, а думают и ведут настоящие платы. Так сняты и поручение
[выше](#одно-поручение-от-начала-до-конца), и проезд [склада](docs/assets/hil/depot-coverage.gif), и [постройка карты](docs/assets/hil/corridor_mapping.gif).
Люди на этаже — манекены: ходят на перемену, работают за столами, уступают дорогу. На картинке холл снят в Gazebo, а робот поставлен в кадр
отдельно: его CAD-модель и лицо, которое рисует тот же код, что на настоящем.

<div align="center">
  <img src="docs/assets/readme/stand.svg" alt="Gazebo считает мир и датчики, платы робота работают как на полу" width="100%"/>
</div>

Как включить — [hil-video.md](docs/runbooks/hil-video.md), этаж с людьми — [hil-building.md](docs/runbooks/hil-building.md), зрение на стенде —
[hil-vision.md](docs/runbooks/hil-vision.md).

## Куда дальше

| Нужно | Где |
|---|---|
| Работать в репозитории | [AGENTS.md](AGENTS.md) — единственная точка входа |
| Поднять робота, починить | [QUICK_START.md](docs/guides/QUICK_START.md), [TROUBLESHOOTING.md](docs/guides/TROUBLESHOOTING.md) |
| Понять слово | [CONTEXT.md](CONTEXT.md) — словарь |
| Узнать, почему так | [решения Шифу](docs/shifu-decisions.md), [ADR по темам](docs/adr/README.md) |
| Собрать и выкатить | [CI_CD_PIPELINE.md](docs/CI_CD_PIPELINE.md) |
| Остальное | [карта документации](docs/README.md) |
