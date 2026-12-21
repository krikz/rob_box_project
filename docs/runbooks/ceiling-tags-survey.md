# Съёмка раскладки меток потолка (#6760)

Раскладка — где в `map` висит каждая метка потолка. Её читают консоль и шлем (`/ceiling_tags/layout`, #5888) и
перелокализация по меткам (`ceiling_relocalization_node`, #5896). В симе раскладку даёт мир (`<мир>.tags.json`), на
роботе её снимает сам робот: проезд под метками, пока rtabmap держит позу по карте.

Код: `src/rob_box_perception/rob_box_perception/ceiling_tags_survey.py` (ядро),
`src/rob_box_perception/rob_box_perception/ceiling_tags_survey_node.py` (съёмка),
`src/rob_box_perception/rob_box_perception/ceiling_tags_layout_node.py` (издатель из файла).

## Когда

- Карта та, по которой робот будет ездить: раскладка живёт в кадре `map` этой карты. Пересняли карту — снять заново.
- Метки потолка видны: на Vision в `ceiling-camera` работает детектор (`CEILING_APRILTAG_ENABLED=true`, по умолчанию
  с #6760), строка `[7] метки потолка` в `trial_checks.sh` — PASS.
- rtabmap в локализации, поза верная (на Main `[6]` и сверка по меткам стен OAK-D).

## Как

1. На Main, в контейнере `perception` (там есть пакет и TF):

   ```bash
   docker exec -it perception bash -lc 'source /ws/install/setup.bash && \
     python3 -m rob_box_perception.ceiling_tags_survey_node --ros-args \
       -p out:=/dev/shm/ceiling_tags/<карта>.tags.json -p map_name:=<карта>'
   ```

2. Провести робот под каждой меткой медленно: ход до 0,1 м/с, разворот до 0,2 рад/с — быстрее кадр отбрасывается
   (`moving`/`turning`). Под меткой лучше проехать с двух-трёх курсов: тогда разброс проверяет и TF камеры.
3. Раз в 10 с нода пишет файл и сводку: по каждой метке — где, сколько кадров, разброс, взята ли. Метка берётся при
   10+ кадрах и разбросе центра p90 до 5 см. Ctrl-C — файл дописывается.
4. Забрать файл: `docker cp perception:/dev/shm/ceiling_tags/<карта>.tags.json .`

## Что смотреть в сводке

- **Разброс больше 5 см у всех меток, хотя ехали медленно** — ось камеры в URDF повёрнута не так
  (`docs/guides/ceiling-camera-calibration.md` §5) или поза rtabmap плывёт. Метка, снятая с разных курсов, расползается
  кругом радиусом около смещения метки от оси камеры.
- **Много `no_pose`** — нет TF `map → base_footprint` на штамп кадра: rtabmap не локализован или кадр старше буфера TF.
- **Много `off_axis`** — метка проходила у края кадра (дальше 10° от оси; поле камеры 26,6° × 20,2°, на потолке
  в 1,6 м это 0,75 × 0,56 м, круг приёма — радиус 0,28 м): проехать ближе под ней.
- **Высота** — от `base_footprint` до метки; у всех меток одного потолка должна совпасть до сантиметров.

## Куда положить файл

Рядом с базой карты, тем же именем с `.tags.json` вместо `.db`:

| база | раскладка |
|---|---|
| `/maps/place-masterskaja.db` | `/maps/place-masterskaja.tags.json` |
| `/maps/place-a/rtabmap.db` | `/maps/place-a/rtabmap.tags.json` |

`/maps` — это `docker/main/maps` чекаута на Main Pi (том `rtabmap`). Скопировать снятый файл:

```bash
docker cp perception:/dev/shm/ceiling_tags/<карта>.tags.json ~/rob_box_project/docker/main/maps/<база>.tags.json
```

- **Карта как артефакт (#5311).** Выгрузка и возврат базы должны нести и `.tags.json` рядом с ней: без него после
  возврата карты метки пропадут с плана молча.
- **Пересняли карту — снять раскладку заново:** кадр `map` новой базы другой, старый файл к ней не подходит.
- **Стенд HIL** держит свой том карт (`HIL_MAPS_DIR`) — и файл там свой; раскладку на стенде издаёт сим.

## Издатель

`ceiling_tags_layout` — узел в контейнере `perception` на Main Pi (launch `internal_dialogue_docker.launch.py`,
`/maps` смонтирован только для чтения). Каждые 5 с:

1. Какая база активна — по правилу `docker/main/scripts/rtabmap/active_db.py resolve`: путь из `/maps/.active_db`,
   если база по нему на месте, иначе `/maps/rtabmap.db` из compose.
2. Есть `<база>.tags.json` — издаёт его в `/ceiling_tags/layout` (защёлкнутая строка, как у сима). Сменилась карта
   или файл — издаёт новую раскладку в тот же такт.
3. Файла нет — не издаёт ничего; если до этого издавал раскладку другой карты — издаёт пустую (`tags: {}`), чтобы
   шлем не рисовал чужие метки.
4. Тему издаёт кто-то ещё (стенд HIL: сим) — молчит, пока тот издаёт.

Журнал: `docker logs perception 2>&1 | grep ceiling_tags_layout`. Для проверки файла вручную, без слежения за картой:

```bash
python3 -m rob_box_perception.ceiling_tags_layout_node --ros-args -p layout_file:=<карта>.tags.json
```
