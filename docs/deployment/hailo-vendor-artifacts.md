# Вендорный пак HailoRT — как получить, как разложить, как засеять новый хост

Закрытые артефакты HailoRT (`.deb`, `.whl`, `.so`) **не лежат в git и не
зеркалируются никуда**. Канонический экземпляр живёт в `/opt/rob_box/vendor/`
на build-хосте; с 27.12.2026 там все пять файлов. Этот документ — единственная
инструкция, как его собрать самому и как починить ситуацию, когда пак недоступен.

Решение не размножать эти файлы принято владельцем проекта 2026-09-16:
артефакты Hailo Developer Zone выдаются по аккаунту, и проект не создаёт
новых способов их распространения. Разбор альтернатив (приватный GHCR,
git-lfs, release-ассеты) — `docs/plans/2026-09-15-resource-pack.md` §4.3,
вариант **(б)**.

> Следствие, которое надо принимать осознанно: `/opt/rob_box/vendor` на
> katana — единственная копия. При потере диска пак восстанавливается
> повторным заходом в Developer Zone или, пока жива Vision Pi, из
> установленных на ней пакетов (§3а).

---

## 1. Состав пака

Версия HailoRT, на которую сегодня закреплён проект — **4.24.0**
(`scripts/setup/setup_node.sh:708`, `docker/vision/vision-hailo/Dockerfile:123`).

| Файл | Откуда берётся | Кому нужен |
|---|---|---|
| `hailort-pcie-driver_4.24.0_all.deb` | Developer Zone, скачивание; нет доступа — §3а | **Vision Pi**, хостовый DKMS-драйвер |
| `hailort_4.24.0_arm64.deb` | Developer Zone, скачивание; нет доступа — §3а | **Vision Pi** (`hailortcli`) и как источник `.so` |
| `hailort-4.24.0-cp310-cp310-linux_aarch64.whl` | Developer Zone, скачивание | **build-хост**, Python-биндинг `hailo_platform` в образ Humble (Python 3.10, до переключения) |
| `hailort-4.24.0-cp314-cp314-linux_aarch64.whl` | **собирается из исходников** hailo-ai/hailort v4.24.0, §8 | **build-хост**, `hailo_platform` в образ Lyrical (Python 3.14) |
| `libhailort.so.4.24.0` | **извлекается вручную** из `hailort_4.24.0_arm64.deb` | **build-хост**, рантайм-библиотека в образ |

Четвёртый файл — самый неочевидный: wheel содержит только Python-обвязку,
но не саму библиотеку (`docker/vision/vision-hailo/Dockerfile:115`).
Скрипта, который бы её извлекал, в проекте нет — шаг ручной, см. §3.

---

## 2. Скачивание из Developer Zone

1. Завести аккаунт на <https://hailo.ai/developer-zone/> (регистрация
   обязательна, анонимной ссылки на эти файлы не существует — именно
   поэтому они не скачиваются скриптом).
2. Раздел **Software Downloads → HailoRT**, выбрать версию **4.24.0**
   и платформу **Hailo-8 / aarch64**.
3. Скачать три файла из таблицы §1 (те, что помечены «Developer Zone,
   скачивание»).

Если берёшь другую версию HailoRT — менять придётся не только имена
файлов, но и `hailo_version` в `scripts/setup/setup_node.sh:708`, и имена
в `docker/vision/vision-hailo/Dockerfile:123-125`, и в обоих
build-workflow (`L-Build Vision Pi Services.yml:512`,
`L-Build Single Service.yml:489`). Версия зашита в пяти местах — это
известный техдолг, его закрывает манифест ресурсов из
`docs/plans/2026-09-15-resource-pack.md`.

---

## 3. Извлечение `libhailort.so.4.24.0` из `.deb`

Ручной шаг, выполняется один раз на любой Linux-машине (не обязательно
arm64 — распаковка архива, не установка):

```bash
mkdir -p /tmp/hailort-extract
dpkg-deb -x hailort_4.24.0_arm64.deb /tmp/hailort-extract
find /tmp/hailort-extract -name 'libhailort.so*'
```

Забирать нужно файл с полной версией в имени — `libhailort.so.4.24.0`,
а не симлинк `libhailort.so`. Образ делает симлинк сам
(`docker/vision/vision-hailo/Dockerfile:125`).

---

## 3а. `.deb` из установленного пакета

Файлы потеряны, а на плате пакет стоит и цел (`dpkg -V hailort hailort-pcie-driver`
молчит) — его собирает обратно `dpkg-repack`. С платы только читаем, `sudo` не нужен:

```bash
# Vision Pi → katana: файлы пакетов, их сценарии и запись о них в dpkg
ssh ros2@10.1.1.11 'cd / && { dpkg -L hailort hailort-pcie-driver | sed "s#^/##"; \
  ls var/lib/dpkg/info/hailort.* var/lib/dpkg/info/hailort-pcie-driver.*; echo var/lib/dpkg/status; } \
  | sort -u | tar --no-recursion --owner=0 --group=0 -czf - -T - 2>/dev/null' > hailo.tar.gz

docker run --rm -v "$PWD:/w" ubuntu:24.04 bash -c '
  apt-get update -qq && apt-get install -y -qq dpkg-repack >/dev/null
  mkdir -p /r/usr/lib /r/var/lib/dpkg/updates && ln -s usr/lib /r/lib
  tar xzf /w/hailo.tar.gz -C /r --keep-directory-symlink
  cd /tmp && dpkg-repack --root=/r hailort hailort-pcie-driver
  for deb in *.deb; do                       # dpkg-repack пишет conffiles дважды
    dpkg-deb -R $deb /x && sort -u /x/DEBIAN/conffiles -o /x/DEBIAN/conffiles
    dpkg-deb --root-owner-group --build /x /w/$deb && rm -rf /x
  done'
```

Сумма такого файла своя: время сборки в нём другое. Содержимое сверяется с суммами
поставщика, они лежат внутри пакета: `dpkg-deb -x`, затем `md5sum -c` по
`/var/lib/dpkg/info/<пакет>.md5sums` с платы.

Так 27.12.2026 собраны оба `.deb` в `/opt/rob_box/vendor` на katana: 41 и 66 файлов
сошлись, сценарии установки те же, `libhailort.so.4.24.0` внутри — тот же, что в паке.
Проверены в чистой arm64-системе: `hailortcli --version` отвечает 4.24.0, драйвер из
пакета собирается под ядро платы, `6.8.0-1068-raspi`.

---

## 4. Раскладка по хостам

### 4.1 Build-хост (katana)

Нужны колесо под Python образа и `.so`. Образы Lyrical (Python 3.14) берут колесо cp314 (§8), образы Humble
(Python 3.10, develop до переключения) — cp310; пока собираются обе линии, в каталоге лежат оба колеса:

```bash
sudo mkdir -p /opt/rob_box/vendor
sudo cp hailort-4.24.0-cp314-cp314-linux_aarch64.whl /opt/rob_box/vendor/   # Lyrical
sudo cp hailort-4.24.0-cp310-cp310-linux_aarch64.whl /opt/rob_box/vendor/   # Humble, до переключения
sudo cp libhailort.so.4.24.0 /opt/rob_box/vendor/
sudo chmod 0644 /opt/rob_box/vendor/*
```

Отсюда их забирает хук `scripts/ci/fetch_hailort_wheel.sh` перед сборкой
`vision-hailo` (`pre_build: fetch_hailort_wheel` в `docker/build-manifest.yaml`).

Раннеры сборки — контейнеры. Каталог они видят через том
`/opt/rob_box/vendor:/opt/rob_box/vendor:ro` в `docker/build/docker-compose.yaml`
(#6302). До 20.12.2026 этого тома не было: хук находил файлы только в `/tmp`
(хостовый `/tmp` проброшен в раннеры как `/tmp:/tmp`), куда их скопировали руками.
`/tmp` система чистит при загрузке, поэтому после перезагрузки katana сборка
упала бы. Путь через `/tmp` оставлен как аварийный; держать там копии не нужно.

После первой раскладки файлов или смены тома раннеры надо пересоздать, когда
сборок нет (том подключается при создании контейнера):

```bash
cd ~/rob_box_project/docker/build
docker compose up -d --no-deps github-runner-1 github-runner-2 github-runner-3 github-runner-4 \
  github-runner-5 github-runner-6 github-runner-7 github-runner-8
docker exec build-github-runner-1 ls /opt/rob_box/vendor
```

### 4.2 Vision Pi

Нужны оба `.deb`, они лежат в паке на katana:

```bash
scp 'ros2@192.168.2.122:/opt/rob_box/vendor/*.deb' /tmp/
sudo mkdir -p /opt/rob_box/vendor
sudo mv /tmp/hailort-pcie-driver_4.24.0_all.deb /tmp/hailort_4.24.0_arm64.deb /opt/rob_box/vendor/
```

Дальше их ставит `setup_hailo_ai_hat()` в `scripts/setup/setup_node.sh:707`
(DKMS-сборка драйвера + `hailortcli`). Функция сама проверяет наличие
железки через `lspci` и молча выходит, если AI HAT не воткнут.

---

## 5. Проверка

```bash
# Build-хост: колесо своей линии и библиотека на месте (cp314 — Lyrical, cp310 — Humble)
ls -la /opt/rob_box/vendor/hailort-4.24.0-cp314-cp314-linux_aarch64.whl \
       /opt/rob_box/vendor/hailort-4.24.0-cp310-cp310-linux_aarch64.whl \
       /opt/rob_box/vendor/libhailort.so.4.24.0

# Vision Pi: драйвер поднялся и видит чип
lspci | grep -i hailo
hailortcli scan          # ожидается устройство hailo8
```

`hailortcli scan`, возвращающий `hailo8`, — это приёмка по ADR-0089 §9. Импорт
`hailo_platform` туда **не входит**: без библиотеки узел не падает, а пишет
причину и событий не даёт (ADR-0099 §2.1).

### Контрольные суммы

Записаны в списке ресурсного пака, `docker/vision/scripts/resource_pack/manifest.yaml`.
У обоих `.deb` это суммы нашей сборки (§3а), у колеса cp314 — тоже своей (§8), у
`libhailort.so.4.24.0` — файла поставщика. Скачаете `.deb` из Developer Zone — их сумма
будет другой: впишите её в список вместе с файлом.

---

## 6. Что происходит, когда пака нет

| Где | Поведение сегодня | Что делать |
|---|---|---|
| **Vision Pi**, `setup_node.sh:731-738` | Печатает предупреждение с перечнем недостающих `.deb` и путём, куда их положить, и выходит с кодом 0 — setup продолжается | Выполнить §2 и §4.2, перезапустить setup |
| **Build-хост**, `L-Build Vision Pi Services.yml:517-519` | `::error::<файл> не найден ни в /opt/rob_box/vendor, ни в /tmp` и **`exit 1`** — job падает, вся сборка vision не проходит | Выполнить §2, §3 и §4.1 на katana |
| **Рантайм** в собранном образе без биндинга | Узел стартует, пишет причину и пропускает кадры, перезапусков по кругу нет (ADR-0099 §2.1) | Пересобрать образ после засева build-хоста |

Жёсткое падение сборки — сознательное: образ `vision-hailo` без Hailo
бесполезен, и узнать об этом лучше в CI, чем найти stub на роботе.

---

## 7. Засев нового build-хоста

Автоматики нет — процедура ручная, и это принятая цена решения не
зеркалировать вендорные файлы:

1. §2 — скачать три файла из Developer Zone (нужен аккаунт). Аккаунта нет, а
   Vision Pi жива — §3а.
2. §3 — извлечь `libhailort.so.4.24.0` из `.deb`.
3. §4.1 — разложить wheel и `.so` в `/opt/rob_box/vendor/`.
4. §5 — проверить наличие и снять sha256.
5. Прогнать сборку `vision-hailo` через `L-Build Single Service.yml`
   и убедиться, что шаг `Fetch HailoRT wheel + lib` прошёл.

---

## 8. Колесо под Python 3.14 (ROS 2 Lyrical, #6302)

Hailo выпускает колесо `hailort` только под cp310–cp312, а образы Lyrical (Ubuntu 26.04) — на Python 3.14.
Обвязка `hailo_platform` — открытый код (<https://github.com/hailo-ai/hailort>, MIT), поэтому колесо cp314
собирается из тега **той же версии**, что `libhailort.so` и `hailort_service`/драйвер на Vision Pi (4.24.0),
и линкуется с `libhailort.so.4.24.0` из этого пака. Собственной копии закрытых артефактов не появляется:
колесо содержит только модуль `_pyhailort` и Python-код `hailo_platform`, библиотека по-прежнему ставится
из пака (`docker/vision/vision-hailo/Dockerfile`).

```bash
# на любой машине с docker (amd64), без QEMU, ≈2 мин компиляции
scripts/build/hailort_wheel_cross.sh /opt/rob_box/vendor/libhailort.so.4.24.0 /tmp/hailort-cp314 \
    localhost:5000/krikz/rob_box_base:ros2-zenoh-lyrical          # arm64-база: из неё берётся pyconfig.h
sudo cp /tmp/hailort-cp314/hailort-4.24.0-cp314-cp314-linux_aarch64.whl /opt/rob_box/vendor/
```

- Кросс-компилятор — `g++-aarch64-linux-gnu` из Resolute в amd64-контейнере `ros:lyrical-ros-base` (тот же
  Python 3.14); pybind11 — по пину hailort (2.13.6), с заголовками 3.14 собирается без правок.
- Признак успеха: в колесе `hailo_platform/pyhailort/_pyhailort.cpython-314-aarch64-linux-gnu.so`
  (`file` → `ARM aarch64`). Первая сборка 19.12.2026: 510 232 байта,
  sha256 `8c7beac86f81d96a6a319cd130d3db6b63ef814a294956c6d509c5e295603640` (сверка — манифест ресурсного пака).
- Зависимости колеса в образе — из apt (`python3-numpy`, `python3-netifaces`, `python3-netaddr`: колёс
  netifaces под 3.14 нет), само колесо ставится `pip --no-deps`.
- Проверено на arm64 (QEMU, база Lyrical): `import hailo_platform` → `4.24.0`, `Device.scan()` без падения.
  **Вывод на настоящем Hailo-8 этим не проверяется** — только образом Lyrical на Vision Pi.

---

## Связанное

- ADR-0089 — AI HAT+ Hailo-8 deployment, фазы и acceptance
- ADR-0099 — откуда в образе библиотека и что без неё
- ADR-0018 — честная деградация вместо тихого падения
- `docs/plans/2026-09-15-resource-pack.md` — манифест ресурсов, §4 про
  закрытые артефакты
- `scripts/setup/setup_node.sh:707` — `setup_hailo_ai_hat()`
- `docker/vision/vision-hailo/Dockerfile:113-131` — установка биндинга
