# Main Pi: переустановка системы на новой карте

Как поставить Ubuntu Server 24.04 LTS на новую карту памяти Main Pi и вернуть плату в работу (#5369).
Старую карту этот порядок не меняет: она остаётся для отката. Текст следует ASD-STE100 на русском.

**Состояние: порядок на плате не выполнялся; он запасной.** 10.12.2026 Шифу выбрал другой путь: обновление
Main Pi на месте до Ubuntu 26.04 (#5369). Этот порядок нужен, когда карта вышла из строя или плату ставят заново.
Скрипты из §5 и §7 проверены тестами
(`scripts/setup/tests/test_main_can_overlays.py`, `scripts/setup/tests/test_setup_node_wifi_psk.py`).
Четыре вещи проверит только плата: загрузка Ubuntu 24.04 на этой ревизии платы (§0.2), CAN-шилд с ядром 6.8,
первый деплой на пустую карту и холодный старт. Их проверяют §4, §7 и §9.
Если проверка не прошла, выполните §10 (откат).

Связано: #5369, #5352, #5364, #5417, `docs/runbooks/katana-address-move.md`, `host/README.md`.

---

## 0. Что переносится и кто это ставит

| Что | Откуда | Кто ставит | Раздел |
|---|---|---|---|
| Ubuntu Server 24.04 LTS; имя платы `RPNAV`; пользователь `ros2`; вход ssh по паролю; Wi-Fi `ROS2`, страна `RU`; пояс `Europe/Moscow` | Raspberry Pi Imager | человек | §3 |
| ключи ssh платы `/etc/ssh/ssh_host_*`; `~/.ssh/authorized_keys` | копия со старой карты | человек | §4 |
| netplan: `eth0` metric 100, `wlan0` metric 600 | копия со старой карты. Без копии файл пишет `setup_node.sh main` и спрашивает пароль Wi-Fi | человек | §4, §5 |
| `net.core.rmem_max` в `/etc/sysctl.d/99-cyclone.conf` | копия со старой карты (#5417) | человек | §4 |
| файл подкачки 4 ГБ | создаётся заново | человек | §4 |
| docker; чекаут; юнит `robbox-main.service`; chrony в роли сервера времени; агент chuangong; needrestart; `cgroup_enable=memory`; `insecure-registries`; `can-utils` | репозиторий | `scripts/setup/setup_node.sh main` | §5 |
| зеркало Docker Hub и прокси apt на katana | репозиторий | `docker/build/scripts/configure_raspberry_pi.sh` | §6 |
| оверлеи CAN в `config.txt`; сервис `can-setup` | репозиторий | `host/main/install_host_scripts.sh`, затем перезагрузка | §7 |
| карты rtabmap `docker/main/maps`; `docker/main/.env.secrets` | копия со старой карты | человек | §8 |
| образы контейнеров; `.deployed.env`; срок старта containerd; таймер часов; ровная отправка TCP на `eth0` (`robbox-tcp-pacing.service`, #5711) | реестр katana и репозиторий | деплой `L: Deploy and Verify` | §8 |

### 0.1 Что этот порядок не переносит

Замер 10.12.2026: это есть на старой карте, и ни один скрипт репозитория этого не ставит.

| Что | Почему не переносится |
|---|---|
| `/etc/udev/rules.d/80-movidius.rules` (права USB для камеры OAK-D) | Камера стоит на Vision Pi |
| `/usr/local/bin/gpio` (программа от 30.08.2025) | В репозитории её никто не вызывает |
| группа `realtime` с пользователем `ros2` | Файла пределов для неё на плате нет |
| спаривание Bluetooth с пультом «ExpressLRS Joystick» | Запись лежит под адресом адаптера, которого в плате нет |
| пакеты, поставленные руками: `bluez`, `evtest`, `joystick`, `inputattach`, `fastdds-tools`, `python3-can`, `python3-spidev`, `python3-bleak`, `raspi-utils`, `nbd-client`, `tree` и другие | Стек робота работает в контейнерах |
| файлы в `/home/ros2` вне чекаута | Данные опытов, а не настройка платы |

Если после переустановки не работает то, что работало раньше, сначала проверьте эту таблицу.
Полная копия настроек старой системы от 10.12.2026 лежит на katana: `~/backups/main-pre-26.04-2026-12-10/`
(`system.tar.gz` — `/etc` целиком, `home-small.tar.gz` — домашняя папка).

### 0.2 Чем Main Pi отличается от двух других плат

Замер 10.12.2026.

| | Main Pi | Vision Pi и Sound Pi |
|---|---|---|
| плата | Raspberry Pi 5 Rev 1.1, 16 ГБ, код ревизии `e04171` | Raspberry Pi 5 Rev 1.0, 8 ГБ, код ревизии `d04170` |
| система | Ubuntu 25.04, ядро 6.14 | Ubuntu 24.04, ядро 6.8 |
| загрузчик платы (EEPROM) | от 23.09.2024 | Vision Pi — от 23.09.2024, Sound Pi — от 08.12.2025 |

Ubuntu 24.04 работает на двух платах Rev 1.0. На плате Rev 1.1 в этом проекте её не запускали.
Поддержка этой ревизии входит в Ubuntu начиная с выпуска 24.04.2 (заметки выпуска: `Add support for Pi 2712D0 stepping`).
Берите образ не старее 24.04.2. Если плата с новой картой не загрузилась, выполните §10.

Что уже проверено на Ubuntu 24.04 (Sound Pi, ядро 6.8.0-1068): модуль `mcp251x` и оверлеи `mcp2515-can0`
и `mcp2515-can1` в системе есть; файлы дерева устройств для ревизии Rev 1.1 (`bcm2712d0-rpi-5-b.dtb`) тоже.

Загрузчик хранится в плате, а не на карте. Обновление пакетов на новой системе может его обновить;
после отката на старую карту он останется новым. На Sound Pi загрузчик уже обновлён, плата работает.

---

## 1. Перед началом

1. Получите разрешение Шифу. Во время работы робот не ездит и не отвечает.
2. Убедитесь, что сеанса HIL нет: на Main Pi нет файла `/tmp/hil.lock`.
3. Подготовьте:
   - новую карту microSD, не меньше 64 ГБ. На старой карте занято 34 ГБ из 114 (замер 10.12.2026);
   - кардридер и компьютер с программой Raspberry Pi Imager;
   - пароль пользователя `ros2`. Он тот же, что на Vision Pi и Sound Pi: с ним на плату входит деплой;
   - пароль сети Wi-Fi `ROS2`.
4. Убедитесь, что реестр на katana отвечает. На katana выполните `curl -s http://192.168.2.122:5000/v2/`.
   Ожидайте: `{}`.
5. Поставьте робота на подставку. Ведущие колёса не должны касаться пола до конца §9.

Команды `ssh` и `scp` в этом порядке идут с katana через проброс портов на роутере робота:
адрес `192.168.2.121`, порт `2220` (`docs/runbooks/katana-address-move.md`, §9.1).
Новая карта стоит в той же плате, поэтому адреса платы не меняются: роутер робота выдаёт их по MAC.

---

## 2. Копия со старой карты

Архивы из этого раздела содержат секреты: закрытые ключи ssh платы, пароль Wi-Fi, `.env.secrets`.
Не копируйте их в репозиторий и в issue.

1. На Main Pi запишите число узлов карты. Оно нужно для сверки в §9.

   ```bash
   docker logs --tail 1 rtabmap
   ```

   Ожидайте: строка кончается на `(local map=…, WM=N)`. Запишите `N`. 10.12.2026 `N` равно 773.

2. Остановите стек.

   ```bash
   sudo systemctl stop robbox-main.service
   docker ps --format '{{.Names}}' | wc -l
   ```

   Ожидайте: `0`.

3. Снимите два архива.

   ```bash
   cd ~/rob_box_project
   sudo tar -czpf /tmp/main-maps-and-secrets.tar.gz docker/main/maps docker/main/.env.secrets
   sudo tar -czpf /tmp/main-host-files.tar.gz -C / \
       etc/ssh/ssh_host_ecdsa_key etc/ssh/ssh_host_ecdsa_key.pub \
       etc/ssh/ssh_host_ed25519_key etc/ssh/ssh_host_ed25519_key.pub \
       etc/ssh/ssh_host_rsa_key etc/ssh/ssh_host_rsa_key.pub \
       etc/netplan/01-netcfg.yaml etc/sysctl.d/99-cyclone.conf \
       home/ros2/.ssh/authorized_keys
   sudo chown ros2: /tmp/main-maps-and-secrets.tar.gz /tmp/main-host-files.tar.gz
   chmod 600 /tmp/main-maps-and-secrets.tar.gz /tmp/main-host-files.tar.gz
   sha256sum /tmp/main-maps-and-secrets.tar.gz /tmp/main-host-files.tar.gz
   ```

4. На katana заберите архивы и сверьте суммы.

   ```bash
   mkdir -p -m 700 ~/backups/main-reinstall && cd ~/backups/main-reinstall
   scp -P 2220 'ros2@192.168.2.121:/tmp/main-*.tar.gz' .
   sha256sum main-maps-and-secrets.tar.gz main-host-files.tar.gz
   ```

   Ожидайте: суммы совпадают с выводом шага 3.

5. На Main Pi выполните `sudo shutdown -h now`. Когда зелёный индикатор платы погаснет, выключите питание робота.
6. Достаньте старую карту. Подпишите её: «Main, Ubuntu 25.04, дата». Ничего на неё не пишите.

---

## 3. Запись новой карты

1. Откройте Raspberry Pi Imager. Выберите:
   - устройство: Raspberry Pi 5;
   - систему: Ubuntu Server 24.04 LTS (64-bit), выпуск не старее 24.04.2 (§0.2);
   - накопитель: новая карта.
2. В настройках системы задайте значения из таблицы.

   | Настройка | Значение | Зачем |
   |---|---|---|
   | имя компьютера | `RPNAV` | так плата называется сейчас |
   | пользователь | `ros2`, пароль прежний | юнит `robbox-main.service` и пути в репозитории называют `/home/ros2`; деплой входит по паролю |
   | Wi-Fi | сеть `ROS2`, её пароль, страна `RU` | запасной канал; страна задаёт разрешённые частоты |
   | часовой пояс | `Europe/Moscow` | как на трёх платах |
   | ssh | включить, вход по паролю | так входит деплой |

3. Запишите карту. Дождитесь, пока программа проверит запись.

---

## 4. Первый запуск и файлы хоста

1. Вставьте новую карту в Main Pi. Подключите кабель Ethernet. Включите питание робота.
   Первый запуск длится несколько минут: система настраивает себя.
2. С katana войдите на плату.

   ```bash
   ssh -p 2220 -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null ros2@192.168.2.121 hostname
   ```

   Ожидайте: `RPNAV`.
   У новой системы новые ключи ssh, поэтому обычный вход сейчас даёт предупреждение о подмене.
   Два параметра отключают проверку ключа для одного входа и ничего не записывают в `known_hosts`.
   Запись о плате из `known_hosts` не удаляйте: шаг 4 вернёт плате прежние ключи.

   Если плата не отвечает 10 минут, причин две:

   - роутер робота выдал ей другой адрес. Откройте страницу роутера робота
     (`docs/runbooks/katana-address-move.md`, §9.1) и найдите плату в списке клиентов;
   - система не загрузилась на этой ревизии платы (§0.2). Признак: в списке клиентов роутера платы нет.
     Подключите к плате монитор: он показывает, на чём остановилась загрузка. Запишите это в #5369
     и выполните §10.
3. С katana отправьте архив с файлами хоста.

   ```bash
   scp -P 2220 -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null \
       ~/backups/main-reinstall/main-host-files.tar.gz ros2@192.168.2.121:/tmp/
   ```

4. На плате распакуйте архив и примените файлы.

   ```bash
   sudo tar -xzpf /tmp/main-host-files.tar.gz -C /
   sudo chown -R ros2:ros2 /home/ros2/.ssh
   chmod 700 /home/ros2/.ssh
   sudo chmod 600 /etc/netplan/01-netcfg.yaml
   sudo netplan apply
   sudo sysctl --system > /dev/null
   sudo systemctl restart ssh
   rm /tmp/main-host-files.tar.gz
   ```

   Если вход оборвался на `netplan apply`, войдите снова командой из шага 2 и выполните оставшиеся строки.

5. На плате проверьте сеть и буфер приёма.

   ```bash
   ip route show default
   sysctl net.core.rmem_max
   ```

   Ожидайте: две строки `default`, одна с `dev eth0 … metric 100`, вторая с `dev wlan0 … metric 600`.
   Ожидайте: `net.core.rmem_max = 2147483647`.
   С этим значением узлы ROS на Main Pi получают буфер приёма 16 МБ, как на старой системе (#5417).

6. С katana войдите обычной командой.

   ```bash
   ssh -p 2220 ros2@192.168.2.121 hostname
   ```

   Ожидайте: `RPNAV`, предупреждения о ключе нет.

7. На плате создайте файл подкачки. На старой системе он был: 4 ГБ, занято 0 (замер 10.12.2026).

   ```bash
   sudo fallocate -l 4G /swapfile
   sudo chmod 600 /swapfile
   sudo mkswap /swapfile
   echo '/swapfile none swap sw 0 0' | sudo tee -a /etc/fstab
   sudo swapon -a
   swapon --show
   ```

   Ожидайте: строка `/swapfile file 4G`.

---

## 5. Установка узла

1. На плате, в сеансе ssh с терминалом, выполните установку. Команда `sudo` спросит пароль.

   ```bash
   curl -fsSL https://raw.githubusercontent.com/krikz/rob_box_project/develop/scripts/setup/setup_node.sh -o /tmp/setup_node.sh
   bash /tmp/setup_node.sh main
   ```

   Не запускайте скрипт через `curl … | bash`: без терминала он не может спросить пароль Wi-Fi.

   Ожидайте в выводе:

   - `/etc/netplan/01-netcfg.yaml уже содержит eth0 metric 100 — пропускаю`.
     Если файла из §4 нет, скрипт спрашивает `Пароль Wi-Fi сети "ROS2"` и пишет файл сам;
   - `insecure-registries: 192.168.2.122:5000`;
   - `chrony настроен (role=main)`;
   - `chuangong установлен (таймер: включён, режим observe)`;
   - `контроллер memory включён — docker считает память контейнеров`.
     Строка `cgroup_enable=memory записан` тоже верна: параметр подействует после перезагрузки в §7;
   - `SETUP COMPLETED!`.

2. Выйдите с платы и войдите снова. Так пользователь `ros2` получает группу `docker`.
3. Проверьте.

   ```bash
   docker ps
   systemctl is-enabled robbox-main.service
   chronyc tracking | grep 'Leap status'
   ```

   Ожидайте: `docker ps` печатает заголовок без ошибки доступа; `enabled`; `Leap status : Normal`.

---

## 6. Зеркало реестра и прокси apt

Скрипт перезапускает docker. Контейнеров на плате ещё нет.

```bash
bash ~/rob_box_project/docker/build/scripts/configure_raspberry_pi.sh
docker info | grep -A1 'Registry Mirrors'
sudo apt-get update
```

Ожидайте:

- строки `✅ Docker Registry is accessible` и `✅ APT Cache is accessible`;
- `http://192.168.2.122:5000/` под `Registry Mirrors`;
- `apt-get update` без ошибок соединения с прокси.

---

## 7. CAN

1. На плате запустите установщик.

   ```bash
   sudo bash ~/rob_box_project/host/main/install_host_scripts.sh
   ```

   Ожидайте:

   ```
   ensure_can_overlays: в /boot/firmware/config.txt дописано строк: 3 (копия прежнего файла — /boot/firmware/config.txt.bak-robbox-can)
   …
   ⚠️  Установка не закончена: ПЕРЕЗАГРУЗИТЕ ПЛАТУ (sudo reboot)
   ```

   Строка `config.txt не изменён (код 2)` означает, что в файле уже есть оверлей `mcp2515` с другими
   параметрами. Скрипт называет эту строку. Исправьте файл и запустите установщик снова.

2. Выполните `sudo reboot`. Войдите на плату снова.
3. Проверьте CAN.

   ```bash
   ip -br link show type can
   systemctl is-active can-setup.service
   sudo dmesg | grep mcp251x
   ip -details link show can0 | grep bitrate
   cat /sys/class/net/can0/statistics/rx_packets; sleep 3; cat /sys/class/net/can0/statistics/rx_packets
   ```

   Ожидайте:

   - `can0` и `can1` в состоянии `UP`;
   - `active`;
   - две строки `MCP2515 successfully initialized`: `spi0.0 can0` и `spi0.1 can1`;
   - `bitrate 500000`;
   - второе число больше первого. На старой системе `can0` принимал около 800 кадров в секунду, `can1` — 0
     (замер 10.12.2026, регуляторы под питанием).

   **Если `can0` или `can1` нет, остановитесь.** Запишите вывод `sudo dmesg | grep -iE 'mcp251|spi'` в #5369
   и выполните §10. Причину на этой карте ищите после отката: без CAN робот не ездит.

4. Проверьте учёт памяти.

   ```bash
   grep -cw memory /sys/fs/cgroup/cgroup.controllers
   ```

   Ожидайте: `1`.

---

## 8. Карты, секреты и деплой

1. С katana отправьте архив.

   ```bash
   scp -P 2220 ~/backups/main-reinstall/main-maps-and-secrets.tar.gz ros2@192.168.2.121:/tmp/
   ```

2. На плате распакуйте его в чекаут.

   ```bash
   cd ~/rob_box_project
   sudo tar -xzpf /tmp/main-maps-and-secrets.tar.gz
   ls -la docker/main/maps docker/main/.env.secrets
   rm /tmp/main-maps-and-secrets.tar.gz
   ```

   Ожидайте: в `docker/main/maps` лежат `rtabmap.db`, `.last_pose.json` и `.active_db`.
   Карту переносите файлами как есть. Не запускайте `rtabmap-recovery`: он переносит карту в систему
   координат одометрии (#5397).

3. Запустите workflow `L: Deploy and Verify`: `environment=staging`, `registry_source=local`.
   Первый деплой скачивает все образы Main Pi: 9,9 ГБ на диске платы (замер 10.12.2026). Он идёт дольше обычного.

   Ожидайте: деплой завершился успешно. В шаге `[All Pi] Board role check (#4375)` есть строка
   `✅ Main Pi: плата называет роль main`.

   Если деплой остановился по времени на скачивании образов, запустите его снова.
   Скачанные слои остаются на плате.

---

## 9. Проверка

| № | Команда или действие | Ожидайте |
|---|---|---|
| 1 | `docker ps --format '{{.Names}} {{.Status}}'` | 15 контейнеров; слов `unhealthy` и `Restarting` нет |
| 2 | `cd ~/rob_box_project/docker/main && bash ../../scripts/deploy/deployed_env.sh show` | `окружение: запись деплоя .deployed.env (…) — все образы на плате` |
| 3 | проверка CAN из §7, шаг 3 | тот же результат; контейнер `ros2-control` в состоянии `healthy` |
| 4 | `docker logs rtabmap 2>&1 \| grep -m1 'Starting in'` и `docker logs --tail 1 rtabmap` | `Starting in localization mode`; `WM=N` с числом `N` из §2 |
| 5 | `python3 ~/rob_box_project/docker/common/scripts/usb_serial_port.py list` | есть строки `1a86:55d4` (адаптер лидара) и `1a86:55d3` (приёмник пульта); номера `ttyACM` у них могут быть любыми — контейнеры ищут порт по USB-номеру (#5677) |
| 6 | на Main Pi `chronyc tracking`; на Vision Pi и Sound Pi `chronyc sources` | `Leap status : Normal`; у двух плат строка со знаком `^*` называет Main Pi |
| 7 | `docker stats --no-stream --format '{{.Name}} {{.MemUsage}}'` | память контейнеров не равна нулю (#5352) |
| 8 | workflow `F: Update Robot`, `action=status` | плата `main` в состоянии `available`, релиз совпадает с указателем канала |
| 9 | на katana: Prometheus, цель cAdvisor Main Pi; Loki, запрос `{host="main-pi"}` | цель `up`; есть строки за последние 5 минут |
| 10 | `sudo reboot`, затем через 5 минут `docker ps` и `systemctl is-active robbox-main.service` | стек поднялся сам: 15 контейнеров, `active` |
| 11 | Шифу снимает робота с подставки и проезжает с пульта 1 м | робот едет |

Для сведения, без условия: `cat /sys/class/thermal/thermal_zone0/temp`. На старой системе плата в покое
держала 69–72 °C (#5301). Запишите новое значение.

`PASS`: строки 1–11 дали ожидаемый результат. Приложите вывод к #5369.

Сколько длится холодный старт на новой системе (строка 10), замера нет. Если за 5 минут стек не поднялся,
запишите `systemctl status robbox-main.service` и `journalctl -b -u robbox-main.service` в #5369.

---

## 10. Откат

1. На плате выполните `sudo shutdown -h now`. Выключите питание робота.
2. Поставьте старую карту. Включите питание.
3. Проверьте: `docker ps` показывает 15 контейнеров; `F: Update Robot`, `action=status` — три платы отчитались.

Ключи ssh и адреса у двух карт одинаковые: на katana, на раннерах и на роутере менять нечего.

Старая карта хранит чекаут, образы и карту rtabmap на день, когда её достали. Если после этого дня
был деплой, запустите `L: Deploy and Verify` ещё раз. Если карта rtabmap на новой системе менялась,
сначала снимите её с новой карты (§2, шаг 3) и распакуйте на старой (§8, шаг 2).

Новую карту не стирайте. Запишите в #5369 раздел и шаг, на котором порядок остановился.

---

## 11. После переустановки

1. Храните старую карту, пока Шифу не разрешит её стереть.
2. Запишите результат §9 в #5369. В первой строке этого документа замените состояние на дату и `PASS`.
3. Решение по #5417 убирает перенос `99-cyclone.conf` из §2 и §4. До решения шаг остаётся.
