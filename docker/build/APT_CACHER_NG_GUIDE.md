# APT Cacher NG на сборочной машине

Кеш пакетов apt для сборок образов на раннерах katana и для плат робота.

Обновлено 21.12.2026 при уборке после перевода на Lyrical (#6302, опись — §14, §16). Прежняя версия описывала
образ `mbentley/apt-cacher-ng` и свой `config/acng.conf` с картой Ubuntu 22.04 и ROS 2 Humble — ни того, ни другого
давно нет.

## Что работает

| | |
|---|---|
| Служба | `apt-cacher-ng` в `docker/build/docker-compose.yaml`, контейнер `build-apt-cache` |
| Образ | `sameersbn/apt-cacher-ng:3.7.4-20220421`; `init: true` обязателен — без него контейнер падает |
| Сеть | `network_mode: host`, порт 3142 |
| Адрес | `http://192.168.2.122:3142` (katana в сети 192.168.2.0/24 с 10.12.2026) |
| Конфиг | конфиг образа по умолчанию и рядом с ним `config/zz_robbox.conf` (образ читает все `*.conf` из `/etc/apt-cacher-ng`) |
| Кеш | `docker/build/data/apt-cache` → `/var/cache/apt-cacher-ng` |
| Проверка здоровья | `wget http://127.0.0.1:3142/acng-report.html` раз в 30 с (#5382; прежняя искала pid-файл, которого образ не создаёт) |

`zz_robbox.conf` добавляет две строки: `DlMaxRetries: 10` и `NetworkTimeout: 60`. Зеркало `ports.ubuntu.com` рвёт
соединения под нагрузкой CI, двух повторов по умолчанию мало: 28.09.2026 сборка nav2 (прогон 36436904480) получила
333 ответа 503 «Connection closed, check DlMaxRetries» за минуту. Своего `acng.conf` нет: прежний не был подключён,
а его `Remap-uburep` уводил на archive.ubuntu.com, тогда как arm64 живёт на ports.

## Кто ходит через кеш

- **Сборки образов на раннерах katana:** build-arg `APT_PROXY=http://host.docker.internal:3142`
  (`.github/workflows/L-Build Single Service.yml`, `.github/actions/l-build-service`). Dockerfile баз
  (`docker/base/Dockerfile.*`) проверяет, что адрес отвечает, пишет его в `/etc/apt/apt.conf.d/02proxy` и убирает
  после установки пакетов. Там же `Acquire::http::Pipeline-Depth "0"`: под qemu с конвейером apt зависал намертво
  (21.09.2026, 68 минут без CPU).
- **Платы робота:** `Acquire::http::Proxy "http://192.168.2.122:3142";` в `/etc/apt/apt.conf.d/` (ставит
  `docker/build/scripts/configure_raspberry_pi.sh`; сверено на Main 21.12.2026).
- **Руками на katana:** `APT_PROXY=http://192.168.2.122:3142`.

## Проверки

```bash
docker ps --filter name=build-apt-cache                      # Up … (healthy)
curl -s http://192.168.2.122:3142/acng-report.html | head    # отчёт кеша отвечает
docker logs --tail 50 build-apt-cache
sudo du -sh ~/rob_box_project/docker/build/data/apt-cache    # объём кеша
bash ~/rob_box_project/docker/build/scripts/test_apt_cache_simple.sh   # проба: сборка образа Ubuntu 26.04 через кеш
```

Проба собирает `docker/build/test/Dockerfile` (git и curl) с `APT_PROXY`, в реестр ничего не кладёт. Другой адрес
кеша — переменная `APT_PROXY_URL`.

## Частые случаи

- **503 «Connection closed, check DlMaxRetries»** — upstream рвёт соединения; повторов уже 10. Если массово —
  смотреть канал наружу: `~/net_probe` на katana пишет время TLS и TCP раз в минуту.
- **Контейнер падает сразу после старта** — проверить `init: true` в compose.
- **Правка `zz_robbox.conf`** — конфиг читается при старте: `cd ~/rob_box_project/docker/build &&
  docker compose up -d --force-recreate apt-cacher-ng`.
- **Нет прав на кеш** — каталог принадлежит пользователю контейнера: `sudo chown -R 1000:1000 ./data/apt-cache`
  (см. `README.md`, раздел про APT cache).
