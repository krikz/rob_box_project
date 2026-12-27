# Vision Pi — хостовые файлы

| Файл | Кто ставит | Зачем |
|---|---|---|
| `masked-units.txt` | выкатка: `scripts/deploy/sync_host_files.sh`, шаг 13 | Службы, которые плате не нужны и тормозят холодный старт (#4533) |

Остальное, что стоит на плате вне Docker, лежит не здесь:

- **Юнит `robbox-vision.service` и таймер здоровья** — `scripts/setup/setup_vision_pi.sh`; ставит
  `scripts/setup/reinstall_vision_pi_systemd.sh`, его зовёт и выкатка.
- **Подкачка** — zram на четверть памяти, 2 ГБ: `setup_zram_swap` в `scripts/setup/setup_node.sh`. На Sound Pi та же;
  на Main Pi вместо неё файл `/swapfile` на 4 ГБ (`docs/runbooks/main-pi-reinstall.md`).
