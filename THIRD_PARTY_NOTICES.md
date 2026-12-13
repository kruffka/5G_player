# Сторонние компоненты, лицензии и изменения

Репозиторий 5g_player использует код сторонних проектов. Ниже — перечень
компонентов, их лицензии и порядок атрибуции. Полные тексты лицензий лежат в
[`LICENSES/`](LICENSES/), уведомления об авторских правах — в [`NOTICE`](NOTICE).

## Сводка

| Компонент | Путь в репозитории | Лицензия | Правообладатель |
|---|---|---|---|
| OpenAirInterface5G (OAI) | `stack/`, `src/core/`, `nfapi/oai_integration/`, `nfapi/tests/` | OAI Public License 1.1 | OpenAirInterface Software Alliance |
| open-nFAPI | `nfapi/open-nFAPI/` | Apache License 2.0 | Cisco Systems, Inc. (2017), участники OAI |
| SIMDe | `third-party/simde/` | MIT, часть файлов CC0-1.0 | Evan Nemerson и участники (2017–2020) |
| Intel CRC/LDPC | `stack/phy_nr/PHY/CODING/` | BSD-3-Clause | Intel Corporation (2009–2018) |
| libzmq, заголовочные файлы | `third-party/zmq/` | LGPL-3.0-or-later + libzmq linking exception | участники libzmq (2007–2016) |
| Текстуры Земли | `assets/earth*.jpg` | открытые изображения, public domain (NASA и аналогичные источники) | источники не сохранены |

## OpenAirInterface5G

OAI используется как основа протокольного стека: PHY NR (`stack/phy_nr`),
MAC NR (`stack/mac_nr`), RLC NR (`stack/rlc_nr`), RRC (`stack/rrc_nr`),
конфигурация в `src/core/` и nFAPI-интеграция (`nfapi/oai_integration`,
`nfapi/tests`). Заголовки OAI сохранены в тех файлах, где они были в исходном снимке; перечень изменений ниже.

Источник — открытый репозиторий <https://gitlab.eurecom.fr/oai/openairinterface5g>.
Снимок кода взят в 2025 году, до перехода OAI на лицензию CSSL, поэтому
действующей лицензией для этих файлов остаётся OAI Public License 1.1.

### Изменения относительно OAI

| Область | Что изменено |
|---|---|
| `stack/mac_nr` | адаптивная MCS с целевой полосой BLER, режим `disable_harq`, RLF по watchdog и по исчерпанию RLC-ретраксов, per-UE статистика (`print_gnb_counters_table`, `stack/mac_nr/nr_mac_api.c`), расчёт `N_HARQ,req(ε)` |
| `stack/rlc_nr` | адаптация таймеров AM (`t-PollRetransmit`, `t-StatusProhibit`, `t-Reassembly`) по RTT, ключи `rlc_config` |
| `stack/phy_nr` | интеграция с детерминированным планировщиком симуляции, NTN-геометрия луча, отладочные счётчики |
| `stack/rrc_nr` | проверка NTN-доступа по SIB1 (`verify_NTN_access`) |
| `src/core/` | расширенная конфигурация модели, в т.ч. генератор трафика (`traffic_mode`) |
| `nfapi/` | интеграция nFAPI с симулятором |

Полный состав изменений — в истории git:

```bash
git log --stat -- stack/ src/core/ nfapi/
```

### Что требует OAI Public License 1.1 при распространении (раздел 5)

| Пункт | Требование | Где выполнено |
|---|---|---|
| 5.1 | передать получателю копию лицензии | [`LICENSES/OAI-Public-License-1.1.txt`](LICENSES/OAI-Public-License-1.1.txt) |
| 5.2 | отметить изменённые файлы | перечень изменений выше и история git |
| 5.3 | сохранить уведомления об авторских правах | заголовки OAI в файлах не изменялись |
| 5.4 | включить содержимое NOTICE | [`NOTICE`](NOTICE) |

## open-nFAPI

`nfapi/open-nFAPI/` — реализация nFAPI от Cisco Systems, Inc., распространяется
по Apache License 2.0. Полный текст — [`LICENSES/Apache-2.0.txt`](LICENSES/Apache-2.0.txt)
и `nfapi/open-nFAPI/LICENSE.md`. Файлы используются как есть либо адаптированы
под симулятор; исходные заголовки сохранены.

## SIMDe

`third-party/simde/` — библиотека переносимых SIMD-интринсиков. Большинство файлов
распространяются по MIT License (текст в [`LICENSES/MIT.txt`](LICENSES/MIT.txt)
и в заголовке каждого файла, SPDX-License-Identifier: MIT); часть файлов
посвящена общественному достоянию по CC0-1.0 (см. заголовки файлов).

## Intel CRC/LDPC

`stack/phy_nr/PHY/CODING/crc.h`, `crcext.h`, `types.h` и код LDPC в
`nrLDPC_coding_t2/` — BSD 3-Clause License, Copyright (c) 2009–2018 Intel
Corporation. Полный текст — [`LICENSES/BSD-3-Clause.txt`](LICENSES/BSD-3-Clause.txt);
исходные заголовки файлов сохранены.

## libzmq

`third-party/zmq/zmq.h` и `third-party/zmq/zmq_utils.h` — заголовочные файлы
libzmq, LGPL-3.0-or-later с исключением, разрешающим линковку с модулями под
любыми лицензиями. Тексты лицензий — [`LICENSES/LGPL-3.0.txt`](LICENSES/LGPL-3.0.txt)
и [`LICENSES/GPL-3.0.txt`](LICENSES/GPL-3.0.txt) (LGPL ссылается на условия GPL v3);
условия исключения — в шапке `third-party/zmq/zmq.h`.

## Текстуры Земли

`assets/earth.jpg`, `assets/earth_day.jpg` и `assets/earth_night.jpg` — открытые
изображения Земли из интернета (NASA Blue Marble и аналогичные public-domain
материалы). Исходные URL не сохранились; файлы используются как текстуры карты
в GUI.
