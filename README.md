# 5g_player

**Имитационная модель стека 5G NR / NTN на базе OpenAirInterface5G**

[![License](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)

Дискретно-событийная модель сети 5G NR с неназемным сегментом (NTN): протокольный
стек PHY/MAC/RLC из OpenAirInterface5G, орбитальная геометрия спутника, модель
канала с задержкой распространения и адаптация таймеров RLC AM под текущий RTT.
Запускается одним процессом или двумя — gNB и UE, связанными по ZMQ.

## Возможности

- **Стек 5G NR** — PHY, MAC, RLC (AM/UM/TM), RRC, nFAPI из OpenAirInterface5G,
  дополненные детерминированным планировщиком симуляции.
- **NTN-канал** — положение спутника по орбитальным элементам → ECEF → наклонная
  дальность, угол места, RTT; link budget (EIRP, G/T, FSPL, атмосферные потери)
  → SINR → BLER для выбранного MCS.
- **Адаптивная MCS** по целевой полосе BLER; режим `disable_harq` — без HARQ-фидбека,
  надёжность доставки переходит к RLC AM.
- **Адаптация таймеров RLC AM** — `t-PollRetransmit`, `t-StatusProhibit`,
  `t-Reassembly` по эфемеридному RTT, с проверкой инварианта `t-PR ≥ RTT + t-SP`
  и квантованием к сетке TS 38.331.
- **Метрики** — per-UE BLER/SINR/задержки, `N_HARQ,req(ε)`, таблица
  `[AM timer adaptation]`, `[RLC t-Reassembly holes]`, события RLF.
- **Воспроизводимость** — детерминированные прогоны (`seed`, фиксированный порядок
  обработки), пригодные для A/B-сравнения по счётчикам.
- **Транспорт** — `local` (один процесс) или `zmq` (split gNB ↔ UE с автосравнением
  local против union(gnb, ue)).
- **GUI** (опционально) — просмотр ресурсной сетки, водопада и созвездий в
  интерактивных примерах.

## Сборка

Требования: CMake ≥ 3.22, компилятор с C++17, `asn1c`; для GUI — GLFW3 и OpenGL.
cJSON, ImGui и H3 подтягиваются CMake автоматически.

```bash
cmake -S . -B build
cmake --build build -j"$(nproc)"
```

Опции: `-DENABLE_GUI=OFF` — без GUI (не требуются GLFW/OpenGL),
`-DSANITIZE_ADDRESS=ON` — сборка с AddressSanitizer,
`-DINSTALL_ASN1C=ON` — собрать и установить asn1c из репозитория.

Основные цели: `run_sim`, `test_bler`, `test_sdm`, `test_ul_inflight`,
`test_rlc_am`; интерактивные примеры: `test_mac`, `test_phy`, `test_rlc`,
`web_run`, `test_mac2mac_zmq`.

## Быстрый старт

```bash
./build/examples/run_sim configs/leo600_1ue_1gnb_pass_timers_q3gpp.json 60 300
```

Аргументы: `<config.json> [sim_seconds=150] [wall_timeout_sec=900]`.
`sim_seconds` — модельное время, не настенное; скорость прогона максимальная.

Сценарий по умолчанию — LEO 600 км, один gNB и одно UE, пролёт с ростом угла
места и адаптацией таймеров по эфемеридам. В конце печатаются итоговые счётчики,
раз в секунду модельного времени — таблицы `[UE radio quality + RLC delay]`
и `[AM timer adaptation]`.

## Двухпроцессный режим gNB ↔ UE через ZMQ

```bash
LOCAL_LOG=build/zmq_split/local_60s.log \
  tools/run_split.sh configs/leo600_1ue_1gnb_pass_timers_q3gpp.json 60 300
```

`run_split.sh` поднимает два процесса `run_sim --role gnb|ue`, складывает логи в
`build/zmq_split/`, а при заданном `LOCAL_LOG` сначала выполняет обычный
local-прогон и в конце сравнивает его с union(gnb, ue) через `tools/ab_compare.py`.

## Воспроизведение: адаптивные таймеры RLC AM в LEO NTN

Сценарии адаптивных таймеров RLC AM лежат в трёх каталогах по режимам нагрузки:
`configs/rlc_scenarios_ntn` (CBR), `configs/rlc_scenarios_ntn_poisson`
(пуассоновский), `configs/rlc_scenarios_ntn_ulff` (насыщенный восходящий канал).
Расчётные варианты — файлы `*_q3gpp.json` (таймеры на сетке TS 38.331);
`MANIFEST.json` в каждом каталоге связывает номер сценария, файл и значения таймеров.

1. Собрать: `cmake -S . -B build -DENABLE_GUI=OFF && cmake --build build -j"$(nproc)"`.
2. Прогнать все сценарии одного режима:
   ```bash
   for f in configs/rlc_scenarios_ntn/*_q3gpp.json; do
     ./build/examples/run_sim "$f" > "logs/$(basename "$f" .json).log"
   done
   ```
3. Взять из логов итоговые таблицы `[RLC counters]` (повторы, STATUS PDU,
   ложные срабатывания t-PollRetransmit), `[UE radio quality + RLC delay]`
   (M(D), D95 по углу места) и `[AM timer adaptation]` (RTT, целевые
   и применённые значения таймеров).

Начальные числа генераторов (`seed`) заданы в конфигах, поэтому повторный прогон
даёт тот же лог.

## Конфигурация

JSON-конфиг описывает массивы `gNBs` и `UEs`. У gNB — орбитальные элементы
(`altitude_km`, `inclination_deg`, `raan_deg`, …) и `mac_config`/`rlc_config`;
у UE — координаты, `mac_config`, `rlc_config` и `channel_model` (SINR, MCS, `seed`).
Ключи адаптации: `adaptive_mcs_dl/ul`, `disable_harq`, `rlf_watchdog_slots`,
`traffic_mode`, `max_retx_threshold`, `rtt_source`. Готовые сценарии — в `configs/`.

## Инструменты анализа

| скрипт | назначение |
|---|---|
| `tools/analyze_harq_bler_runs.py` | NTN HARQ и BLER по логам `run_sim` |
| `tools/analyze_rlc_runs.py` | сравнение сценариев RLC AM по `[RLC counters]` |
| `tools/check_rlc_timer_ranges.py` | проверка диапазонов адаптивных таймеров без прогонов |
| `tools/compare_sim_logs.py` | доказательство неизменности прогона по счётчикам |
| `tools/extract_pass_timers.py` | `RTT(ε)` и таймеры из лога → CSV и рисунки |
| `tools/ab_compare.py` | A/B: local-прогон против split (gnb + ue) |

## Структура репозитория

```
src/       модель канала, орбитальная геометрия, симуляционный контроллер, GUI
stack/     PHY/MAC/RLC/RRC из OpenAirInterface5G с NTN-доработками
nfapi/     open-nFAPI и интеграция с симулятором
configs/   сценарии прогонов (JSON)
tests/     модульные тесты стенда
examples/  run_sim и примеры использования стека
```

## Лицензия и происхождение кода

Проект распространяется по **Apache License 2.0** — полный текст в
[`LICENSE`](LICENSE).

Часть файлов — производные от **OpenAirInterface5G (OAI)**
(<https://gitlab.eurecom.fr/oai/openairinterface5g>), © OpenAirInterface Software
Alliance. На них действует их собственная лицензия **OAI Public License 1.1**
([`LICENSES/OAI-Public-License-1.1.txt`](LICENSES/OAI-Public-License-1.1.txt)):
исходные заголовки сохранены, изменения перечислены в
[`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md), уведомления об авторских
правах — в [`NOTICE`](NOTICE). Снимок кода OAI сделан в 2025 году, до перехода
OAI на лицензию CSSL 1.0.

Сторонние компоненты: `nfapi/open-nFAPI` — Apache-2.0, `third-party/simde` — MIT,
`third-party/zmq` — LGPL-3.0-or-later с исключением для линковки. Полные тексты
лицензий — в [`LICENSES/`](LICENSES/).

## Цитирование

В публикациях, использующих OpenAirInterface, принято ссылаться на:

- F. Kaltenberger et al. OpenAirInterface: Democratizing innovation in the 5G Era.
  Computer Networks, 176 (2020) 107284.
  [doi:10.1016/j.comnet.2020.107284](https://doi.org/10.1016/j.comnet.2020.107284)
- N. Nikaein et al. OpenAirInterface: A Flexible Platform for 5G Research.
  ACM SIGCOMM Computer Communication Review, 44(5) (2014) 33–38.
  [doi:10.1145/2677046.2677053](https://doi.org/10.1145/2677046.2677053)
