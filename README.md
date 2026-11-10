# 5g_player

5G NR Player — имитационная модель стека 5G NR / NTN. Уровни PHY, MAC и RLC
взяты из OpenAirInterface5G и дополнены моделью канала, орбитальной геометрией
и ZMQ-транспортом для двухпроцессного запуска gNB ↔ UE.

## Лицензия и происхождение кода

Проект использует и развивает код **OpenAirInterface5G (OAI)**
(<https://gitlab.eurecom.fr/oai/openairinterface5g>), © OpenAirInterface Software
Alliance, по лицензии **OAI Public License 1.1**
(<https://www.openairinterface.org/?page_id=698>).

- Производные от OAI файлы (`stack/`, `src/core/`, `nfapi/oai_integration`,
  `nfapi/tests`) сохраняют исходные заголовки; изменения перечислены в
  [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md).
- Сторонние компоненты: `nfapi/open-nFAPI` — Apache-2.0, `third-party/simde` —
  MIT, `third-party/zmq` — LGPL-3.0-or-later с исключением для линковки.
- Полные тексты лицензий — в [`LICENSES/`](LICENSES/), уведомления об авторских
  правах — в [`NOTICE`](NOTICE).
- Собственный код проекта — © 2025–2026 авторы 5g_player, все права сохранены.

В публикациях OAI принято цитировать: F. Kaltenberger et al., Computer Networks
176 (2020) 107284, [doi:10.1016/j.comnet.2020.107284](https://doi.org/10.1016/j.comnet.2020.107284);
N. Nikaein et al., ACM SIGCOMM CCR 44(5) (2014) 33–38,
[doi:10.1145/2677046.2677053](https://doi.org/10.1145/2677046.2677053).

## Сборка

```bash
cd 5g_player
cmake -S . -B build
cmake --build build -j"$(nproc)"
```

Основные цели: `run_sim`, `test_bler`, `test_sdm` (см. `CMakeLists.txt`).

## Запуск

```bash
./build/run_sim configs/leo600_1ue_1gnb_pass_timers_q3gpp.json
```

Двухпроцессный split gNB ↔ UE по ZMQ:

```bash
LOCAL_LOG=build/zmq_split/local_10s.log \
  tools/run_split.sh configs/leo600_1ue_1gnb_pass_timers_q3gpp.json 10 300
```

## Структура

- `src/` — модель канала, симуляционный контроллер, конфигурация, GUI;
- `stack/` — MAC/RLC/PHY из OpenAirInterface5G с доработками;
- `nfapi/` — open-nFAPI;
- `configs/` — конфигурации прогонов;
- `tools/` — вспомогательные скрипты сборки и анализа;
- `tests/`, `examples/` — тесты и примеры.
