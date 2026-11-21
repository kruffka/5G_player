# MANIFEST кампании «LUT / GHQ / бейзлайны» (Э1–Э3)

Сгенерировано `tools/gen_lut_campaign.py`. Рабочий документ, не часть рукописи; числа кампании — в `docs/RESULTS_SCHED_CAMPAIGN.md`.

## Условия прогона

| Параметр | Значение |
|---|---|
| бинарник | `build/examples/run_sim`, sha256 `01405e7d0da46278ca20843693299d784aba56d8fbe6f96d3c54ed57825de5e8` |
| сборка бинарника | 2026-11-13T20:04:43 |
| git rev | `406c48de67154dd04586bb6152b92c232fa20880` (грязных записей: 68) |
| длительность | 240 с сим. времени на прогон |
| wall timeout | 1800 с |
| параллелизм | `JOBS=3`, `SIM_STATS_THREAD=0`, `SIM_UE_THREADS=1` |
| обоснование потоков | на финальной сборке 1 UE-поток быстрее в 2,4 раза (12,06 с против 29,25 с на 20 с сим. времени) при том же детерминизме: парные прогоны совпали побитово после маскирования полей стоимости и на 1, и на 4 потоках — см. `logs/lut_series/det/` и `det_t1/` |
| раннер | `tools/night_run.sh` → `logs/lut_series/` |

## Файлы: база, изменённые ключи, назначение

Все файлы лежат в `configs/lut_series/`. Отличие от базы пересчитано плоским сравнением всех ключей JSON; ключи вне `ALLOWED_KEYS` запрещены.

### Группа E1

| Файл | База | Изменено относительно базы | Seeds | Назначение |
|---|---|---|---|---|
| `e1_band.json` | `configs/night/chet_band_z0.json` | — (точная копия базы) | 0,1,2,3,4,5,6,7,8,9 | Штатная адаптация (rule=band, z=0). Точная копия базы chet_band_z0: якорь сверки с эталонной таблицей 2 (17,13 % повторов), а не новый режим |
| `e1_last_cqi.json` | `configs/night/chet_band_z0.json` | `pred_const_backoff_db` = 0 (было —); `pred_mode` = "hold" (было "eph_kalman") | 0,1,2,3,4 | Последний CQI: прогноза нет (pred_mode=hold), штатная полоса BLER. Бейзлайн «сколько даёт сам прогноз» |
| `e1_fixed3.json` | `configs/night/chet_band_z0.json` | `pred_const_backoff_db` = 3 (было —) | 0,1,2,3,4 | Прогноз + фиксированный отступ 3 дБ (К3). Бейзлайн «консерватизм вместо усреднения по σ̂» |
| `e1_fixed4.json` | `configs/night/chet_band_z0.json` | `pred_const_backoff_db` = 4 (было —) | 0,1,2,3,4 | Прогноз + фиксированный отступ 4 дБ. Второй уровень фактора «величина отступа» |
| `e1_olla.json` | `configs/night/chet_band_z0.json` | `pred_const_backoff_db` = 0 (было —); `pred_mode` = "hold" (было "eph_kalman"); `pred_olla_down_db` = 0.00526316 (было —); `pred_olla_max_db` = 2 (было —); `pred_olla_rate_max_db_s` = 1 (было —); `pred_olla_up_db` = 0.1 (было —) | 0,1,2,3,4 | Внешняя петля OLLA без прогноза (pred_mode=hold) + настройки pred_olla_* из chet_band_olla_tuned |
| `e1_olla_pred.json` | `configs/night/chet_band_z0.json` | `pred_olla_down_db` = 0.00526316 (было —); `pred_olla_max_db` = 2 (было —); `pred_olla_rate_max_db_s` = 1 (было —); `pred_olla_up_db` = 0.1 (было —) | 0,1,2,3,4 | OLLA поверх прогноза (pred_mode=eph_kalman) + те же pred_olla_*. Сильнейший бейзлайн статьи |
| `e1_ghq.json` | `configs/night/chet_rule_eph_kalman.json` | — (точная копия базы) | 0,1,2,3,4,5,6,7,8,9 | Правило GHQ (rule=risk, p*=0.05, margin z=0). Точная копия базы chet_rule_eph_kalman: и режим Э1, и якорь сверки (3,19 % повторов) |
| `e1_lut.json` | `configs/night/chet_rule_eph_kalman.json` | `pred_mcs_rule` = "lut" (было "risk") | 0,1,2,3,4,5,6,7,8,9 | Бортовое правило LUT по таблице δ_m(σ,p*) при том же p*=0.05 и z=0: относительно GHQ отличается ровно одним ключом — способом решения, а не критерием |
| `e1_olla4.json` | `configs/night/chet_band_z0.json` | `pred_mode` = "hold" (было "eph_kalman"); `pred_olla_down_db` = 0.00526316 (было —); `pred_olla_max_db` = 4 (было —); `pred_olla_rate_max_db_s` = 0 (было —); `pred_olla_up_db` = 0.1 (было —) | 0,1,2,3,4 | OLLA в настройках серии configs/olla_chet (up=0,1, max=4, rate=0, down = up·p*/(1−p*) = 0,005263) без прогноза. Проверка, воспроизводит ли таблица 4 статьи именно эти настройки петли |
| `e1_olla_pred4.json` | `configs/night/chet_band_z0.json` | `pred_olla_down_db` = 0.00526316 (было —); `pred_olla_max_db` = 4 (было —); `pred_olla_rate_max_db_s` = 0 (было —); `pred_olla_up_db` = 0.1 (было —) | 0,1,2,3,4 | То же (up=0,1 / max=4 / rate=0), но поверх прогноза (pred_mode=eph_kalman): прямой аналог «штатная адаптация с петлёй» из таблицы 4 статьи |

### Группа Z

| Файл | База | Изменено относительно базы | Seeds | Назначение |
|---|---|---|---|---|
| `e1_z035.json` | `configs/night/chet_band_z0.json` | `pred_margin_z` = 0.35 (было 0) | 0,1,2,3 | Скалярный запас z·σ̂ при z=0,35 поверх прогноза (band), §4.2 статьи: воспроизводит ли один запас выигрыш интегрального критерия |
| `e1_z05.json` | `configs/night/chet_band_z0.json` | `pred_margin_z` = 0.5 (было 0) | 0,1,2,3 | Скалярный запас z=0,5 |
| `e1_z10.json` | `configs/night/chet_band_z0.json` | `pred_margin_z` = 1 (было 0) | 0,1,2,3 | Скалярный запас z=1,0 |
| `e1_z15.json` | `configs/night/chet_band_z0.json` | `pred_margin_z` = 1.5 (было 0) | 0,1,2,3 | Скалярный запас z=1,5 — верхняя точка серии; ожидание: ≈9–10 % повторов против ≈3 % у GHQ/LUT |

### Группа P10

| Файл | База | Изменено относительно базы | Seeds | Назначение |
|---|---|---|---|---|
| `e1_ghq_p10.json` | `configs/night/chet_rule_eph_kalman.json` | `pred_bler_target` = 0.1 (было 0.05) | 0,1,2,3,4 | Правило GHQ при целевой вероятности 0,10 (середина полосы штатной адаптации) — для утверждения «при выравнивании цели выигрыш 2,6 раза» |
| `e1_lut_p10.json` | `configs/night/chet_rule_eph_kalman.json` | `pred_bler_target` = 0.1 (было 0.05); `pred_mcs_rule` = "lut" (было "risk") | 0,1,2,3,4 | Правило LUT при том же p*=0,10 (вторая таблица δ_m(σ,0.10) уже сгенерирована в rule_lut_data.c) |

### Группа E2

| Файл | База | Изменено относительно базы | Seeds | Назначение |
|---|---|---|---|---|
| `e2_pf_olla_pred.json` | `configs/lut_series/e1_olla_pred.json` | `ue_sched_policy` = "pf" (было —) | 0,1,2 | Планировщик PF (значение «pf» = штатный дефолт, эквивалентен отсутствию ключа) × OLLA поверх прогноза |
| `e2_rr_olla_pred.json` | `configs/lut_series/e1_olla_pred.json` | `ue_sched_policy` = "rr" (было —) | 0,1,2 | Планировщик round-robin × OLLA поверх прогноза |
| `e2_maxci_olla_pred.json` | `configs/lut_series/e1_olla_pred.json` | `ue_sched_policy` = "maxci" (было —) | 0,1,2 | Планировщик max-CQI × OLLA поверх прогноза |
| `e2_pf_lut.json` | `configs/lut_series/e1_lut.json` | `ue_sched_policy` = "pf" (было —) | 0,1,2 | Планировщик PF × правило LUT |
| `e2_rr_lut.json` | `configs/lut_series/e1_lut.json` | `ue_sched_policy` = "rr" (было —) | 0,1,2 | Планировщик round-robin × правило LUT |
| `e2_maxci_lut.json` | `configs/lut_series/e1_lut.json` | `ue_sched_policy` = "maxci" (было —) | 0,1,2 | Планировщик max-CQI × правило LUT |

### Группа E3

| Файл | База | Изменено относительно базы | Seeds | Назначение |
|---|---|---|---|---|
| `e3_lut_10ue.json` | `configs/night/chet_band_10ue.json` | `pred_mcs_rule` = "lut" (было "band") | 0,1 | 10 UE: правило LUT (бортовой бюджет при 10 абонентах) |
| `e3_ghq_10ue.json` | `configs/night/chet_rule_10ue.json` | — (точная копия базы) | 0,1 | 10 UE: правило GHQ. Точная копия chet_rule_10ue: опорная точка стоимости и точности для 10 UE |

## Команда воспроизведения

```bash
# 0) манифест с настоящим sha256 собранного бинарника
python3 tools/gen_lut_campaign.py --check

# 1) детерминизм: два параллельных 240-с прогона e1_lut, маскируя поля стоимости
for r in a b; do SIM_STATS_THREAD=0 SIM_UE_THREADS=1 ./build/examples/run_sim configs/lut_series/e1_lut.json 240 1800 > logs/lut_series/det_t1/det1_$r.log 2>&1 & done; wait

# 2) Э1: 8 режимов × seeds 0..4 (4 UE, 240 с, JOBS=3, 1 поток)
CFG_DIR=configs/lut_series OUT=logs/lut_series JOBS=3 SIM_SECONDS=240 WALL_TIMEOUT=1800 SIM_UE_THREADS=1 \
  CFGS="e1_band e1_ghq e1_lut e1_last_cqi e1_fixed3 e1_fixed4 e1_olla e1_olla_pred" SEEDS="0 1 2 3 4" tools/night_run.sh

# 3) z-серия: 4 уровня запаса × seeds 0..3
CFG_DIR=configs/lut_series OUT=logs/lut_series JOBS=3 SIM_SECONDS=240 WALL_TIMEOUT=1800 SIM_UE_THREADS=1 \
  CFGS="e1_z035 e1_z05 e1_z10 e1_z15" SEEDS="0 1 2 3" tools/night_run.sh

# 4) Э2: 6 конфигов × seeds 0..2
CFG_DIR=configs/lut_series OUT=logs/lut_series JOBS=3 SIM_SECONDS=240 WALL_TIMEOUT=1800 SIM_UE_THREADS=1 \
  CFGS="e2_pf_olla_pred e2_rr_olla_pred e2_maxci_olla_pred e2_pf_lut e2_rr_lut e2_maxci_lut" SEEDS="0 1 2" tools/night_run.sh

# 5) Э3: 10 UE × seeds 0,1 (если прогон > 8 мин — по 1 seed)
CFG_DIR=configs/lut_series OUT=logs/lut_series JOBS=3 SIM_SECONDS=240 WALL_TIMEOUT=3600 SIM_UE_THREADS=1 \
  CFGS="e3_lut_10ue e3_ghq_10ue" SEEDS="0 1" tools/night_run.sh

# 6) сводка
python3 tools/lut_report.py --logdir logs/lut_series \
  --manifest configs/lut_series/MANIFEST.json \
  --csv-prefix data/sched_campaign \
  --md-out data/sched_campaign_tables.md
```

## Что с чем сравнивается

**E1:**

  * `e1_lut` − `e1_ghq` (парная разность по общим seed)
  * `e1_ghq` − `e1_band` (парная разность по общим seed)
  * `e1_ghq` − `e1_last_cqi` (парная разность по общим seed)
  * `e1_ghq` − `e1_fixed3` (парная разность по общим seed)
  * `e1_ghq` − `e1_fixed4` (парная разность по общим seed)
  * `e1_ghq` − `e1_olla` (парная разность по общим seed)
  * `e1_ghq` − `e1_olla_pred` (парная разность по общим seed)
  * `e1_lut` − `e1_olla_pred` (парная разность по общим seed)
  * `e1_olla_pred` − `e1_olla` (парная разность по общим seed)
  * `e1_fixed4` − `e1_fixed3` (парная разность по общим seed)
  * `e1_olla4` − `e1_band` (парная разность по общим seed)
  * `e1_olla_pred4` − `e1_band` (парная разность по общим seed)
  * `e1_olla_pred4` − `e1_olla4` (парная разность по общим seed)
  * `e1_olla_pred4` − `e1_olla_pred` (парная разность по общим seed)
  * `e1_olla4` − `e1_olla` (парная разность по общим seed)

**P10:**

  * `e1_lut_p10` − `e1_ghq_p10` (парная разность по общим seed)
  * `e1_ghq_p10` − `e1_ghq` (парная разность по общим seed)
  * `e1_lut_p10` − `e1_lut` (парная разность по общим seed)

**Z:**

  * `e1_ghq` − `e1_z035` (парная разность по общим seed)
  * `e1_ghq` − `e1_z05` (парная разность по общим seed)
  * `e1_ghq` − `e1_z10` (парная разность по общим seed)
  * `e1_ghq` − `e1_z15` (парная разность по общим seed)
  * `e1_z035` − `e1_band` (парная разность по общим seed)
  * `e1_z05` − `e1_z035` (парная разность по общим seed)
  * `e1_z10` − `e1_z05` (парная разность по общим seed)
  * `e1_z15` − `e1_z10` (парная разность по общим seed)

**E2:**

  * `e2_pf_lut` − `e2_pf_olla_pred` (парная разность по общим seed)
  * `e2_rr_lut` − `e2_rr_olla_pred` (парная разность по общим seed)
  * `e2_maxci_lut` − `e2_maxci_olla_pred` (парная разность по общим seed)
  * `e2_pf_lut` − `e2_rr_lut` (парная разность по общим seed)
  * `e2_pf_lut` − `e2_maxci_lut` (парная разность по общим seed)

**E3:**

  * `e3_lut_10ue` − `e3_ghq_10ue` (парная разность по общим seed)

## Замечания по однофакторности

1. `e1_band`, `e1_ghq`, `e3_ghq_10ue` — точные копии своих баз (0 изменённых ключей). Это не новые режимы, а якоря: первая даёт опубликованные 17,13 % повторов, второй — 3,19 %; приёмка кампании требует их воспроизведения.

2. Пакет `pred_olla_*` (4 ключа) — один фактор «внешняя петля»; значения скопированы из `chet_band_olla_tuned.json`, не подбирались заново.

3. `ue_sched_policy` = "pf" эквивалентен отсутствию ключа (`config.c`: дефолт 0 = pf), но записан явно, чтобы дисциплина планировщика читалась из файла.

4. `pred_const_backoff_db` и `pred_mcs_rule` = "lut" требуют новой сборки (task-1). На старом бинарнике ключи игнорируются и режим молча вырождается в штатный — поэтому `tools/lut_report.py` проверяет по логу, что правило действительно вызывалось (`rule=` счётчик больше нуля), а `e1_fixed3/4` не совпали побитово с `e1_band`.


