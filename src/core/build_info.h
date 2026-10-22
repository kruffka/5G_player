#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* Идентификатор сборки/прогона для воспроизводимости.
 *
 * Печатает в лог (LOG_I):
 *   [BUILD] binary_sha256=<hex> config_sha256=<hex> built=<дата/время компиляции>
 *           git=<ревизия на момент cmake-конфигурации>[+dirty] cfg=<путь> sim_s=<...>
 *   [BUILD] env: SIM_UE_THREADS=... SIM_STATS_THREAD=... SIM_TPOOL_SPIN=...
 *           SIM_MALLOC_TRIM_SEC=... SIM_MALLOC_STATS=... RLC_TX_DUMP=...
 *
 * Зачем: в работах/работе прогон нужно однозначно связать с кодом и
 * конфигом. Хэш собственного бинарника и конфига — точный идентификатор
 * (git-ревизия лишь вспомогательная: она снимается на этапе конфигурации CMake
 * и не отражает незакоммиченные правки, а хэш отражает всё).
 *
 * cfg_path может быть NULL (тогда хэш конфига не считается).
 * sim_seconds — запрошенное модельное время прогона (0, если неизвестно).
 */
void sim_print_build_info(const char *cfg_path, double sim_seconds);

#ifdef __cplusplus
}
#endif
