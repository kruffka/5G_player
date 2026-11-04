#!/usr/bin/env bash
# Smoke-прогоны Б3/Б4: гейт PRACH по расписанию обхода + задержка обнаружения.
#
# ВАЖНО: кампания hop_camp2 идёт ЗАМОРОЖЕННЫМ бинарником
# logs/hop_camp2/bin/run_sim_<sha>, поэтому пересборка build/ ей не мешает.
# Этот скрипт НЕ трогает logs/hop_camp2/, data/hop_campaign_v2.csv и
# tools/hop_{campaign,report,plot}.py — только читает проверенный базовый
# конфиг logs/hop_smoke/cfg/s0.json.
#
# Детерминизм: SIM_UE_THREADS=1 (как в эталоне logs/hop_smoke/s0.log),
# SIM_STATS_THREAD=0 (финальный снимок счётчиков без rate-«дрожания»).
#
# Запуск: configs/hop_gated/run_smoke.sh [sim_seconds=60]
set -u
cd "$(dirname "$0")/../.." || exit 1
SIM_S="${1:-60}"
BIN=build/examples/run_sim
OUT=logs/hop_gated
mkdir -p "$OUT"

[ -x "$BIN" ] || { echo "нет $BIN — соберите: cmake --build build --target run_sim -j"; exit 1; }
python3 configs/hop_gated/gen_configs.py >/dev/null || exit 1

export SIM_UE_THREADS=1
export SIM_STATS_THREAD=0

run() {  # run <config> <log>
  local cfg="$1" log="$2"
  echo "[run] $cfg -> $log"
  timeout 1800 "$BIN" "$cfg" "$SIM_S" 900 > "$log" 2>&1 || echo "  !! rc=$? ($cfg)"
}

# 1) Бит-в-бит: тот же конфиг, что эталон logs/hop_smoke/s0.log (гейт выключен).
run logs/hop_smoke/cfg/s0.json "$OUT/g0_ref.log"

# 2) Гейт ВЫКЛ vs ВКЛ на одной точке (T=160 мс, UE включаются в 200 мс).
run configs/hop_gated/g0_on200_T160.json "$OUT/g0_on200_T160.log"
run configs/hop_gated/g1_on200_T160.json "$OUT/g1_on200_T160.log"

# 3) Рост T_ssb (периода визита соты): 160 -> 640 мс + контроль без гейта
#    (контроль показывает, что RLF-режим при T=640 даёт расписание, не гейт).
run configs/hop_gated/g1_on200_T640.json "$OUT/g1_on200_T640.log"
run configs/hop_gated/g0_on200_T640.json "$OUT/g0_on200_T640.log"

# 4) Гейт ВКЛ, UE включены с нуля (гейт не «запрещает» доступ, а ставит в окно).
run configs/hop_gated/g1_on0_T160.json "$OUT/g1_on0_T160.log"

# 5) Негативный тест: гейт включён без расписания — должен отказать «в открытую»
#    (предупреждение + прежнее поведение). Короткого прогона достаточно.
SIM_S_SAVE=$SIM_S; SIM_S=5
run configs/hop_gated/g1_nosched.json "$OUT/g1_nosched.log"
SIM_S=$SIM_S_SAVE

echo "[done] логи в $OUT/"
