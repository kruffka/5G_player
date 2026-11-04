#!/usr/bin/env python3
"""Генератор конфигов для smoke-проверки Б3/Б4 (гейт PRACH + метрика обнаружения).

Точка отсчёта — проверенный прогон N=16, A=4, B=4 из logs/hop_smoke/cfg/s0.json
(он же N16_a4_b4_t80 кампании hop_camp2). Ключи гейта добавляются ТОЛЬКО сюда,
configs/hop/* и logs/hop_camp2/* не трогаются: кампания считает замороженным
бинарником logs/hop_camp2/bin/run_sim_<sha>.

Что генерируется:
  T160.sched.json / T640.sched.json — расписания обхода, у которых период
      РАВЕН периоду SSB-визита каждой соты (T = 160 или 640 мс). В базовом
      расписании кампании активные соты получают ДВА bc-визита за период
      (80 мс), а пустые — один (160 мс); для метрики обнаружения нужен
      однозначный T, поэтому здесь у каждой соты ровно один bc-визит за период.
  g0_on200_T160.json  — гейт ВЫКЛ, UE включаются в t=200 мс  (базовая линия)
  g1_on200_T160.json  — гейт ВКЛ,  UE включаются в t=200 мс
  g1_on200_T640.json  — гейт ВКЛ,  t=200 мс, T=640 мс (проверка роста задержки)
  g1_on0_T160.json    — гейт ВКЛ,  UE включены с t=0 (проверка, что гейт не
                        «запрещает доступ», а только ставит его в окно)

Запуск:  python3 configs/hop_gated/gen_configs.py
Затем:   configs/hop_gated/run_smoke.sh
"""
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent
BASE_CFG = ROOT / "logs" / "hop_smoke" / "cfg" / "s0.json"

SLOT_MS = 0.125
NUM_CELLS = 16
NUM_BEAMS = 4
BC_SLOTS_PER_BEAM = 8          # визит SSB: 8 слотов = 1 мс, как в базовом расписании
DATA_SLOTS = 80                # срез данных активным сотам (10 мс)
ACTIVE_CELLS = [0, 1, 2, 3]


def sched(period_ms: int):
    """Расписание: один bc-визит каждой соты за период + срез данных активным."""
    period = int(round(period_ms / SLOT_MS))
    phases = []
    # broadcast: 4 группы по 4 соты, каждая по 8 слотов => все 16 сот за 32 слота
    for g in range(NUM_CELLS // NUM_BEAMS):
        phases.append({
            "slots": BC_SLOTS_PER_BEAM,
            "type": "bc",
            "cells": [g * NUM_BEAMS + b for b in range(NUM_BEAMS)],
        })
    # данные: луч b обслуживает соту b из ACTIVE_CELLS
    phases.append({"slots": DATA_SLOTS, "type": "data", "cells": list(ACTIVE_CELLS)})
    idle = period - sum(p["slots"] for p in phases)
    assert idle > 0, f"period {period_ms} ms too small for {phases}"
    phases.append({"slots": idle, "type": "data", "cells": [-1] * NUM_BEAMS})
    assert sum(p["slots"] for p in phases) == period
    return {"slot_ms": SLOT_MS, "phases": phases}


def main():
    base = json.loads(BASE_CFG.read_text())
    base_g = base["gNBs"][0]

    for period_ms in (160, 640):
        p = OUT / f"T{period_ms}.sched.json"
        p.write_text(json.dumps(sched(period_ms), indent=1) + "\n")
        print("wrote", p.relative_to(ROOT))

    def make(name, gate, discovery, on_ms, period_ms):
        cfg = json.loads(json.dumps(base))       # глубокая копия
        gnb = cfg["gNBs"][0]
        gnb["mac_config"]["cell_schedule_file"] = str(OUT / f"T{period_ms}.sched.json")
        # период в beam_config = период расписания (в моде 3 не влияет на
        # планирование, но пусть конфиг не врёт)
        gnb["mac_config"]["beam_config"]["beam_hopping_period_slots"] = int(
            round(period_ms / SLOT_MS))
        gnb["mac_config"]["prach_gate_by_schedule"] = gate
        gnb["mac_config"]["discovery_report"] = discovery
        for u in cfg["UEs"]:
            u["on_ms"] = on_ms
        p = OUT / name
        p.write_text(json.dumps(cfg, indent=1) + "\n")
        print("wrote", p.relative_to(ROOT))

    make("g0_on200_T160.json", gate=0, discovery=1, on_ms=200, period_ms=160)
    make("g1_on200_T160.json", gate=1, discovery=1, on_ms=200, period_ms=160)
    make("g1_on200_T640.json", gate=1, discovery=1, on_ms=200, period_ms=640)
    # контроль: тот же T=640 без гейта — проверить, что RLF-режим даёт расписание,
    # а не гейт (в T=640 окно DL раз в 640 мс, а t-PollRetransmit = 45 мс).
    make("g0_on200_T640.json", gate=0, discovery=1, on_ms=200, period_ms=640)
    make("g1_on0_T160.json",   gate=1, discovery=1, on_ms=0,   period_ms=160)

    # Негативный тест: гейт включён, а расписания обхода НЕТ. Гейт обязан
    # отказать «в открытую» (предупреждение + поведение прежнее), а не
    # заблокировать доступ навсегда.
    import copy
    cfg = copy.deepcopy(base)
    g = cfg["gNBs"][0]["mac_config"]
    g["beam_config"]["beam_hopping_mode"] = 0
    g.pop("cell_schedule_file", None)
    g["prach_gate_by_schedule"] = 1
    g["discovery_report"] = 1
    for u in cfg["UEs"]:
        u["on_ms"] = 0
    (OUT / "g1_nosched.json").write_text(json.dumps(cfg, indent=1) + "\n")
    print("wrote configs/hop_gated/g1_nosched.json")


if __name__ == "__main__":
    main()
