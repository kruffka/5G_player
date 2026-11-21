#ifndef _NR_MAC_API_H_
#define _NR_MAC_API_H_

#include <stdint.h>
#include <stdbool.h>
#include "stack/mac_nr/mac_config.h"
#include "stack/mac_nr/nr_mac_gnb_entity.h"
#include "stack/mac_nr/nr_mac_ue_entity.h"


enum {
  NR_MODEL_MAC_PRACH_PDU = 0,
  NR_MODEL_MAC_RX_IND_PDU = 1,
  NR_MODEL_MAC_UCI_IND_PDU = 2,
};

/* ==================== mac2mac TB/slot loss simulation (SINR/BLER) ====================
 * Отдельный лёгкий xorshift32 RNG на (UE, direction), сидируется из конфига
 * (channel_model.seed). Используется чтобы решить, потерян ли текущий TB:
 * генерируем u ~ U[0,1) и сравниваем с текущим BLER направления.
 * Не путать с "taus()" (используется планировщиком/RA gNB) - здесь нужен
 * независимый, детерминированный по (UE,direction) поток случайных чисел.
 * Тип drop_rng_t определён в nr_mac_ue_entity.h (включён выше). */

static inline void drop_rng_seed(drop_rng_t *r, uint32_t seed) {
  r->state = seed ? seed : 0x9E3779B9u;
}

static inline uint32_t drop_rng_next(drop_rng_t *r) {
  uint32_t x = r->state;
  x ^= x << 13;
  x ^= x >> 17;
  x ^= x << 5;
  r->state = x;
  return x;
}

/* true, если TB нужно считать потерянным (случайное число < bler). */
static inline bool tb_is_lost(drop_rng_t *r, double bler) {
  const double u = (double)drop_rng_next(r) / (double)UINT32_MAX;
  return u < bler;
}

typedef struct ul_request_pdu_s {
  uint16_t PDUType;
  uint32_t PDUSize;
  /* Решение о потере UL TB (DESIGN_zmq_split.md §4). В local/both его, как и
   * раньше, принимает gNB в mac_gnb_rx_tick по ul_rng/ul_bler (поле не
   * читается). В split RNG и BLER живут только на UE, поэтому флаг заполняет
   * UE перед упаковкой, а gNB читает его из запроса. */
  uint8_t  tb_lost;
  union {
    nfapi_nr_prach_indication_pdu_t prach_pdu;
    nfapi_nr_rx_data_pdu_t rx_ind;
    /* Внимание: сюда записывается целая nfapi_nr_uci_indication_t
     * (см. mac_ue_tx_tick/mac_gnb_rx_tick), поэтому тип члена - она сама,
     * а не узкий nfapi_nr_uci_pucch_pdu_format_0_1_t. */
    nfapi_nr_uci_indication_t uci_ind;
  };
} ul_request_pdu_t;

#define NRMODEL_NR_MAX_UL_PDUS (4)
#define NRMODEL_MAGIC (0xC0FFEE)
typedef struct ul_model_request_s {
  uint32_t header;
  /// System Frame Number (0-1023)
  uint16_t SFN;
  /// Slot number (0-19)
  uint16_t Slot;
    /// Number of PDUs that are included in this message. All PDUs in the message are numbered in order. Value 0 -> 255
  uint8_t nPDUs;
  /// Компонентная несущая (сота) UE, к которой относятся PDUs этого запроса.
  /// Заполняется моделью (nr_model_ul_stamp_cc) из обслуживающего CC UE;
  /// mac_gnb_rx_tick кладёт его в UL_INFO->CC_id и в UL_tti_req_ahead[CC_id].
  uint8_t CC_id;
  /// C-RNTI UE на момент генерации запроса. Нужен split-режиму: у gNB-процесса
  /// нет UE-стеков, и он восстанавливает model->ue_rnti[g][u] только из
  /// UL-запросов (ue_crnti). В местном режиме (both/local) не читается.
  uint32_t ue_crnti;
  /// List containing PDUs
  ul_request_pdu_t ul_req_body[NRMODEL_NR_MAX_UL_PDUS];

  nfapi_nr_uci_t uci_list_pdu[1];

  /* ---- UL channel/loss context (заполняется mac_ue_tx_tick, читается
   * mac_gnb_rx_tick при обработке NR_MODEL_MAC_RX_IND_PDU). Указатель на
   * RNG-состояние UE, а не копия: состояние RNG должно "жить" в UE между
   * тиками, само значение BLER копируется на момент генерации TB. ---- */
  double      ul_bler;
  drop_rng_t *ul_rng;
} ul_model_request_t;


nr_mac_ue_t *new_nr_ue_mac_entity(ue_mac_config_t *mac_cfg);
int new_nr_gnb_mac_entity(nr_mac_gnb_t *mac, gnb_mac_config_t *mac_cfg);

void mac_ue_rx_tick(nr_mac_ue_t *mac, NR_Sched_Rsp_t *sched_resp);
void mac_ue_tx_tick(nr_mac_ue_t *mac, ul_model_request_t *ul_model_req);
void mac_gnb_rx_tick(nr_mac_gnb_t *gNB, ul_model_request_t *ul_model_req);
void mac_gnb_tx_tick(nr_mac_gnb_t *gNB, NR_Sched_Rsp_t *sched_info);
bool is_cset0_present(frequency_range_t const fr, uint8_t const kssb);
int8_t nr_mac_rrc_data_ind_ue(const struct nr_ue_stack_s *stack_p,
                              const int channel,
                              const uint8_t *pduP,
                              const sdu_size_t pdu_len);
/* MAC-only mode (UE without RLC): CCCH (e.g. RRCSetup) is passed
 * directly to the UE RRC decoder. */
int handle_ccch_dl(struct nr_ue_stack_s *stack_p,
                   const uint8_t *pduP,
                   const sdu_size_t pdu_len);

/* ---- D2: диагностика цепочки TBS-mismatch / RLF (только при SIM_D2_DBG=1) ----
 * Считает по UE: сколько DL PDSCH PDU дошло до UE-стека, сколько из них модель
 * потеряла (tb_is_lost), сколько было предупреждений «NDI re-tx, но TBS другой»
 * и с каким dl_bler это происходило. Печатается раз в секунду из model_tick.
 * При SIM_D2_DBG не заданном — счётчики не ведутся (поведение не меняется,
 * лог не меняется). */
int  nr_mac_ue_d2_enabled(void);
void nr_mac_ue_d2_dl_tb(nr_mac_ue_t *mac, int lost);
void nr_mac_ue_d2_mismatch(nr_mac_ue_t *mac, int harq_pid, int round, int ndi,
                           int tbs_computed, int tbs_stored);
void nr_mac_ue_d2_dci(nr_mac_ue_t *mac, int harq_pid, int ndi, int tbs, uint64_t slot, int dedicated);
void nr_mac_ue_d2_note_tb_lost(nr_mac_ue_t *mac, int harq_pid, int lost);
void nr_mac_ue_d2_ul_tb(nr_mac_ue_t *mac);
void nr_mac_ue_d2_dump(void);
/* D2, gNB-сторона: причина отсутствия UL-гранта (env SIM_D2_DBG).
 * reason: 0 cellhop_now, 1 cellhop_target, 2 no_harq, 3 no_data, 4 grant, 5 SR */
void nr_mac_d2_ul_event(int uid, int reason);
void nr_mac_d2_ul_dump(void);
void nr_mac_ue_d2_summary(void);

#endif // _NR_MAC_API_H_