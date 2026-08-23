#ifndef _NR_MODEL_H_
#define _NR_MODEL_H_

#include "config.h"
#include "ue/ue_api.h"
#include "gnb/gnb_api.h"
#include "ntn_channel.h"
#include "mempool/mempool.h"

typedef void (* nr_model_dl_tick)(struct model_app_s *model);
typedef void (* nr_model_ul_tick)(struct model_app_s *model);

typedef struct nr_model_dl_envelope_s {
    uint32_t frame;
    uint32_t slot;
    NR_Sched_Rsp_t *rsp;  /* borrowed rsp block from model->pool (owned by envelope) */
    int refcnt;           /* число UE-очередей, в которые push-нут ptr */
} nr_model_dl_envelope_t;

typedef struct model_app_s {
    nr_ue_t **UEs;
    nr_gnb_t **gNBs;
    nr_model_config_t *cfg;
    nr_channel_t **channel; // channel matrix
    memory_pool_t pool;     /* крупные блоки NR_Sched_Rsp_t (~1МБ) */
    memory_pool_t env_pool;  /* маленькие конверты для DL */
    memory_pool_t ul_pool;   /* ul_model_request_t на весь tick */
    uint64_t tick; // abs_tti
    double elapsed_time_s;
    double time_of_tick_s;
    int slots_per_frame;
    int frame;
    int slot;
    double step_size;
    nr_model_dl_tick dl_tick;
    nr_model_ul_tick ul_tick;
    /* Скретч-буферы для доставки через NTN MAC-канал. */
    NR_Sched_Rsp_t *mac_dl_scratch;   /* не используется в режиме envelope */
    nr_model_dl_envelope_t *mac_dl_snap; /* маленький конверт для pop'а */
    ul_model_request_t *mac_ul_scratch;  /* маленький запроc для pop'а UL */
} nr_model_t;

nr_model_t *nr_model_init(const char *cfg_filepath);
void nr_model_prepare(nr_model_t *model);

void nr_model_deinit(nr_model_t *model);

void nr_model_tick(nr_model_t *model);

#endif // _NR_MODEL_H_