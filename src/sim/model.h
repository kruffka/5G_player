#ifndef _NR_MODEL_H_
#define _NR_MODEL_H_

#include <pthread.h>
#include "config.h"
#include "ue/ue_api.h"
#include "gnb/gnb_api.h"
#include "ntn_channel.h"
#include "mempool/mempool.h"

typedef void (* nr_model_dl_tick)(struct model_app_s *model);
typedef void (* nr_model_ul_tick)(struct model_app_s *model);

/* Small DL delay envelope: borrowed NR_Sched_Rsp_t from model->pool. */
typedef struct nr_model_dl_envelope_s {
    uint32_t frame;
    uint32_t slot;
    NR_Sched_Rsp_t *rsp;
    int refcnt;
} nr_model_dl_envelope_t;

typedef struct model_app_s {
    nr_ue_t **UEs;
    nr_gnb_t **gNBs;
    nr_model_config_t *cfg;
    nr_channel_t **channel;
    memory_pool_t pool;      /* NR_Sched_Rsp_t blocks */
    memory_pool_t env_pool;  /* nr_model_dl_envelope_t */
    memory_pool_t ul_pool;   /* ul_model_request_t */
    uint64_t tick;
    double elapsed_time_s;
    double time_of_tick_s;
    int slots_per_frame;
    int frame;
    int slot;
    double step_size;
    bool fast_mac_mode;          /* opt-in: SIM_FAST_MAC static MAC-only run */
    /* Возврат свободных страниц glibc операционной системе (malloc_trim):
     * период в тиках, 0 — выключено. См. nr_model_tick(), SIM_MALLOC_TRIM_SEC. */
    int malloc_trim_period_ticks;
    nr_model_dl_tick dl_tick;
    nr_model_ul_tick ul_tick;
    /* Pre-zeroed empty DL rsp for MAC-channel warmup (counts only updated). */
    NR_Sched_Rsp_t *mac_dl_scratch;

    /* Ф0-пилот: состояние честного CSI-контура и предиктора на пару (gNB, UE)
     * (массив num_gNBs × num_UEs элементов типа nr_model_csi_slot_t; тип
     * определён в model.c, здесь хранится как void*). */
    void *csi;

    /* SDM: многолучевой MAC2MAC (межлучевые помехи + выбор луча по RSRP).
     * Массив nr_model_sdm_t[cfg->num_gNBs], создаётся в nr_model_init(), когда в
     * конфиге gNB включён beam_config.sdm.mode (см. src/sim/model.c). */
    void *sdm;

    /* Мульти-CC: кэш «какой CC обслуживает UE» размером num_gNBs × num_UEs
     * (индекс g*num_UEs + u). Заполняется ТОЛЬКО в последовательной части тика
     * (nr_model_dl_tick_mac / UL-фаза), потому что для этого читается список UE
     * gNB (общий ресурс). UE-воркеры читают кэш — иначе получалась бы гонка
     * «чтение общего списка UE из нескольких потоков vs его изменение gNB». */
    int *ue_cc;

    /* ------------------------------------------------------------------
     * UE-parallelisation (thread pool + per-tick barrier).
     *
     * The actual tpool_t / task_ans_t objects are C-only and stored as opaque
     * void* so this C-header stays includable from C++ (`extern "C"` TU).
     * The concrete allocation / worker functions live in model.c.
     * ------------------------------------------------------------------ */
    void *ue_tpool;               /* tpool_t*    : worker pool for UE jobs    */
    void *ue_ans;                 /* task_ans_t* : per-tick job-barrier        */
    void *ue_jobs;                /* ue_job_desc_t[]: persistent job arguments */
    void *ul_data;                /* void**       : per-UE UL TX results      */
    int   ue_jobs_cap;            /* number of job descriptors               */
    int   num_threads;            /* worker threads in ue_tpool               */
    pthread_mutex_t dl_env_mutex; /* guards shared env refcnt (delayed DL)    */
    /* Envelopes whose ref-count reached 0 inside a worker. The actual free is
     * deferred until the per-tick barrier returned, because the last UE to
     * finish a shared envelope may still be read by another worker, we must
     * not release it before ALL workers stopped touching it. */
    void *pending_free;           /* void** : nr_model_dl_envelope_t*          */
    int   pending_free_n;         /* how many envelopes waiting for release    */
    int   pending_free_cap;       /* slot capacity == num_gNBs (max shared env per tick) */
    /* Optional gNB<->UE pipeline: the gNB phases (gnb_dl/gnb_ul) run on the
     * calling thread while a persistent UE thread runs ue_dl/ue_ul for the same
     * slot. The MAC delay queue decouples the sides (different ring cells), and
     * a generation handshake keeps them in lockstep. Gated by SIM_UE_PIPELINE. */
    int   pipe_enabled;
    int   pipe_run;               /* UE thread: keep running                   */
    void *pipe_thr;               /* pthread_t                                  */
    int   pipe_gen;               /* atomic: generation set by the main thread  */
    int   pipe_done;              /* atomic: last generation the UE thread did  */
    int   pipe_last;              /* UE thread: last processed generation       */
} nr_model_t;

nr_model_t *nr_model_init(const char *cfg_filepath);
void nr_model_prepare(nr_model_t *model);

void nr_model_deinit(nr_model_t *model);

void nr_model_tick(nr_model_t *model);

/* Б4: печать метрики обнаружения нового абонента — по одной строке [discovery]
 * на UE плюс агрегированная строка. Вызывается в конце прогона (run_sim.cc).
 * Молчит, если ни у одной UE не включён mac_config.discovery_report, поэтому
 * лог старых конфигов не меняется. */
void nr_model_discovery_report(nr_model_t *model);

#endif // _NR_MODEL_H_
