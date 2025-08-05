#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"

void free_rlc_config(rlc_config_t *config, int num_UEs) {
    for (int i = 0; i < num_UEs; i++) {
        for (int j = 0; j < MAX_SRBS_PER_UE; j++) {
            if (config[i].srb[j]) free(config[i].srb[j]);
        }
        for (int j = 0; j < MAX_DRBS_PER_UE; j++) {
            if (config[i].drb[j]) free(config[i].drb[j]);
        }
    }
}

rlc_mode_e parse_rlc_mode(const cJSON *mode_item) {
    if (mode_item == NULL || !cJSON_IsString(mode_item)) {
        return RLC_MODE_NONE;
    }
    const char *mode_str = mode_item->valuestring;
    
    if (strcmp(mode_str, "AM") == 0) {
        return RLC_MODE_AM;
    } else if (strcmp(mode_str, "UM") == 0) {
        return RLC_MODE_UM;
    } else if (strcmp(mode_str, "TM") == 0) {
        return RLC_MODE_TM;
    } else {
        LOG_E(CONFIG, "Unknown RLC mode: %s\n", mode_str);
        return RLC_MODE_NONE;
    }
}

rlc_entity_conf_t* parse_rlc_entity(cJSON *entity_json) {
    rlc_entity_conf_t *entity = (rlc_entity_conf_t*)malloc(sizeof(rlc_entity_conf_t));
    if (!entity) return NULL;

    entity->mode = parse_rlc_mode(cJSON_GetObjectItem(entity_json, "mode"));

    switch (entity->mode) {
        case RLC_MODE_AM:
            entity->t_poll_retransmit = cJSON_GetObjectItem(entity_json, "t_poll_retransmit")->valueint;
            entity->t_status_prohibit = cJSON_GetObjectItem(entity_json, "t_status_prohibit")->valueint;
            entity->poll_pdu = cJSON_GetObjectItem(entity_json, "poll_pdu")->valueint;
            entity->poll_byte = cJSON_GetObjectItem(entity_json, "poll_byte")->valueint;
            entity->max_retx_threshold = cJSON_GetObjectItem(entity_json, "max_retx_threshold")->valueint;
            // fallthrough
        case RLC_MODE_UM:
            entity->t_reassembly = cJSON_GetObjectItem(entity_json, "t_reassembly")->valueint;
            entity->sn_field_length = cJSON_GetObjectItem(entity_json, "sn_field_length")->valueint;
            entity->rx_maxsize = cJSON_GetObjectItem(entity_json, "rx_maxsize")->valueint;
            // fallthrough
        case RLC_MODE_TM:
            entity->tx_maxsize = cJSON_GetObjectItem(entity_json, "tx_maxsize")->valueint;
            break;
        default:
            break;
    }
    return entity;
}

static int parse_ues_cfg(nr_model_config_t *config, cJSON *root) {
    
    cJSON *UEs = cJSON_GetObjectItem(root, "UEs");
    if (UEs) {
        config->num_UEs = cJSON_GetArraySize(UEs);
    } else {
        config->num_UEs = 0;
    }

    LOG_D(CONFIG, "num_UEs %d\n", config->num_UEs);

    config->UEs = calloc(config->num_UEs, sizeof(nr_ue_config_t));

    if (config->UEs == NULL) {
        free(config);
        LOG_E(CONFIG, "Error calloc UEs config\n");
        return -1;
    }

    for (int i = 0; i < config->num_UEs; i++) {
        cJSON *ue_item = cJSON_GetArrayItem(UEs, i);
        cJSON *ue_id = cJSON_GetObjectItem(ue_item, "ue_id");
        cJSON *cell_id = cJSON_GetObjectItem(ue_item, "cell_id");

        if (ue_id) {
            config->UEs[i].ue_id = ue_id->valueint;
        } else {
            config->UEs[i].ue_id = -1;
        }
        if (cell_id) {
            config->UEs[i].cell_id = cell_id->valueint;
        } else {
            config->UEs[i].cell_id = -1;
        }
        cJSON *rlc_config = cJSON_GetObjectItem(ue_item, "rlc_config");
        if (rlc_config) {
            config->UEs[i].rlc = calloc(1, sizeof(rlc_config_t));
            if (config->UEs[i].rlc == NULL) {
                free(config);
                LOG_E(CONFIG, "Error calloc UE%d RLC config\n", i);
                return -1;
            }
            cJSON *srb = cJSON_GetObjectItem(rlc_config, "srb");
            for (int s = 0; srb && s < MAX_SRBS_PER_UE; s++) {
                char buf[8];
                snprintf(buf, sizeof(buf), "%d", s);
                cJSON *srbx = cJSON_GetObjectItem(srb, buf);
                if (srbx) {
                    config->UEs[i].rlc->srb[s] = parse_rlc_entity(srbx);
                }
            }
            cJSON *drb = cJSON_GetObjectItem(rlc_config, "drb");
            for (int d = 0; drb && d < MAX_DRBS_PER_UE; d++) {
                char buf[8];
                snprintf(buf, sizeof(buf), "%d", d);
                cJSON *drbx = cJSON_GetObjectItem(drb, buf);
                if (drbx) {
                    config->UEs[i].rlc->drb[d] = parse_rlc_entity(drbx);
                }
            }
        }
        cJSON *mac_config = cJSON_GetObjectItem(ue_item, "mac_config");
        if (mac_config) {

        }

        cJSON *phy_config = cJSON_GetObjectItem(ue_item, "phy_config");
        if (phy_config) {

        }
    }
}

static int parse_gnbs_cfg(nr_model_config_t *config, cJSON *root) {
    cJSON *gNBs = cJSON_GetObjectItem(root, "gNBs");
    if (gNBs) {
        config->num_gNBs = cJSON_GetArraySize(gNBs);
    } else {
        config->num_gNBs = 0;
    }
    config->gNBs = calloc(config->num_gNBs, sizeof(nr_gNB_config_t));
    if (config->gNBs == NULL) {
        free(config);
        LOG_E(CONFIG, "Error calloc gNBs config\n");
        return -1;
    }
    for (int i = 0; i < config->num_gNBs; i++) {
        cJSON *gNB_item = cJSON_GetArrayItem(gNBs, i);
        cJSON *gNB_id = cJSON_GetObjectItem(gNB_item, "gNB_id");
        cJSON *cell_id = cJSON_GetObjectItem(gNB_item, "cell_id");

        if (gNB_id) {
            config->gNBs[i].gNB_id = gNB_id->valueint;
        } else {
            config->gNBs[i].gNB_id = -1;
        }

        if (cell_id) {
            config->gNBs[i].cell_id = cell_id->valueint;
        } else {
            config->gNBs[i].cell_id = -1;
        }
        cJSON *rlc_config = cJSON_GetObjectItem(gNB_item, "rlc_config");
        if (rlc_config) {
            config->gNBs[i].rlc = calloc(1, sizeof(rlc_config_t));
            if (config->gNBs[i].rlc == NULL) {
                free(config);
                LOG_E(CONFIG, "Error calloc gNB%d RLC config\n", i);
                return -1;
            }
            cJSON *srb = cJSON_GetObjectItem(rlc_config, "srb");
            for (int s = 0; srb && s < MAX_SRBS_PER_UE; s++) {
                char buf[8];
                snprintf(buf, sizeof(buf), "%d", s);
                cJSON *srbx = cJSON_GetObjectItem(srb, buf);
                if (srbx) {
                    config->gNBs[i].rlc->srb[s] = parse_rlc_entity(srbx);
                }
            }
            cJSON *drb = cJSON_GetObjectItem(rlc_config, "drb");
            for (int d = 0; drb && d < MAX_DRBS_PER_UE; d++) {
                char buf[8];
                snprintf(buf, sizeof(buf), "%d", d);
                cJSON *drbx = cJSON_GetObjectItem(drb, buf);
                if (drbx) {
                    config->gNBs[i].rlc->drb[d] = parse_rlc_entity(drbx);
                }
            }
        }
        cJSON *mac_config = cJSON_GetObjectItem(gNB_item, "mac_config");
        if (mac_config) {

        }

        cJSON *phy_config = cJSON_GetObjectItem(gNB_item, "phy_config");
        if (phy_config) {

        }
    }
}

nr_model_config_t *parse_json_file(const char *filename) {
    FILE *file = fopen(filename, "r");
    if (!file) {
        LOG_E(CONFIG, "Error opening file %s\n", filename);
        return NULL;
    }

    fseek(file, 0, SEEK_END);
    long length = ftell(file);
    fseek(file, 0, SEEK_SET);
    char *data = (char*)malloc(length + 1);
    fread(data, 1, length, file);
    fclose(file);
    data[length] = '\0';

    cJSON *root = cJSON_Parse(data);
    free(data);
    if (!root) {
        LOG_E(CONFIG, "Error parsing JSON\n");
        return NULL;
    }

    nr_model_config_t *config = (nr_model_config_t*)calloc(1, sizeof(nr_model_config_t));
    if (config == NULL) {
        LOG_E(CONFIG, "Error calloc config\n");
        return NULL;
    }
    
    if (parse_ues_cfg(config, root) < 0) {
        LOG_E(CONFIG, "Error parse UEs config\n");
        return NULL;
    }

    if (parse_gnbs_cfg(config, root) < 0) {
        LOG_E(CONFIG, "Error parse gNBs config\n");
    }

    cJSON_Delete(root);
    return config;
}

void print_config(const nr_model_config_t *config) {
    if (config == NULL) {
        return;
    }
    printf("UEs: %d\n", config->num_UEs);
    for (int i = 0; i < config->num_UEs; i++) {
        printf("UE ID: %d\n", config->UEs[i].ue_id);
        if (config->UEs[i].rlc) {
            for (int s = 0; s < MAX_SRBS_PER_UE; s++) {
                if (config->UEs[i].rlc->srb[s]) {
                    printf("  SRB%d Configuration:\n", s);
                    printf("    t_poll_retransmit: %d\n", config->UEs[i].rlc->srb[s]->t_poll_retransmit);
                    printf("    t_status_prohibit: %d\n", config->UEs[i].rlc->srb[s]->t_status_prohibit);
                    printf("    poll_pdu: %d\n", config->UEs[i].rlc->srb[s]->poll_pdu);
                    printf("    poll_byte: %d\n", config->UEs[i].rlc->srb[s]->poll_byte);
                    printf("    max_retx_threshold: %d\n", config->UEs[i].rlc->srb[s]->max_retx_threshold);
                    printf("    t_reassembly: %d\n", config->UEs[i].rlc->srb[s]->t_reassembly);
                    printf("    sn_field_length: %d\n", config->UEs[i].rlc->srb[s]->sn_field_length);
                    printf("    rx_maxsize: %d\n", config->UEs[i].rlc->srb[s]->rx_maxsize);
                    printf("    tx_maxsize: %d\n", config->UEs[i].rlc->srb[s]->tx_maxsize);
                    printf("\n");
                }
            }
            for (int d = 0; d < MAX_DRBS_PER_UE; d++) {
                if (config->UEs[i].rlc->drb[d]) {
                    printf("  DRB%d Configuration:\n", d);
                    printf("    t_poll_retransmit: %d\n", config->UEs[i].rlc->drb[d]->t_poll_retransmit);
                    printf("    t_status_prohibit: %d\n", config->UEs[i].rlc->drb[d]->t_status_prohibit);
                    printf("    poll_pdu: %d\n", config->UEs[i].rlc->drb[d]->poll_pdu);
                    printf("    poll_byte: %d\n", config->UEs[i].rlc->drb[d]->poll_byte);
                    printf("    max_retx_threshold: %d\n", config->UEs[i].rlc->drb[d]->max_retx_threshold);
                    printf("    t_reassembly: %d\n", config->UEs[i].rlc->drb[d]->t_reassembly);
                    printf("    sn_field_length: %d\n", config->UEs[i].rlc->drb[d]->sn_field_length);
                    printf("    rx_maxsize: %d\n", config->UEs[i].rlc->drb[d]->rx_maxsize);
                    printf("    tx_maxsize: %d\n", config->UEs[i].rlc->drb[d]->tx_maxsize);
                    printf("\n");
                }
            }
        }
    }
    printf("\n");

    printf("gNBs: %d\n", config->num_gNBs);
    for (int i = 0; i < config->num_gNBs; i++) {
        printf("gNB ID: %d\n", config->gNBs[i].gNB_id);
        if (config->gNBs[i].rlc) {
            for (int s = 0; s < MAX_SRBS_PER_UE; s++) {
                if (config->gNBs[i].rlc->srb[s]) {
                    printf("  SRB%d Configuration:\n", s);
                    printf("    t_poll_retransmit: %d\n", config->gNBs[i].rlc->srb[s]->t_poll_retransmit);
                    printf("    t_status_prohibit: %d\n", config->gNBs[i].rlc->srb[s]->t_status_prohibit);
                    printf("    poll_pdu: %d\n", config->gNBs[i].rlc->srb[s]->poll_pdu);
                    printf("    poll_byte: %d\n", config->gNBs[i].rlc->srb[s]->poll_byte);
                    printf("    max_retx_threshold: %d\n", config->gNBs[i].rlc->srb[s]->max_retx_threshold);
                    printf("    t_reassembly: %d\n", config->gNBs[i].rlc->srb[s]->t_reassembly);
                    printf("    sn_field_length: %d\n", config->gNBs[i].rlc->srb[s]->sn_field_length);
                    printf("    rx_maxsize: %d\n", config->gNBs[i].rlc->srb[s]->rx_maxsize);
                    printf("    tx_maxsize: %d\n", config->gNBs[i].rlc->srb[s]->tx_maxsize);
                    printf("\n");
                }
            }
            for (int d = 0; d < MAX_DRBS_PER_UE; d++) {
                if (config->gNBs[i].rlc->drb[d]) {
                    printf("  DRB%d Configuration:\n", d);
                    printf("    t_poll_retransmit: %d\n", config->gNBs[i].rlc->drb[d]->t_poll_retransmit);
                    printf("    t_status_prohibit: %d\n", config->gNBs[i].rlc->drb[d]->t_status_prohibit);
                    printf("    poll_pdu: %d\n", config->gNBs[i].rlc->drb[d]->poll_pdu);
                    printf("    poll_byte: %d\n", config->gNBs[i].rlc->drb[d]->poll_byte);
                    printf("    max_retx_threshold: %d\n", config->gNBs[i].rlc->drb[d]->max_retx_threshold);
                    printf("    t_reassembly: %d\n", config->gNBs[i].rlc->drb[d]->t_reassembly);
                    printf("    sn_field_length: %d\n", config->gNBs[i].rlc->drb[d]->sn_field_length);
                    printf("    rx_maxsize: %d\n", config->gNBs[i].rlc->drb[d]->rx_maxsize);
                    printf("    tx_maxsize: %d\n", config->gNBs[i].rlc->drb[d]->tx_maxsize);
                    printf("\n");
                }
            }
        }
    }
}