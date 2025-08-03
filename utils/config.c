#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"

void free_rlc_config(rlc_config_t *config, int num_ues) {
    for (int i = 0; i < num_ues; i++) {
        for (int j = 0; j < MAX_SRBS_PER_UE; j++) {
            if (config[i].srb[j]) free(config[i].srb[j]);
        }
        for (int j = 0; j < MAX_DRBS_PER_UE; j++) {
            if (config[i].drb[j]) free(config[i].drb[j]);
        }
    }
}

rlc_entity_conf_t* parse_rlc_entity(cJSON *entity_json) {
    rlc_entity_conf_t *entity = (rlc_entity_conf_t*)malloc(sizeof(rlc_entity_conf_t));
    if (!entity) return NULL;

    entity->t_poll_retransmit = cJSON_GetObjectItem(entity_json, "t_poll_retransmit")->valueint;
    entity->t_status_prohibit = cJSON_GetObjectItem(entity_json, "t_status_prohibit")->valueint;
    entity->poll_pdu = cJSON_GetObjectItem(entity_json, "poll_pdu")->valueint;
    entity->poll_byte = cJSON_GetObjectItem(entity_json, "poll_byte")->valueint;
    entity->max_retx_threshold = cJSON_GetObjectItem(entity_json, "max_retx_threshold")->valueint;
    entity->t_reassembly = cJSON_GetObjectItem(entity_json, "t_reassembly")->valueint;
    entity->sn_field_length = cJSON_GetObjectItem(entity_json, "sn_field_length")->valueint;
    entity->rx_maxsize = cJSON_GetObjectItem(entity_json, "rx_maxsize")->valueint;
    entity->tx_maxsize = cJSON_GetObjectItem(entity_json, "tx_maxsize")->valueint;

    return entity;
}

rlc_config_t* parse_json_file(const char *filename, int *num_ues) {
    FILE *file = fopen(filename, "r");
    if (!file) {
        fprintf(stderr, "Error opening file %s\n", filename);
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
        fprintf(stderr, "Error parsing JSON\n");
        return NULL;
    }

    cJSON *rlc_config = cJSON_GetObjectItem(root, "rlc_config");
    *num_ues = cJSON_GetArraySize(rlc_config);
    rlc_config_t *configs = (rlc_config_t*)calloc(*num_ues, sizeof(rlc_config_t));

    for (int i = 0; i < *num_ues; i++) {
        cJSON *ue_item = cJSON_GetArrayItem(rlc_config, i);
        configs[i].ue_id = cJSON_GetObjectItem(ue_item, "ue_id")->valueint;

        cJSON *srb = cJSON_GetObjectItem(ue_item, "srb");
        for (int s = 0; s < MAX_SRBS_PER_UE; s++) {
            char buf[8];
            snprintf(buf, sizeof(buf), "%d", s);
            cJSON *srbx = cJSON_GetObjectItem(srb, buf);
            if (srbx) {
                configs[i].srb[s] = parse_rlc_entity(srbx);
            }
        }

        cJSON *drb = cJSON_GetObjectItem(ue_item, "drb");
        for (int d = 0; d < MAX_DRBS_PER_UE; d++) {
            char buf[8];
            snprintf(buf, sizeof(buf), "%d", d);
            cJSON *drbx = cJSON_GetObjectItem(drb, buf);
            if (drbx) {
                configs[i].drb[d] = parse_rlc_entity(drbx);
            }
        }
    }

    cJSON_Delete(root);
    return configs;
}

void print_config(const rlc_config_t *config, int num_ues) {
    printf("UEs: %d\n", num_ues);
    for (int i = 0; i < num_ues; i++) {
        printf("UE ID: %d\n", config[i].ue_id);
        for (int s = 0; s < MAX_SRBS_PER_UE; s++) {
            if (config[i].srb[s]) {
                printf("  SRB%d Configuration:\n", s);
                printf("    t_poll_retransmit: %d\n", config[i].srb[s]->t_poll_retransmit);
                printf("    t_status_prohibit: %d\n", config[i].srb[s]->t_status_prohibit);
                printf("    poll_pdu: %d\n", config[i].srb[s]->poll_pdu);
                printf("    poll_byte: %d\n", config[i].srb[s]->poll_byte);
                printf("    max_retx_threshold: %d\n", config[i].srb[s]->max_retx_threshold);
                printf("    t_reassembly: %d\n", config[i].srb[s]->t_reassembly);
                printf("    sn_field_length: %d\n", config[i].srb[s]->sn_field_length);
                printf("    rx_maxsize: %d\n", config[i].srb[s]->rx_maxsize);
                printf("    tx_maxsize: %d\n", config[i].srb[s]->tx_maxsize);
                printf("\n");
            }
        }
        for (int d = 0; d < MAX_DRBS_PER_UE; d++) {
            if (config[i].drb[d]) {
                printf("  DRB%d Configuration:\n", d);
                printf("    t_poll_retransmit: %d\n", config[i].drb[d]->t_poll_retransmit);
                printf("    t_status_prohibit: %d\n", config[i].drb[d]->t_status_prohibit);
                printf("    poll_pdu: %d\n", config[i].drb[d]->poll_pdu);
                printf("    poll_byte: %d\n", config[i].drb[d]->poll_byte);
                printf("    max_retx_threshold: %d\n", config[i].drb[d]->max_retx_threshold);
                printf("    t_reassembly: %d\n", config[i].drb[d]->t_reassembly);
                printf("    sn_field_length: %d\n", config[i].drb[d]->sn_field_length);
                printf("    rx_maxsize: %d\n", config[i].drb[d]->rx_maxsize);
                printf("    tx_maxsize: %d\n", config[i].drb[d]->tx_maxsize);
                printf("\n");
            }
        }
    }
}