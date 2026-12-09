#include "checkpoint.h"
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ff.h"
#include "LCD.h"
#include "queue.h"
typedef struct {
    int8_t a;
    int8_t b;
    int16_t exp_time;
    int c;
    
} Checkpoint;

#define MAX_CHECKPOINTS 32

static Checkpoint s_checkpoints[MAX_CHECKPOINTS];
static size_t s_total_checkpoints = 0;
static size_t s_current_cp = 0;

static size_t split_csv(char *line, char **cols, size_t max_cols) {
    if (!line || !cols || max_cols == 0) {
        return 0;
    }

    size_t count = 0;
    char *start = line;

    while (count < max_cols) {
        cols[count++] = start;
        char *comma = strchr(start, ',');
        if (!comma) {
            break;
        }
        *comma = '\0';
        start = comma + 1;
    }

    return count;
}

FRESULT load_checkpoints(const char *path) {
    if (!path) {
        return FR_INVALID_PARAMETER;
    }

    static FIL fil;
    FRESULT res = f_open(&fil, path, FA_READ);
    if (res != FR_OK) {
        printf("Failed to open %s (err: %d)\r\n", path, res);
        return res;
    }

    s_total_checkpoints = 0;
    s_current_cp = 0;

    static char line[128];
    while (s_total_checkpoints < MAX_CHECKPOINTS && f_gets(line, sizeof(line), &fil) != NULL) {
        line[strcspn(line, "\r\n")] = '\0';
        if (line[0] == '\0') {
            continue;
        }

        char *cols[9] = {0};
        split_csv(line, cols, 9);

        if (!cols[1] || !cols[3] || !cols[5] || !cols[8]) {
            continue;
        }

        char *p = cols[1];
        while (*p == ' ' || *p == '\t') {
            p++;
        }
        if (!isdigit((unsigned char)*p) && *p != '-' && *p != '+' && *p != '.') {
            continue;
        }

        Checkpoint *cp = &s_checkpoints[s_total_checkpoints];
        cp->a = strtof(cols[1], NULL);
        cp->b = strtof(cols[3], NULL);
        cp->c = strtof(cols[5], NULL);
        cp->exp_time = (uint32_t)strtoul(cols[8], NULL, 10);

        s_total_checkpoints++;
    }

    f_close(&fil);
    printf("Loaded %lu checkpoints from %s\r\n", (unsigned long)s_total_checkpoints, path);
    return FR_OK;
}

void checkpoint_math(double lat, double lon, uint32_t elapsed_ms) {
    if (s_current_cp >= s_total_checkpoints) {
        return;
    }
    uint32_t elapsed_s = elapsed_ms / 1000.0;

    size_t max_idx = (s_current_cp + 1 < s_total_checkpoints)
                         ? (s_current_cp + 1)
                         : s_current_cp;

    for (size_t i = s_current_cp; i <= max_idx; i++) {
        const Checkpoint *cp = &s_checkpoints[i];
        double lat_u = lat * 1e6;
        double lon_u = lon * 1e6;

        if (cp->a * lat + cp->b * lon > cp->c) {
            uint32_t diff = (elapsed_s <= cp->exp_time)
                                ? (cp->exp_time - elapsed_s)
                                : (elapsed_s - cp->exp_time);

            printf("\r\n==========\r\nCrossed checkpoint %lu\r\n", (unsigned long)i);
            printf("curr time: %lu ms, expected: %lu ms, diff: %lu ms\r\n",
                   (unsigned long)elapsed_ms,
                   (unsigned long)cp->exp_time,
                   (unsigned long)diff);
            printf("lat: %f, lon: %f, a: %d, b: %d, c: %d\r\n",
                   lat, lon, cp->a, cp->b, cp->c);
            s_current_cp = i + 1;
            // printf("lcdUpdateQueue=%p\r\n", (void*)lcdUpdateQueue);
            if (lcdUpdateQueue != NULL) {
                printf("Sending checkpoint update to LCD queue\r\n");
                LCD_Update update = {
                    .type = LCD_UPDATE_CHECKPOINT,
                    .data.checkpoint = {
                        .checkpoint_idx = (uint32_t) s_current_cp,
                        .delta_ms = diff
                    }
                };
            xQueueSendToFront(lcdUpdateQueue, &update, pdMS_TO_TICKS(50));
            }
            break;


        }
    }
}

void reset_checkpoints(void) {
    s_current_cp = 0;
}

size_t get_total_checkpoints(void) {
    return s_total_checkpoints;
}

size_t get_current_checkpoint_index(void) {
    return s_current_cp;
}