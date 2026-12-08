#ifndef CHECKPOINTS_H
#define CHECKPOINTS_H

#include "ff.h"
#include <stddef.h>
#include <stdint.h>

FRESULT load_checkpoints(const char *path);
void checkpoint_math(double lat, double lon, uint32_t elapsed_ms);
void reset_checkpoints(void);

size_t get_total_checkpoints(void);
size_t get_current_checkpoint_index(void);

#endif // CHECKPOINTS_H