#include "frame_loader.h"
#include <stdio.h>

int load_frame_bin(const char *path, uint8_t img[MT9V03X_H][MT9V03X_W])
{
    FILE *f = fopen(path, "rb");
    if (!f) return 0;
    size_t need = (size_t)MT9V03X_W * MT9V03X_H;
    size_t got = fread(img, 1, need, f);
    fclose(f);
    return got == need;
}
