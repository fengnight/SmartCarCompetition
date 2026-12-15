#ifndef FRAME_LOADER_H
#define FRAME_LOADER_H

#include <stdint.h>
#include "platform.h"

/* 从 .bin 文件读一帧 188x120 灰度图（每像素 1 字节，逐行存放） */
int load_frame_bin(const char *path, uint8_t img[MT9V03X_H][MT9V03X_W]);

#endif /* FRAME_LOADER_H */
