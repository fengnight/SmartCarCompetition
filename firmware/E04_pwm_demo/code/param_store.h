#ifndef PARAM_STORE_H
#define PARAM_STORE_H

/* ============================================================
 * param_store.h —— 在线调参 + 自动保存到 Flash
 * ------------------------------------------------------------
 * 解决的问题：
 *   以前调参只能改 control.c / params.c 再重新编译烧录；屏幕上能调几个，
 *   但一断电就回到编译时的默认值。现在：
 *
 *   1) 一张参数表（s_desc）统管「控制参数 + 视觉参数」，
 *      屏幕调参、蓝牙调参、Flash 存取都走这一张表，加参数只改一处。
 *   2) 发车前保存：平时改参数只进 RAM，屏幕底部亮一个 * 标记；
 *      下次按 M 发车（倒计时到点、使能电机之前）才写一次 Flash。
 *      一整趟只擦写一次 —— Flash 经不起原来那种定时反复擦写。
 *   3) 上电自动读回：Flash 里有合法记录就覆盖编译默认值；
 *      记录坏了/没写过 → 用编译默认值（不会把车搞到跑不起来）。
 *
 * Flash 位置：0x0803F000（256KB 的最后一页 4KB），记录带 magic + 版本 + CRC16。
 * 写 Flash 只在「车没使能」时做，避免 5ms 控制中断被擦写拖住。
 *
 * 蓝牙命令（ASCII，必须带回车 \n，详见 docs/11_在线调参与自动保存.md）：
 *   ?            读出全部参数
 *   P<名字>=<值>  在线改一个，例如  Pkp=0.021
 *   S            立刻存 Flash
 *   L            从 Flash 重新读
 *   R            恢复编译默认值（并写回 Flash）
 * ============================================================ */

#include "zf_common_typedef.h"

typedef struct {
    const char *name;       /* 名字（<=8 字符），屏幕和蓝牙都用它 */
    void       *addr;       /* 指向真正的变量（float 或 int） */
    uint8       is_int;     /* 1 = 变量是 int，0 = float */
    float       def;        /* 编译时的默认值（上电时从变量抓，不用手写） */
    float       min, max;   /* 上下限，超出会被夹住 */
    float       step_lo;    /* 小步（L/R 键） */
    float       step_hi;    /* 大步（A/B 键） */
    uint8       dot;        /* 显示几位小数 */
} param_desc_t;

void  param_store_init(void);      /* 上电：抓默认值 + 从 Flash 读回 */
void  param_store_task(void);      /* 主循环：服务蓝牙命令行和停车自动保存 */

int   param_store_count(void);
const param_desc_t *param_store_at(int i);
float param_store_value(int i);
int   param_store_set(int i, float v);   /* 1=改了 0=没变 -1=越界索引 */

int   param_store_save(void);      /* 立刻写 Flash，0=成功 */
int   param_store_flush(void);     /* 发车前调用：有改动才写（0=已存/无需存） */
int   param_store_load(void);      /* 从 Flash 读，0=成功 */
void  param_store_defaults(void);  /* 恢复编译默认值 */

int   param_store_dirty(void);     /* 1 = 有改动还没存进 Flash */

void  param_store_dump(void);      /* 把全部参数按 @P 行打印出来 */
int   param_store_name_to_index(const char *name);

/* 蓝牙命令行：逐字节喂进来，返回 1 表示这个字节属于命令行 */
void  param_store_command(const char *line);   /* 执行一整行命令 */
int   param_store_line_feed(uint8 ch);
void  param_store_line_idle(void); /* 半截命令超时丢弃 */

#endif /* PARAM_STORE_H */
