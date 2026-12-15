/*==============================================================================
 * [AI] 本文件中的注释由 AI 添加/补充。
 * [AI] 原作者自己写的注释已全部原样保留，没有改动。
 * [AI] 凡以 [AI] 开头的注释均为 AI 添加，方便与你的注释区分。
 *============================================================================*/
#include "key.h"
#include "zf_common_headfile.h"     // [AI] 与 key.h 重复包含无妨，头文件有 #ifndef 保护

// [AI] 存放"刚刚被按下的键值"，由中断里的 key_tick 写入，主循环的 key_GetNum 取走。
// [AI] 取走时清零，所以同一个按键不会连续返回两次，天然实现了"单次触发"。
uint8_t key_num = 0;


//按键初始化
void key_SN74_init(void)
{
    // [AI] gpio_init(引脚, GPI, 默认电平 1, GPI_PULL_UP)：
    // [AI] 配成输入 + 内部上拉。这样按键未按下时读到高电平(1)，
    // [AI] 按下时被拉到地读到低电平(0)，后面的取反逻辑即基于此。
    gpio_init(KEY_A0_PIN, GPI, 1, GPI_PULL_UP);
    gpio_init(KEY_A1_PIN, GPI, 1, GPI_PULL_UP);
    gpio_init(KEY_A2_PIN, GPI, 1, GPI_PULL_UP);
}

//按键扫描，key_init被逐飞库占用了，读取三路电平
uint8_t key_SN74_scan(void)
{
  
    // [AI] 三路各自读一次电平：未按下=1，按下=0。
    uint8_t a0 = gpio_get_level(KEY_A0_PIN);
    uint8_t a1 = gpio_get_level(KEY_A1_PIN);
    uint8_t a2 = gpio_get_level(KEY_A2_PIN);

    // [AI] 关键一步：用 ! 把"按下(0)"翻成 1，再按位拼成 3bit 编码。
    // [AI] 三路都没按时 a0=a1=a2=1，取反后全 0，编码 = 0，正好对应 KEY_NONE。
    uint8_t code = ((!a2) << 2) | ((!a1) << 1) | (!a0);
    
    return code;
}

//计时，防止按键阻塞主程序
void key_tick(){
    // [AI] 本函数放在 1ms 中断里调用，用计数方式做软件去抖与边沿检测，
    // [AI] 从而避免主循环里用 delay 等待按键。
    static uint8_t Count = 0;
    // [AI] Previous=上一次采样值，Current=本次采样值。两者都是 static 以跨调用保持。
    static uint8_t Current,Previous;
    
    Count++;
    
    // [AI] 每 20ms 采样一次：间隔够长，机械抖动（通常几 ms）已经稳定。
    if(Count>=20){
        Count = 0;
        Previous = Current;
        Current = key_SN74_scan();
        // [AI] 边沿检测：上次有键(非0)、这次没键(0)，说明手刚松开，
        // [AI] 于是把 Previous（刚才那个键）锁存下来。
        // [AI] 即"松手触发"，好处是按下期间不会连发，用户能从容操作。
        if(Current == 0 &&Previous != 0){
            key_num = Previous;
        }
    }
}

//返回按键结果，对应key.h的定义
uint8_t key_GetNum(){
    // [AI] 主循环调用。有键则取走并清零（读到即消费）；
    // [AI] 无键返回 0，而 0 就是 KEY_NONE，所以调用方可直接 if(key_val) 判断有没有键。
    uint8_t Temp;
    if(key_num){
         Temp = key_num;
         key_num = 0;
         return Temp;    
    }
    return  0;
}
