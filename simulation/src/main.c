/* ============================================================
 * main.c —— 视觉循迹小车 · 电脑仿真主程序
 * ------------------------------------------------------------
 * 两个模式：
 *   track  : 用赛道几何 + 车模，让小车“真的跑起来”，
 *            打印/保存 位置、速度、舵量、误差 等变量。
 *   vision : 把 63 张真实赛道图片逐帧喂给视觉算法，
 *            打印/保存 视觉算出来的误差和路段。
 *   all    : 两个都跑（默认）。
 *
 * 用法示例：
 *   sim.exe --mode all
 *   sim.exe --mode track --seconds 20 --csv track.csv
 *   sim.exe --mode vision --frames 63 --lut --csv vision.csv
 * ============================================================ */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#ifdef _WIN32
#include <windows.h>
static double now_ms(void)
{
    static LARGE_INTEGER freq;
    LARGE_INTEGER c;
    if (freq.QuadPart == 0) QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&c);
    return 1000.0 * (double)c.QuadPart / (double)freq.QuadPart;
}
#else
static double now_ms(void) { return (double)clock() * 1000.0 / CLOCKS_PER_SEC; }
#endif

#include "camera.h"
#include "control.h"
static ring_state_t replay_ring;
static fork_state_t replay_fork;
#include "car_model.h"
#include "track.h"
#include "vision_port.h"
#include "frame_loader.h"

/* 逆透视模式切换（1=精确指针表，0=实车同款LUT） */
void ipm_set_exact(int exact);

static const char *lane_name(int s)
{
    switch (s) {
        case LANE_LONG_STRAIGHT: return "LONG_STRAIGHT";
        case LANE_SHORT:         return "SHORT";
        case LANE_LEFT_TURN:     return "LEFT_TURN";
        case LANE_RIGHT_TURN:    return "RIGHT_TURN";
        case LANE_Z_CURVE:       return "Z_CURVE";
        case LANE_CROSS:         return "CROSS";
        case LANE_CIRCLE:        return "CIRCLE";
        case LANE_ZEBRA:         return "ZEBRA";
        case LANE_END_LANE:      return "END_LANE";
        case LANE_LOST:          return "LOST";
        default:                 return "UNKNOWN";
    }
}

/* ---------- 由赛道曲率“假装”视觉的路段分类 ---------- */
static int sim_lane_status(const track_t *t, int idx)
{
    int j = idx + 35;                  /* 往前看 25cm */
    if (j >= t->count) j = t->count - 1;
    float dh = t->pts[j].heading - t->pts[idx].heading;
    while (dh >  3.1415926f) dh -= 6.2831853f;
    while (dh < -3.1415926f) dh += 6.2831853f;
    if (dh >  0.10f) return LANE_LEFT_TURN;
    if (dh < -0.10f) return LANE_RIGHT_TURN;
    return LANE_LONG_STRAIGHT;
}

/* ---------- 模式一：赛道 + 车模 ---------- */
static void run_track(const char *csv_path, float seconds)
{
    track_t track;
    car_state_t car;
    control_state_t cst;
    control_params_t cp = g_control_params;

    track_build_default(&track);
    car_init(&car);
    control_init(&cst);

    printf("\n========== [模式一] 赛道运动仿真 ==========\n");
    printf("赛道总长 %.2f m，仿真 %.1f s，控制周期 5ms，视觉 50Hz\n",
           track.total_len, seconds);
    printf(" t(s)    x(m)    y(m)   yaw(deg)  v(m/s)  steer  cam_err(px)  speed\n");

    FILE *csv = NULL;
    if (csv_path && csv_path[0]) {
        csv = fopen(csv_path, "w");
        if (csv) fprintf(csv, "t,x,y,yaw_deg,v,steer,cam_err,err_f,speed,lane,lat\n");
    }

    const float dt = 0.005f;
    const float vision_dt = 0.02f;
    float t = 0.0f, vision_acc = 0.0f;
    int idx = 0, lane = LANE_UNKNOWN;
    float cam_err = 0.0f;
    float g_last_lateral = 0.0f;
    int valid = 1, lost = 0;
    int vision_updated = 0;

    float max_lat = 0.0f, sum_lat2 = 0.0f;
    int n_lat = 0;
    float print_acc = 0.0f;

    while (t < seconds) {
        /* ---- 视觉每 20ms 更新一次 ---- */
        vision_acc += dt;
        if (vision_acc >= vision_dt) {
            vision_acc = 0.0f;
            idx = track_nearest(&track, car.x, car.y, idx);
            sim_vision_t vis = car_vision(&car, &track, idx);
            cam_err = vis.err_px;
            g_last_lateral = vis.lateral;
            lane = sim_lane_status(&track, idx);
            valid = 1;
            lost = 0;
            vision_updated = 1;

            float al = fabsf(vis.lateral);
            if (al > max_lat) max_lat = al;
            sum_lat2 += vis.lateral * vis.lateral;
            n_lat++;

            /* 跑到赛道终点就结束 */
            if (t > 0.5f && idx >= track.count - 12) {
                printf("已到达赛道终点，仿真提前结束\n");
                break;
            }
        }

        /* ---- 控制 每 5ms 一次 ---- */
        control_input_t in = {0};
        in.cam_err = cam_err;
        in.lane_status = lane;
        in.valid = valid;
        in.lost = lost;
        in.circle_bias = in.ring_cap = 0;
        in.updated = vision_updated;   /* 只有视觉出帧那一拍才算新数据 */
        control_output_t out = control_update(&cst, &cp, &in, dt);
        vision_updated = 0;

        /* ---- 车模 ---- */
        car_step(&car, out.wheel_l, out.wheel_r, dt);

        if (csv) {
            fprintf(csv, "%.3f,%.4f,%.4f,%.2f,%.3f,%.4f,%.2f,%.2f,%.3f,%d,%.4f\n",
                    t, car.x, car.y, car.yaw * 57.2957795f, 0.5f * (car.vl + car.vr),
                    out.steer, cam_err, cst.err_f, out.speed, lane, g_last_lateral);
        }

        print_acc += dt;
        if (print_acc >= 0.5f) {
            print_acc = 0.0f;
            printf("%6.2f %7.3f %7.3f %8.2f %7.3f %7.3f %10.2f %7.3f  %s\n",
                   t, car.x, car.y, car.yaw * 57.2957795f, 0.5f * (car.vl + car.vr),
                   out.steer, cam_err, out.speed, lane_name(lane));
        }
        t += dt;
    }

    if (csv) { fclose(csv); printf("轨迹已保存: %s\n", csv_path); }
    printf("统计: 最大横向偏差 %.3f m, 平均横向偏差 %.3f m, 结束位置 (%.2f, %.2f)\n",
           max_lat, sqrtf(sum_lat2 / (n_lat > 0 ? n_lat : 1)), car.x, car.y);
    track_free(&track);
}

/* ---------- 模式二：真实图片 -> 视觉算法 ---------- */
static void run_frames(const char *frame_dir, int frames, int use_lut, const char *csv_path)
{
    char path[512];
    printf("\n========== [模式二] 视觉算法逐帧仿真 ==========\n");
    printf("图片目录: %s   帧数: %d   逆透视: %s\n",
           frame_dir, frames, use_lut ? "LUT(实车同款)" : "精确指针表");

    ipm_set_exact(use_lut ? 0 : 1);
    vision_init();

    FILE *csv = NULL;
    if (csv_path && csv_path[0]) {
        csv = fopen(csv_path, "w");
        if (csv) fprintf(csv, "frame,cam_err,cam_err1,cam_err2,tracked,lost,lane,lane_name,steer,speed,time_ms,ring_error,ring_phase,fork_phase,fork_side,fork_count\n");
    }

    control_state_t cst;
    control_init(&cst);
    control_params_t cp = g_control_params;

    double sum_abs = 0.0, sum_time = 0.0;
    int ok = 0, bad = 0, lost_cnt = 0;
    int lane_cnt[16] = {0};

    printf("frame  cam_err err1   err2   tracked lost lane            steer  speed  time(ms)\n");

    for (int i = 0; i < frames; i++) {
        snprintf(path, sizeof(path), "%s/%d.bin", frame_dir, i);
        if (!load_frame_bin(path, mt9v03x_image)) {
            printf("  读不到图片: %s\n", path);
            bad++;
            continue;
        }

        double ms0 = now_ms();
        vision_process();
        double ms = now_ms() - ms0;

        int lane = (int)m7_0_data.lane_status;
        if (lane >= 0 && lane < 16) lane_cnt[lane]++;
        if (m7_0_data.lost_lane_flag) lost_cnt++;

        control_input_t in = {0};
        in.cam_err = m7_0_data.cam_err;
        in.lane_status = lane;
        in.valid = !m7_0_data.lost_lane_flag;
        in.lost = m7_0_data.lost_lane_flag != 0;
        if (in.lost) ring_frame.tracked = 0;
        if (!ring_frame.tracked) in.valid = 0;
        elements_tick(&replay_ring, &replay_fork, (uint32_t)i * 20u, 1, 1, &ring_frame);
        ring_apply(&in, &replay_ring, &ring_frame);
        fork_apply(&in, &replay_fork, &ring_frame.fork);
        in.updated = 1;
        control_output_t out = control_update(&cst, &cp, &in, 0.02f);

        printf("%5d %8.2f %6.2f %6.2f %7d %4d %-14s %6.3f %6.3f %8.3f\n",
               i, m7_0_data.cam_err, m7_0_data.cam_err1, m7_0_data.cam_err2,
               tracked_point, m7_0_data.lost_lane_flag,
               lane_name(lane), out.steer, out.speed, ms);

        if (csv) {
            fprintf(csv, "%d,%.2f,%.2f,%.2f,%d,%d,%d,%s,%.4f,%.4f,%.3f,%.4f,%d,%d,%d,%u\n",
                    i, m7_0_data.cam_err, m7_0_data.cam_err1, m7_0_data.cam_err2,
                    tracked_point, m7_0_data.lost_lane_flag, lane, lane_name(lane),
                    out.steer, out.speed, ms, replay_ring.error, (int)replay_ring.phase,
                    replay_fork.phase, replay_fork.side, (unsigned)replay_fork.passes);
        }

        sum_abs += fabs(m7_0_data.cam_err);
        sum_time += ms;
        ok++;
    }

    if (csv) { fclose(csv); printf("视觉结果已保存: %s\n", csv_path); }
    printf("统计: 处理 %d 帧(失败 %d), 平均|cam_err|=%.2f px, 平均耗时 %.3f ms/帧\n",
           ok, bad, ok ? sum_abs / ok : 0.0, ok ? sum_time / ok : 0.0);
    printf("路段统计:");
    for (int i = 0; i < 16; i++)
        if (lane_cnt[i]) printf(" %s=%d", lane_name(i), lane_cnt[i]);
    printf("  丢线帧=%d\n", lost_cnt);
}

int main(int argc, char **argv)
{
    const char *mode = "all";
    const char *frame_dir = "data/frames";
    const char *csv_path = "";
    int frames = 63;
    int use_lut = 0;
    float seconds = 20.0f;

    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--mode") && i + 1 < argc) mode = argv[++i];
        else if (!strcmp(argv[i], "--frames") && i + 1 < argc) frames = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--seconds") && i + 1 < argc) seconds = (float)atof(argv[++i]);
        else if (!strcmp(argv[i], "--csv") && i + 1 < argc) csv_path = argv[++i];
        else if (!strcmp(argv[i], "--frames-dir") && i + 1 < argc) frame_dir = argv[++i];
        else if (!strcmp(argv[i], "--lut")) use_lut = 1;
        else if (!strcmp(argv[i], "--kp") && i + 1 < argc) g_control_params.steer_kp = (float)atof(argv[++i]);
        else if (!strcmp(argv[i], "--kd") && i + 1 < argc) g_control_params.steer_kd = (float)atof(argv[++i]);
        else if (!strcmp(argv[i], "--speed") && i + 1 < argc) g_control_params.base_speed = (float)atof(argv[++i]);
        else if (!strcmp(argv[i], "--turn-speed") && i + 1 < argc) g_control_params.speed_turn = (float)atof(argv[++i]);
        else if (!strcmp(argv[i], "--diff") && i + 1 < argc) g_control_params.diff_gain = (float)atof(argv[++i]);
        else if (!strcmp(argv[i], "--help") || !strcmp(argv[i], "-h")) {
            printf("用法: sim.exe [--mode track|vision|all] [--frames 63] "
                   "[--seconds 20] [--lut] [--csv out.csv]\n");
            return 0;
        }
    }

    printf("视觉循迹小车 · 电脑仿真程序\n");
    printf("提示: 这条程序不接硬件，只打印变量，用来先在电脑上验证代码和调参。\n");

    if (!strcmp(mode, "track") || !strcmp(mode, "all")) {
        const char *pc = (csv_path && csv_path[0]) ? csv_path : "track.csv";
        run_track(pc, seconds);
    }

    if (!strcmp(mode, "vision") || !strcmp(mode, "all")) {
        const char *pvc = (csv_path && csv_path[0] && !strcmp(mode, "vision"))
                          ? csv_path : "vision.csv";
        run_frames(frame_dir, frames, use_lut, pvc);
    }

    printf("\n仿真结束。\n");
    return 0;
}
