#include <assert.h>
#include "control.h"
#include "common_var.h"
#include "ring_vision.h"

static void exercise(int side, uint32_t start)
{
    ring_state_t s = {0};
    /* cam_err 给成"打角已经把主线甩到另一侧"的值（左环 → 正，右环 → 负），
     * 这样走的是 v8 的正常收手分支，而不是 rturn 兜底 */
    ring_frame_t frame = {.evidence=side,.tracked=2,.left=70,.right=118,
                          .near_left=70,.near_right=118,
                          .cam_err = -60.0f * (float)side};
    control_state_t st;
    int saw_turn=0, saw_loop=0, saw_exit=0, saw_cool=0;
    control_init(&st);
    for (unsigned ms=0; ms<=3200; ms+=5) {
        int fresh = ms%20 == 0;
        if (ms >= 1600) frame.left = frame.right = -1;   /* 到出口：内边线消失 */
        ring_tick(&s, start+ms, 1, fresh, &frame);
        control_input_t in = {0};
        in.updated = fresh;
        in.valid = 1;
        in.lane_status = LANE_LONG_STRAIGHT;
        ring_apply(&in,&s,&frame);
        control_output_t out = control_update(&st,&g_control_params,&in,.005f);
        if (ms < 100) assert(s.phase==R_CONFIRM && !in.circle_bias);
        /* 相位驱动的断言：以后调 rconf/rturn/rloop 都不会让这个测试变脆 */
        switch (s.phase) {
        case R_TURN_IN:
            saw_turn = 1;
            assert(side*in.circle_bias > 0);              /* 打角朝环岛那一侧 */
            assert(out.speed <= ring_params.speed + 1e-4f);/* 打角时限速 */
            assert(side*(out.wheel_l-out.wheel_r) > 0);   /* 差速方向正确 */
            break;
        case R_LOOP:
            saw_loop = 1;
            /* 环内贴内边线：cam_err = x-94-side*roff（x=70 → side*cam_err=18），
             * 有内边线时不许再用开环打角 */
            if (in.valid && frame.near_left >= 0 && frame.near_right >= 0 &&
                !frame.straight && frame.left >= 0) {
                assert(!in.circle_bias);
                assert(side*in.cam_err == 18);
            }
            break;
        case R_EXIT:     saw_exit = 1; break;
        case R_COOLDOWN: saw_cool = 1; break;
        default: break;
        }
        if (ms==2000) frame.evidence=0;
    }
    assert(saw_turn && saw_loop && saw_exit && saw_cool);
    assert(s.phase==R_IDLE && !s.faults && !ring_mode);
}
static void test_entrance_geometry(void)
{
    int center[120];
    for (int y = 0; y < 120; ++y) center[y] = -1;
    const int arm[5] = {-1, 64, 70, 76, 82};
    for (int y = 96; y >= 36; y -= 4) center[y] = 94;
    int stem = ring_stem_continues(center, 36, 96, 4, 94, arm);
    assert(stem);
    assert(ring_entrance_side(-1, stem, 0) == -1);
    assert(ring_entrance_side(1, stem, 0) == 1);
    assert(ring_entrance_side(1, stem, 1) == 0);

    /* An elbow can expose arc-like samples but ends the forward stem. */
    assert(!ring_stem_continues(center, 60, 96, 4, 94, arm));
    center[52] = 60;
    center[48] = -1;
    assert(!ring_stem_continues(center, 44, 96, 4, 94, arm));
    assert(ring_entrance_side(-1, 0, 0) == 0);
}

int main(void)
{
    test_entrance_geometry();
    assert(ring_vision_side(2, 3, 0, 1) == 1);
    assert(ring_vision_side(3, 2, 1, 0) == -1);
    assert(ring_vision_side(4, 3, 1, 1) == 0);
    ring_state_t interrupted = {0};
    ring_frame_t candidate = {.evidence = -1, .tracked = 2};
    ring_tick(&interrupted, 0, 1, 1, &candidate);
    ring_tick(&interrupted, 25, 1, 1, &candidate);
    assert(interrupted.phase == R_CONFIRM);
    /* 允许丢 2 帧（入口处车头一晃、阈值临界就会闪断），第 3 帧还丢才撤销 */
    candidate.evidence = 0;
    ring_tick(&interrupted, 50, 1, 1, &candidate);
    assert(interrupted.phase == R_CONFIRM && interrupted.miss == 1);
    ring_tick(&interrupted, 75, 1, 1, &candidate);
    assert(interrupted.phase == R_CONFIRM && interrupted.miss == 2);
    ring_tick(&interrupted, 100, 1, 1, &candidate);
    assert(interrupted.phase == R_IDLE &&
           interrupted.reason == R_REASON_EVIDENCE_GAP);
    /* M0：确认阶段的失败也要留下来（否则屏幕上永远是 RS0） */
    assert(interrupted.last_reason == R_REASON_EVIDENCE_GAP &&
           interrupted.conf_fail == 1);
    exercise(-1,0);
    exercise(1,UINT32_MAX-200);
    /* 直道上持续给同向证据：不因为 straight 撤销入环，但也别傻跑完整个环岛相。
     * v9 起"环内一直是直道/一直看不到内边线"算假环（NOT_RING），直接撤销回待机。 */
    ring_state_t s={0};
    ring_frame_t f={.evidence=-1,.tracked=2,.left=70,.right=118,
                    .near_left=70,.near_right=118,.straight=1};
    uint32_t t=0;
    int guard;
    for (guard=0; guard<400 && s.faults==0; ++guard, t+=20)
        ring_tick(&s,t,1,1,&f);
    assert(s.phase==R_IDLE && s.faults==1 && s.reason==R_REASON_NOT_RING);
    f.evidence=0;
    for (guard=0; guard<100 && s.phase!=R_IDLE; ++guard, t+=20)
        ring_tick(&s,t,1,1,&f);
    assert(s.phase==R_IDLE && !ring_mode);

    /* 打角一开始有线、后面甩丢了（实车 277/278 就是这样）：仍然要进环内。
     * 只有"整段 400ms 一帧线都没有"才撤销。 */
    {
        ring_state_t s2={0};
        ring_frame_t f2={.evidence=-1,.tracked=2,.left=70,.right=118,
                         .near_left=70,.near_right=118};
        ring_tick(&s2,0,1,1,&f2);          /* 候选 */
        ring_tick(&s2,100,1,1,&f2);        /* 确认 → 入环 */
        assert(s2.phase==R_TURN_IN);
        ring_tick(&s2,120,1,1,&f2);        /* 打角第一帧，还有线 */
        f2.tracked=0;
        f2.evidence=0;
        for (guard=0; guard<20; ++guard) ring_tick(&s2,140+guard*20,1,1,&f2);
        assert(s2.phase==R_LOOP && s2.faults==0);
    }

    /* 入环打角时整条线都丢了：撤销，并锁住等冷却 */
    ring_state_t g={0};
    ring_frame_t h={.evidence=-1,.tracked=2,.left=70,.right=118,
                    .near_left=70,.near_right=118};
    ring_tick(&g,0,1,1,&h);            /* 候选 */
    ring_tick(&g,100,1,1,&h);          /* 100ms 确认完成 → 入环 */
    assert(g.phase==R_TURN_IN);
    h.tracked=0;
    h.evidence=0;
    for (guard=0; guard<40 && g.faults==0; ++guard)
        ring_tick(&g,120+guard*20,1,1,&h);
    assert(g.faults==1 && g.reason==R_REASON_NO_INNER_EDGE && g.blocked);

    /* 冷却：先连续看不到证据才重新武装 */
    h.tracked=2;
    for (guard=0; guard<60; ++guard) ring_tick(&g,2000+guard*20,1,1,&h);
    assert(!g.blocked);
    h.evidence=-1;
    ring_tick(&g,4000,1,1,&h);
    assert(g.phase==R_CONFIRM || g.phase==R_TURN_IN);

    /* 禁用 / 总超时看门狗 */
    ring_params.en=0;
    for (guard=0; guard<10; ++guard) ring_tick(&g,50000+guard*20,1,1,&h);
    assert(g.phase==R_IDLE);
    ring_params.en=1;
    ring_tick(&g,60000,1,1,&h);
    ring_tick(&g,67000,1,1,&h);
    assert(g.phase==R_IDLE && g.reason==R_REASON_TOTAL_TIMEOUT && g.blocked);

    /* M0：整段走完要在 ring_log 里留下一条（屏幕"环岛层"读的就是它）。
     * 一趟跑好几个环岛时，每条都占一格，所以条数/时长/门位必须对得上。 */
    {
        ring_state_t s3={0};
        ring_frame_t f3={.evidence=-1,.tracked=2,.left=70,.right=118,
                         .near_left=70,.near_right=118,.dbg=0x50,
                         .gate_pass=3,.lane=LANE_LEFT_TURN,
                         .cam_err=60.0f};     /* 左环：已经甩过去 > rdone */
        ring_log_reset(5000);
        assert(ring_log_n==0 && ring_log_total==0);
        ring_tick(&s3,5000,1,1,&f3);           /* 候选 */
        ring_tick(&s3,5100,1,1,&f3);           /* 确认完成 → 打角 */
        assert(s3.phase==R_TURN_IN);
        uint32_t t3;
        for (guard=0, t3=5120; guard<300 && s3.phase!=R_IDLE; ++guard, t3+=20) {
            if (t3 >= 6600) {                  /* 到出口：整行没线 */
                f3.left = f3.right = -1;
                f3.near_left = f3.near_right = -1;
            }
            ring_tick(&s3,t3,1,1,&f3);
        }
        assert(s3.phase==R_IDLE);
        assert(ring_log_n==1 && ring_log_total==1);
        assert(ring_log[0].side==-1);
        assert(ring_log[0].max_phase==R_COOLDOWN);   /* 六相都走完了 */
        assert(ring_log[0].t_conf==100);             /* 候选→确认 = 100ms */
        assert(ring_log[0].t_turn>=150);             /* 打角至少 RING_TURN_MIN_MS */
        assert(ring_log[0].t_loop>=1100);            /* 环内至少 rloop */
        assert(ring_log[0].t_exit>=300);
        assert(ring_log[0].t_total>=2700);
        assert(ring_log[0].gates==0x50);             /* 入口门位快照 */
        assert(ring_log[0].ev_frames>=2);            /* 候选帧（含锁存） */
        assert(ring_log[0].reason==R_REASON_NONE);   /* 正常走完，不是撤销 */
        assert(s3.turn_seen==ring_log[0].t_turn && s3.loop_seen==ring_log[0].t_loop);
        assert(ring_log[0].t_turn >= (uint16_t)ring_params.turn_min_ms);
        /* v7 诊断字段：误触发看 P/LS，第一个顶点看 B/EM/TS */
        assert(ring_log[0].pass_max==3);             /* 连续过门帧数 */
        assert(ring_log[0].lane==LANE_LEFT_TURN);    /* 触发那一帧的路段 */
        assert(ring_log[0].t_start==0);              /* 起跑后 0ms 认到 */
        assert(ring_log[0].fallback>0);              /* 环内确实走了丢线兜底 */
        assert(s3.pass_max==3);                      /* 本趟最长连续过门 */
        /* 入口门槛 rentryn：只有"连续过门帧数 >= rentryn"时 camera 才发布候选
         *（锁存逻辑在 camera.c，这里按它的行为喂帧）。顺带验证 P 的累计。 */
        ring_log_reset(8000);
        ring_state_t s4={0};
        ring_frame_t f4={.evidence=0,.tracked=2,.left=70,.right=118,
                         .near_left=70,.near_right=118};
        ring_params.entry_n = 3;
        f4.gate_pass = 1;
        ring_tick(&s4,8000,1,1,&f4);
        assert(s4.phase==R_IDLE && ring_log_total==0);
        f4.gate_pass = 2;
        ring_tick(&s4,8020,1,1,&f4);
        assert(s4.phase==R_IDLE && ring_log_total==0);
        f4.gate_pass = 3;
        f4.evidence = -1;                            /* 第 3 帧才够门槛 → 有候选 */
        ring_tick(&s4,8040,1,1,&f4);
        assert(s4.phase==R_CONFIRM);
        assert(s4.pass_max==3);                      /* P 记到了连续 3 帧 */
        ring_params.entry_n = 1;
    }

    /* v8：打角收手判据 —— 老代码在入口恒成立"接住内边线"，实车每次都是
     * 150ms 就收手（屏幕上 T150），车头只偏十几度，进不去环。 */
    ring_params.turn_min_ms = 250;
    ring_params.turn_ms     = 400;
    ring_params.done_px     = 45.0f;
    {
        /* ① 线一直在、但 cam_err 没被甩过去：必须打满 rturn(400ms) 才进环内 */
        ring_state_t s5={0};
        ring_frame_t f5={.evidence=-1,.tracked=2,.left=70,.right=118,
                         .near_left=70,.near_right=118};   /* cam_err = 0 */
        int t5;
        ring_tick(&s5,0,1,1,&f5);
        ring_tick(&s5,100,1,1,&f5);
        assert(s5.phase==R_TURN_IN);
        for (t5=120; t5<700 && s5.phase==R_TURN_IN; t5+=20)
            ring_tick(&s5,(uint32_t)t5,1,1,&f5);
        assert(s5.phase==R_LOOP);
        assert(s5.turn_seen>=350 && s5.turn_seen<=450);   /* ≈400ms，不再是 150 */
    }
    {
        /* ② cam_err 翻过 rdone：可以提前收手，但不早于 rtmin(250ms) */
        ring_state_t s6={0};
        ring_frame_t f6={.evidence=-1,.tracked=2,.left=70,.right=118,
                         .near_left=70,.near_right=118,.cam_err=60.0f};
        int t6;
        ring_tick(&s6,0,1,1,&f6);
        ring_tick(&s6,100,1,1,&f6);
        assert(s6.phase==R_TURN_IN);
        for (t6=120; t6<600 && s6.phase==R_TURN_IN; t6+=20)
            ring_tick(&s6,(uint32_t)t6,1,1,&f6);
        assert(s6.phase==R_LOOP);
        assert(s6.turn_seen>=250 && s6.turn_seen<350);    /* ≈260ms */
    }
    {
        /* ③ 右环：cam_err 必须是负方向才算转过去（符号不能反） */
        ring_state_t s7={0};
        ring_frame_t f7={.evidence=1,.tracked=2,.left=70,.right=118,
                         .near_left=70,.near_right=118,.cam_err=60.0f}; /* 正 → 对右环是错方向 */
        int t7;
        ring_tick(&s7,0,1,1,&f7);
        ring_tick(&s7,100,1,1,&f7);
        assert(s7.phase==R_TURN_IN);
        for (t7=120; t7<700 && s7.phase==R_TURN_IN; t7+=20)
            ring_tick(&s7,(uint32_t)t7,1,1,&f7);
        assert(s7.turn_seen>=350);                        /* 走 rturn 兜底 */
    }

    /* v9：假环判定 —— 进了环内却几乎一直看不到内边线（全程开环兜底），
     * 说明根本没进环，必须尽早撤销，而不是傻跑完 6 个相位。
     * 注意 corner_row 要给"短线"（大数）：真出环时主线会顶到远端（小），
     * v10 的视觉出环判据就是靠这个区分的。 */
    {
        ring_state_t s8={0};
        ring_frame_t f8={.evidence=-1,.tracked=2,.left=70,.right=118,
                         .near_left=70,.near_right=118,.cam_err=60.0f,
                         .corner_row=70};
        int t8;
        ring_tick(&s8,0,1,1,&f8);
        ring_tick(&s8,100,1,1,&f8);
        assert(s8.phase==R_TURN_IN);
        for (t8=120; t8<900 && s8.phase==R_TURN_IN; t8+=20)
            ring_tick(&s8,(uint32_t)t8,1,1,&f8);
        assert(s8.phase==R_LOOP);
        f8.near_left = f8.near_right = -1;    /* 整行没线：只有兜底 */
        f8.left = f8.right = -1;
        for (; t8<2500 && s8.phase==R_LOOP; t8+=20)
            ring_tick(&s8,(uint32_t)t8,1,1,&f8);
        assert(s8.faults==1 && s8.reason==R_REASON_NOT_RING && s8.blocked);
        assert(s8.loop_fb > 0 && s8.loop_fb >= s8.loop_frames);
    }

    /* v10：出环判据必须是视觉的 —— 顶点丢内边线时不许出环（主线还短），
     * 只有"内边线没了 + 主线重新顶到远端"连续 rexn 帧才算真的出去了。 */
    {
        ring_state_t s9={0};
        ring_frame_t f9={.evidence=-1,.tracked=2,.left=70,.right=118,
                         .near_left=70,.near_right=118,.cam_err=60.0f};
        int t9, i;
        int save_np = ring_params.notring_pct;
        ring_params.exit_vision = 1;
        ring_params.exit_n = 4;
        ring_params.exit_min_ms = 500;
        ring_params.exit_row = 45;
        ring_params.notring_pct = 0;          /* 先关掉假环判定，单独看出环 */
        ring_tick(&s9,0,1,1,&f9);
        ring_tick(&s9,100,1,1,&f9);
        assert(s9.phase==R_TURN_IN);
        for (t9=120; t9<900 && s9.phase==R_TURN_IN; t9+=20)
            ring_tick(&s9,(uint32_t)t9,1,1,&f9);
        assert(s9.phase==R_LOOP);
        /* ① 顶点型丢线：远端内边线没了，但主线短(corner_row 大) → 不许出环。
         *    走 30 帧(≈600ms)：已过 exit_min_ms(500) 但还不到老 floor(loop_ms=1100) */
        f9.left = -1;
        f9.corner_row = 70;
        for (i=0; i<30; ++i, t9+=20) ring_tick(&s9,(uint32_t)t9,1,1,&f9);
        assert(s9.phase==R_LOOP);
        /* ② 出口型：主线重新顶到远端 → 连续 4 帧就出环，与 loop_ms 无关 */
        f9.corner_row = 30;
        for (i=0; i<10 && s9.phase==R_LOOP; ++i, t9+=20)
            ring_tick(&s9,(uint32_t)t9,1,1,&f9);
        assert(s9.phase==R_EXIT);
        assert(s9.loop_seen < (uint16_t)ring_params.loop_ms);   /* 比老 floor 更早 */
        ring_params.notring_pct = save_np;
    }

    /* v11：环内"纯视觉"模式 —— 线断了不再给固定开环角，而是把这一帧标成
     * "看不见"，让 control_update 保持上一次转角（按 lost_hold 衰减）。 */
    {
        ring_state_t sa={0};
        control_input_t ia={0};
        ring_frame_t fa={.evidence=-1,.tracked=2,.left=70,.right=118,
                         .near_left=70,.near_right=118};
        sa.phase = R_LOOP;
        sa.side  = -1;
        ring_params.loop_mode = 1;

        /* ① 看得见内边线：只用视觉误差，不给开环角 */
        ia.valid = 1;
        ring_apply(&ia,&sa,&fa);
        assert(!ia.circle_bias);
        assert(ia.cam_err == -18.0f);          /* 70 - 94 - (-1)*6 */
        assert(ia.valid);

        /* ② 看不见内边线：标成"看不见"，control 去保持上一次转角 */
        fa.near_left = fa.near_right = -1;
        fa.left = fa.right = -1;
        ia.valid = 1;
        ia.circle_bias = 0.0f;
        ring_apply(&ia,&sa,&fa);
        assert(!ia.circle_bias);
        assert(!ia.valid);

        /* ③ 现场回退：rloopm=0 还是老的开环兜底角 */
        ring_params.loop_mode = 0;
        ia.valid = 1;
        ia.circle_bias = 0.0f;
        ring_apply(&ia,&sa,&fa);
        assert(ia.circle_bias != 0.0f);
        ring_params.loop_mode = 1;
    }

    /* v9：入口"近似命中"统计（给"某个环岛连候选都没有"用） */
    {
        ring_log_reset(0);
        ring_note_gates(0);                                  /* 全过：不算 */
        ring_note_gates(R_GATE_ARC);                         /* 没看出弧：不算 */
        ring_note_gates(R_GATE_ARC | R_GATE_FAR);            /* 弧没看出来：不算 */
        ring_note_gates(R_GATE_FAR);                         /* 差一道：算，bit4 */
        ring_note_gates(R_GATE_ERR | R_GATE_FEW);            /* 差两道：算，bit5+bit2 */
        ring_note_gates(R_GATE_FAR|R_GATE_ERR|R_GATE_FEW);   /* 差三道：不算 */
        assert(ring_nm_total==2);
        assert(ring_nm_bit[4]==1 && ring_nm_bit[5]==1 && ring_nm_bit[2]==1);
        assert(ring_nm_bit[0]==0 && ring_nm_bit[1]==0 && ring_nm_bit[6]==0);
        ring_log_reset(0);                                   /* 清回干净状态 */
        assert(ring_nm_total==0 && ring_nm_bit[4]==0);
    }
    return 0;
}
