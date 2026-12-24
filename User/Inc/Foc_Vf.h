#ifndef FOC_VF_H
#define FOC_VF_H

#ifdef __cplusplus
extern "C" {
#endif

// 普通按键/软件启停使用三相正弦 V/f；参数只影响这条历史拖动路径。
#define OL_FREQ_HZ        5.0f     // 目标电频率 Hz；5 Hz ÷ 11 极对 × 60 ≈ 27.27 rpm
#define OL_V_OFFSET_V      2.0f    // V/f 曲线的电压偏置 V：0 Hz 时的相电压（克服 IR 压降）
#define OL_V_PER_HZ        0.12f   // V/f 斜率 V/Hz：补偿反电动势
#define OL_RAMP_S          2.0f    // 首次从 0 加速到 OL_FREQ_HZ 的时间 s
#define OL_ALIGN_MS      500U      // 对齐时间 ms（把转子吸到已知位置）
#define OL_DIR           (+1.0f)   // 初始转向：+1 / -1，反了改这里

// 旋转中来回换向测试。
#define OL_REV_TEST        0        // 1 = 换向测试；0 = 单向匀速（回到上一版行为）
#define OL_REV_HOLD_S     2.0f      // 每个方向保持多久 s
#define OL_REV_TIME_S     0.2f      // 换向（+F → −F）用时 s；越小越"急"：0.2 很猛，1.0 很温柔

// 普通启动的完整任务上下文流程：板级检查、静止检查、V/f 拖动及停车收尾。
void Foc_Vf_HandleStartRequest(void);

#ifdef __cplusplus
}
#endif

#endif // FOC_VF_H
