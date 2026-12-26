#ifndef ENCCAL_TASK_H
#define ENCCAL_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

//MT6835 Rev1.3 第 9.2 节的客户端自校准
//MODE=1 时上电自动启动开环电机，确认实测转速持续位于选定区间后拉高 PB7 CAL_EN
//芯片完成至少 64 圈的校准并自动保存参数，成功后继续保持供电 7 s
// 完成后需断电重启，并把 MODE 改回 0 重新烧录正常固件

#ifndef ENC_CAL_MODE
#define ENC_CAL_MODE 0 //本板已完成首次校准，正常运行使用 0
#endif

#define ENC_CAL_FORCE 0 // FORCE 只控制本次上电已经显示 DONE 时是否重做

#define ENC_CAL_FREQ_CODE  6U      //0x00E[6:4]，50 <= 机械转速 < 100 rpm 
#define ENC_CAL_MOTOR_HZ   13.8f   //电频率，11 极对时约 75 rpm
#define ENC_CAL_SPINUP_MS  8000U   //起转、加速及稳定观察时间
#define ENC_CAL_TIMEOUT_MS 240000U //从拉高 CAL_EN 开始计算

void EncCal_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif // ENCCAL_TASK_H
