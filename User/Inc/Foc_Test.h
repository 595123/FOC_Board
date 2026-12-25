#ifndef FOC_TEST_H
#define FOC_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

// 闭环试验运行器与报告层共用的结束原因；仅供 C 分支判断，不作为串口协议值。
typedef enum
{
  FOC_TEST_RESULT_OK,
  FOC_TEST_RESULT_CANCELLED,
  FOC_TEST_RESULT_START_FAILED,
  FOC_TEST_RESULT_ENCODER_FAILED,
  FOC_TEST_RESULT_OVERSPEED,
  FOC_TEST_RESULT_WRONG_DIRECTION,
  FOC_TEST_RESULT_TIMING,
  FOC_TEST_RESULT_PROTECTION
} Foc_Test_Result_t;

#ifdef __cplusplus
}
#endif

#endif // FOC_TEST_H
