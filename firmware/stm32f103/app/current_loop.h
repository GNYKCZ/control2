#ifndef APP_CURRENT_LOOP_H
#define APP_CURRENT_LOOP_H
#include "sample_frame.h"
#include "sensor_input.h"
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
void current_loop_init(void);
/** 首次DEVICE出口：调用者先撤MOE，临界区内只保存整数；Reset清，abort保留。
 * reason命名和detail单位见docs；seq/time未知时为0。 */
void current_loop_device_failure(unsigned reason,uint32_t sequence,uint32_t device_us,uint32_t detail);
bool current_loop_is_ready(void);
void current_loop_begin(uint32_t generation, sensor_offset_t offset);
void current_loop_abort(bool report_idle_fault);
/** 先禁止输出，再冻结本动作第一次实验保护证据；reason1U/2V/3W/4端点/5序号/6位移/7id/8iq/9跟踪。 */
void current_loop_capture_trip(unsigned reason,const motor_sample_t *sample,int32_t detail);
void current_loop_queue(const motor_sample_t *sample);
void current_loop_poll(void);
/** board自然UEV持锁确认后才能采纳临时PI；序号/代次不匹配拒绝。 */
bool current_loop_applied(uint32_t generation,uint32_t sequence,uint32_t event_us);
/** 停机后有限RAM块导出，不占输出IRQ或改变参考。 */
bool current_loop_report_poll(void);
#ifdef __cplusplus
}
#endif
#endif
