#ifndef SENSOR_INPUT_H
#define SENSOR_INPUT_H
#include <stdbool.h>
#include <stdint.h>
#define SENSOR_OFFSET_SAMPLE_COUNT 512u /**< 一次候选批次的完整连续帧数，非校准可信度阈值。 */

typedef struct {
    uint32_t accepted_count; /**< 已计入完整帧0..512，满批冻结。 */
    uint32_t sum_u_count;    /**< U累计原始count，最大512*4095，不使用浮点或长循环。 */
    uint32_t sum_v_count;    /**< V累计count。 */
    uint16_t minimum_u_count;/**< 本批U最小count；accepted_count=0时无物理含义。 */
    uint16_t maximum_u_count;/**< 本批U最大count。 */
    uint16_t minimum_v_count;/**< 本批V最小count。 */
    uint16_t maximum_v_count;/**< 本批V最大count。 */
} sensor_offset_t;

/* 累计已校验连续性的 ADC 帧；输入无效或满批时保留原统计。 */
bool sensor_offset_add(sensor_offset_t *offset, uint16_t raw_u, uint16_t raw_v);
#endif
