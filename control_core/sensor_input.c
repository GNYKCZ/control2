#include "sensor_input.h"
#include <stddef.h>

bool sensor_offset_add(sensor_offset_t *offset, uint16_t raw_u, uint16_t raw_v)
{
    if (offset == NULL || raw_u > 4095u || raw_v > 4095u
        || offset->accepted_count >= SENSOR_OFFSET_SAMPLE_COUNT
        || offset->sum_u_count > offset->accepted_count * 4095u
        || offset->sum_v_count > offset->accepted_count * 4095u) { return false; }
    sensor_offset_t next = *offset;
    if (next.accepted_count == 0u) {
        next.minimum_u_count = raw_u; next.maximum_u_count = raw_u;
        next.minimum_v_count = raw_v; next.maximum_v_count = raw_v;
    } else {
        if (next.minimum_u_count > next.maximum_u_count || next.maximum_u_count > 4095u
            || next.minimum_v_count > next.maximum_v_count || next.maximum_v_count > 4095u
            || next.sum_u_count < (uint32_t)next.minimum_u_count * next.accepted_count
            || next.sum_u_count > (uint32_t)next.maximum_u_count * next.accepted_count
            || next.sum_v_count < (uint32_t)next.minimum_v_count * next.accepted_count
            || next.sum_v_count > (uint32_t)next.maximum_v_count * next.accepted_count) { return false; }
        if (raw_u < next.minimum_u_count) { next.minimum_u_count = raw_u; }
        if (raw_u > next.maximum_u_count) { next.maximum_u_count = raw_u; }
        if (raw_v < next.minimum_v_count) { next.minimum_v_count = raw_v; }
        if (raw_v > next.maximum_v_count) { next.maximum_v_count = raw_v; }
    }
    next.accepted_count++; next.sum_u_count += raw_u; next.sum_v_count += raw_v;
    *offset = next;
    return true;
}
