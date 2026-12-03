#ifndef JOINT_COMP2_H
#define JOINT_COMP2_H
#include "joint_control.h"

/* Shared by the wire decoder and the constant boot configuration. Unsigned
 * bounds reject negative wire values before the conversion to int32_t. */
static inline bool joint_apply_comp2(joint_control *s, uint32_t drop, uint32_t gate,
                                     uint32_t flags, uint32_t magic)
{
    if (magic != JC_COMP2_MAGIC || drop > 3277u || gate > 327680u || (flags & ~1u))
        return false;
    s->comp2 = (jc_comp2){.b_drop_q16 = (int32_t)drop, .vgate_q16 = (int32_t)gate, .flags = flags};
    return true;
}
#endif
