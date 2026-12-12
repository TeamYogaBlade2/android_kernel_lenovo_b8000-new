/*
 * dfo_boot.h -- Device Feature Option boot tag.
 *
 * Missing from this tree (and from both Lenovo drops).  Only two things are
 * actually required: the tag_dfo_boot type used as a member of the tag union
 * in arch/arm/include/asm/setup.h, and a shape that matches how the (dead)
 * parsers index it:
 *
 *     tag_name  = dfo_data->name[j];    then strcmp() against a string
 *     tag_value = dfo_data->value[j];
 *
 * so name is a 2-D char array and value is an int array.  Nothing parses it
 * on this tree -- mtkfb_parse_dfo_setting() has no caller -- so the count is
 * a free parameter; 64 matches the other MTK trees.
 */
#ifndef __DFO_BOOT_H
#define __DFO_BOOT_H

#include <linux/types.h>

#define DFO_BOOT_COUNT 64
#define DFO_NAME_LEN   32

typedef struct {
	char name[DFO_BOOT_COUNT][DFO_NAME_LEN];
	int  value[DFO_BOOT_COUNT];
} tag_dfo_boot;

#endif /* __DFO_BOOT_H */
