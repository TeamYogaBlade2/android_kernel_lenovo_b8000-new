/*
 * dfo_stub.c -- dfo_query() for the DFO subsystem this tree references but
 * does not ship.
 *
 * ccci_dfo.c calls dfo_query() to let the bootloader's DFO tag override modem
 * settings; nothing else defines it.  Returning -1 means "no DFO value", so
 * every caller keeps its compiled-in default -- which is exactly the behaviour
 * of a build without DFO.
 *
 * Note: dfo_boot_default itself is NOT defined here.  The build generates
 * out/target/product/<project>/obj/KERNEL_OBJ/include/mach/dfo_boot_default.h,
 * which contains the table definition, and mtk_ccci_helper.c includes it.
 */
#include <linux/types.h>

int dfo_query(const char *s, unsigned long *v)
{
	return -1;
}
EXPORT_SYMBOL(dfo_query);
