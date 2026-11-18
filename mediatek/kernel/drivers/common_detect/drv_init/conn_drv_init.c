
#ifdef DFT_TAG
#undef DFT_TAG
#endif
#define DFT_TAG         "[WCN-MOD-INIT]"

#include "wmt_detect.h"
#include "conn_drv_init.h"
#include "common_drv_init.h"
#include "fm_drv_init.h"
#include "wlan_drv_init.h"
#include "bluetooth_drv_init.h"
#include "gps_drv_init.h"





int do_connectivity_driver_init(int chip_id)
{
	int i_ret = 0;
	int tmp_ret = 0;
	int defer_wlan = 0;

	/* B8000: bit31 = 只做 common/BT/GPS/FM，wlan 由
	 * COMBO_IOCTL_DO_WLAN_INIT 在 BT patch 之后单独初始化。 */
	if ((unsigned int)chip_id & 0x80000000u) {
		defer_wlan = 1;
		chip_id &= 0x7fffffff;
	}

	tmp_ret = do_common_drv_init(chip_id);
	i_ret += tmp_ret;
	if (tmp_ret)
	{
		/* B8000: 常见部分可能只是某个可选子模块失败（例如 STP-UART），
		 * 不能因此放弃 WLAN/BT 等其余模块的初始化。 */
		WMT_DETECT_ERR_FUNC("do common driver init returned %d, continue anyway\n", tmp_ret);
	}
	
	tmp_ret = do_bluetooth_drv_init(chip_id);
	i_ret += tmp_ret;
	if (tmp_ret)
	{
		WMT_DETECT_ERR_FUNC("do common driver init failed, ret:%d\n", tmp_ret);
	}
		
	tmp_ret = do_gps_drv_init(chip_id);
	i_ret += tmp_ret;
	if (tmp_ret)
	{
		WMT_DETECT_ERR_FUNC("do common driver init failed, ret:%d\n", tmp_ret);
	}
			

	tmp_ret = do_fm_drv_init(chip_id);
	i_ret += tmp_ret;
	if (tmp_ret)
	{
		WMT_DETECT_ERR_FUNC("do fm module init failed, ret:%d\n", tmp_ret);
	}

	if (!defer_wlan) {
		tmp_ret = do_wlan_drv_init(chip_id);
		i_ret += tmp_ret;
		if (tmp_ret)
		{
			WMT_DETECT_ERR_FUNC("do wlan module init failed, ret:%d\n", tmp_ret);
		}
	} else {
		WMT_DETECT_INFO_FUNC("wlan init deferred (bit31)\n");
	}
	
	return i_ret;
	
}

