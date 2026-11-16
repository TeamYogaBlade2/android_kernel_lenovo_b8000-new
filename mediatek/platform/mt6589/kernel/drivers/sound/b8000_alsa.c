// SPDX-License-Identifier: GPL-2.0
/*
 * Minimal ALSA playback/capture driver for the Lenovo YOGA Tablet 10
 * B8000-F (MT6589 + MT6320 + SN2145B).
 *
 * Playback is ported from the B8000-H mainline port
 * (kz-creator/lenovo-b8000h-linux, linux-port/drivers/mt6589-audio);
 * capture and the jack routing follow the stock 4.4 MTK HAL
 * (AudioMachineDevice/AudioPlatformDevice analog sequences) and the
 * MT6589 ASoC connection table.
 *
 * Hardware paths:
 *   playback: DL1 (I05/I06) -> PMIC DAC (O03/O04)
 *   capture:  PMIC ADC (I03/I04) -> VUL (O09/O10)
 *
 * Only 48 kHz / S16_LE is supported.  Playback is stereo, capture can be
 * mono or stereo (VUL mono uses the left channel).
 *
 * The DMA buffer is coherent/uncached (SNDRV_DMA_TYPE_DEV) because the
 * AFE reads/writes physical DRAM without snooping the CPU caches; a
 * cacheable buffer produces loud crackle.
 *
 * All register programming that can sleep (pwrap, 40 ms amplifier settle
 * time, ADC power-on delays) runs from hw_params()/hw_free() in process
 * context.  trigger() only flips the AFE DAC/VUL enable bits and the
 * hrtimers, so it is safe in the atomic PCM lock.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/hrtimer.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>

#include <sound/control.h>
#include <sound/core.h>
#include <sound/initval.h>
#include <sound/pcm.h>

#include <mach/mt_gpio.h>
#include <mach/mt_pmic_wrap.h>

#define DRV_NAME		"b8000-mt6589-audio"

#define AFE_PHYS		0x12070000
#define AFE_SIZE		0x1000
#define INFRACFG_PHYS		0x10001000
#define INFRACFG_SIZE		0x1000
#define INFRA_PDN_SET		0x0040
#define INFRA_PDN_CLR		0x0044
#define INFRA_PDN_STA		0x0048
#define INFRA_AUDIO_BIT		BIT(5)

/* AFE registers */
#define AUDIO_AFE_TOP_CON0	0x0000
#define AFE_DAC_CON0		0x0010
#define AFE_DAC_CON1		0x0014
#define AFE_CONN0		0x0020
#define AFE_CONN1		0x0024
#define AFE_CONN2		0x0028
#define AFE_CONN3		0x002c
#define AFE_I2S_CON1		0x0034
#define AFE_I2S_CON2		0x0038
#define AFE_DL1_BASE		0x0040
#define AFE_DL1_CUR		0x0044
#define AFE_DL1_END		0x0048
#define AFE_CONN_24BIT		0x006c
#define AFE_VUL_BASE		0x0080
#define AFE_VUL_END		0x0088
#define AFE_VUL_CUR		0x008c
#define AFE_MEMIF_PBUF_SIZE	0x03d8

#define AFE_ON			BIT(0)
#define DL1_ON			BIT(1)
#define VUL_ON			BIT(3)

/* MT6320 PMIC audio registers, byte addressed through pwrap. */
#define TOP_CKPDN_SET		0x0104
#define TOP_CKPDN_CLR		0x0106
#define AFE_UL_DL_CON0		0x4000
#define AFE_DL_SRC2_CON0_H	0x4002
#define AFE_DL_SRC2_CON0_L	0x4004
#define AFE_DL_SRC2_CON1_H	0x4006
#define AFE_DL_SDM_CON1		0x400c
#define AFE_UL_SRC_CON0_H	0x400e
#define AFE_UL_SRC_CON0_L	0x4010
#define AFE_DL_I2S_CON		0x4012	/* stock playback writes 0x00e1 here */
#define AFE_I2S_FIFO_UL_CFG0	0x4020
#define AFE_I2S_FIFO_DL_CFG0	0x4022
#define ANA_AFE_TOP_CON0	0x4024
#define ANA_AUDIO_TOP_CON0	0x4026
#define AFUNC_AUD_CON0		0x4034
#define AFUNC_AUD_CON2		0x4038

#define AUDDAC_CON0		0x0700
#define AUDBUF_CFG0		0x0702
#define AUDBUF_CFG1		0x0704
#define AUDBUF_CFG2		0x0706
#define IBIASDIST_CFG0		0x070c
#define AUDCLKGEN_CFG0		0x0712
#define AUDLDO_CFG0		0x0714
#define AUDNVREGGLB_CFG0	0x0718
#define AUD_NCP0		0x071a
#define AUDADC_CON0		0x071c
#define AUDADC_CON1		0x071e
#define AUDDIGMI_CON0		0x072c
#define AUDLSBUF_CON0		0x072e
#define ZCD_CON0		0x0738
#define ZCD_CON2		0x073c
#define ZCD_CON5		0x0742
#define NCP_CLKDIV_CON0		0x0744
#define NCP_CLKDIV_CON1		0x0746
#define AUDPREAMPGAIN_CON0	0x0736

/* SN2145B amplifier enable: GPIO_SPEAKER_EN_PIN in cust_gpio_usage.h. */
#define SPEAKER_EN_GPIO		73
#define BUFFER_BYTES		16384
#define PLAY_RATE_HZ		44100	/* stock primary output */
#define CAP_RATE_HZ		48000	/* stock ADC/UL */

/* Capture source (mixer control) */
#define CAPSRC_BUILTIN		0	/* ADC1 / MIC1 */
#define CAPSRC_HEADSET		1	/* ADC2 / MIC2 */

enum b8k_dir {
	B8K_PLAYBACK,
	B8K_CAPTURE,
};

struct b8k_pcm {
	struct b8k_audio *chip;
	struct snd_pcm_substream *substream;
	struct hrtimer timer;
	u32 last_period;
	bool running;
	bool hw_on;
};

struct b8k_audio {
	struct device *dev;
	struct snd_card *card;
	struct snd_pcm *pcm;
	void __iomem *afe;
	void __iomem *infra;
	struct mutex hw_mutex;		/* PMIC/AFE sequences */
	spinlock_t lock;		/* running/substream state */
	struct b8k_pcm playback;
	struct b8k_pcm capture;
	unsigned int volume;
	unsigned int capture_volume;
	unsigned int capture_source;
	bool amp_enabled;
	bool amp_on;
	bool common_on;
	bool infra_was_off;
};

static struct platform_device *b8k_pdev;

static const struct snd_pcm_hardware b8k_playback_hw = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_MMAP |
		SNDRV_PCM_INFO_MMAP_VALID | SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_44100,
	.rate_min = PLAY_RATE_HZ,
	.rate_max = PLAY_RATE_HZ,
	.channels_min = 2,
	.channels_max = 2,
	.buffer_bytes_max = BUFFER_BYTES,
	.period_bytes_min = 256,
	.period_bytes_max = 4096,
	.periods_min = 2,
	.periods_max = 64,
};

static const struct snd_pcm_hardware b8k_capture_hw = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_MMAP |
		SNDRV_PCM_INFO_MMAP_VALID | SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_48000,
	.rate_min = CAP_RATE_HZ,
	.rate_max = CAP_RATE_HZ,
	.channels_min = 1,
	.channels_max = 2,
	.buffer_bytes_max = BUFFER_BYTES,
	.period_bytes_min = 256,
	.period_bytes_max = 4096,
	.periods_min = 2,
	.periods_max = 64,
};

/* Vendor clock helpers (AudDrv_Clk.c).  They also take care of the
 * PMIC CLKSQ and the AFE gate in CKM; writing the AFE/PMIC registers
 * without them leaves the audio block clock-gated on this SoC. */
extern void AudDrv_Clk_On(void);
extern void AudDrv_Clk_Off(void);
extern void AudDrv_ANA_Clk_On(void);
extern void AudDrv_ANA_Clk_Off(void);

static inline void afe_update(struct b8k_audio *a, u32 reg, u32 val, u32 mask)
{
	u32 old = readl(a->afe + reg);

	writel((old & ~mask) | (val & mask), a->afe + reg);
}

static int ana_write(struct b8k_audio *a, unsigned int reg, unsigned int val)
{
	return pwrap_write(reg, val) ? -EIO : 0;
}

static int ana_update(struct b8k_audio *a, unsigned int reg,
		      unsigned int val, unsigned int mask)
{
	u32 old;
	int ret;

	ret = pwrap_read(reg, &old);
	if (ret)
		return -EIO;
	old = (old & ~mask) | (val & mask);
	return pwrap_write(reg, old) ? -EIO : 0;
}

/*
 * HP output muxes in AUDBUF_CFG0: right [12:9], left [8:5]; 4'b0100 selects
 * the audio DAC (stock HAL AudioMachineDevice::AnalogSetMux, MUX_AUDIO).
 * Without it the DAC runs but the HP buffers, which feed the SN2145B, stay
 * disconnected.
 */
#define HP_MUX_MASK		0x1fe0
static unsigned int hp_mux = 0x0880;
module_param(hp_mux, uint, 0644);
MODULE_PARM_DESC(hp_mux, "AUDBUF_CFG0 HP mux bits (0x0880 = audio DAC)");

/* Values used by the stock HAL for the headset DAC path used by speaker. */
static const u16 hp_gain_table[] = {
	0x0f9f, 0x0e0e, 0x0d0d, 0x0c0c, 0x0909, 0x0606, 0x0303, 0x0000,
};

/*
 * Fixed analog PA gain, exactly what stock 4.2 uses when the NVRAM
 * Audio_ver1_Vol_custom record is absent (DataReset default):
 *
 *   audio_ver1_volume_custom_default.h
 *     headsetaudiovolume = 148
 *       -> MampAudioBufferVolume() = (160 - 148) / 4 = 3
 *       -> SetHeadPhoneGain(3) -> ZCD_CON2 = 0x0303  (+5 dB)
 *
 *     speakeraudiovolume = 120, and this board is USING_EXTAMP_HP
 *       -> MampAudioBufferVolume() = (160 - 120) / 4 = 10
 *       -> ApplyExtAmpHeadPhoneGain(10) -> ZCD_CON2 = 0x0a0a (-2 dB)
 *
 * The speaker goes through the external SN2145B fed by the HP buffers,
 * so both paths share ZCD_CON2 but use different stock gains.
 * Media volume itself is applied by AudioFlinger in software.
 */
/* Stock 4.4 libaudiocustparam.so audio_custom_default:
 *   headsetaudiovolume = 132 -> (160-132)/4 = 7 -> ZCD_CON2 0x0707 (+1 dB)
 *   speakeraudiovolume = 136 -> (160-136)/4 = 6 -> ZCD_CON2 0x0606 (+2 dB)
 * Step 7 is the stock max; lower steps only add attenuation. */
static const u16 hp_gain_steps[8] = {
	0x0e0e, 0x0d0d, 0x0c0c, 0x0b0b, 0x0a0a, 0x0909, 0x0808, 0x0707,
};
static const u16 spk_gain_steps[8] = {
	0x0d0d, 0x0c0c, 0x0b0b, 0x0a0a, 0x0909, 0x0808, 0x0707, 0x0606,
};

static void b8k_set_path_gain(struct b8k_audio *a)
{
	unsigned int v = clamp_val(a->volume, 0, 7);
	ana_write(a, ZCD_CON2,
		  a->amp_enabled ? spk_gain_steps[v] : hp_gain_steps[v]);
}

/* PGA gain register value: index 3 = 0x33 = 18 dB (stock default). */
static inline unsigned int b8k_capture_gain(unsigned int idx)
{
	return (idx & 7) << 4 | (idx & 7);
}

static void b8k_speaker_enable(struct b8k_audio *a, bool on)
{
	if (on == a->amp_on)
		return;
	mt_set_gpio_mode(SPEAKER_EN_GPIO, GPIO_MODE_00);
	mt_set_gpio_dir(SPEAKER_EN_GPIO, GPIO_DIR_OUT);
	mt_set_gpio_out(SPEAKER_EN_GPIO, on ? GPIO_OUT_ONE : GPIO_OUT_ZERO);
	a->amp_on = on;
	if (on)
		msleep(40);
}

/*
 * Common audio power: INFRA power domain + AFE/PMIC clocks.
 * hw_mutex must be held.
 */
static void b8k_common_on(struct b8k_audio *a)
{
	if (a->common_on)
		return;

	a->infra_was_off = !!(readl(a->infra + INFRA_PDN_STA) & INFRA_AUDIO_BIT);
	writel(INFRA_AUDIO_BIT, a->infra + INFRA_PDN_CLR);

	AudDrv_Clk_On();
	AudDrv_ANA_Clk_On();

	/* Vendor clock manager clears bit 2 (AFE gate); bit 14 stays set. */
	afe_update(a, AUDIO_AFE_TOP_CON0, BIT(14), BIT(14) | BIT(2));

	/* Stock AudioInterConnection() resets every interconnection and
	 * the memory-interface enable bits at HAL start.  LK may leave
	 * stale connections behind, and a second DAC source summed on top
	 * of DL1 is exactly what makes a near-full-scale signal distort.
	 */
	afe_update(a, AFE_DAC_CON0, 0, 0xffffffff);
	afe_update(a, AFE_CONN0, 0, 0xffffffff);
	afe_update(a, AFE_CONN1, 0, 0xffffffff);
	afe_update(a, AFE_CONN2, 0, 0xffffffff);
	afe_update(a, AFE_CONN3, 0, 0xffffffff);
	afe_update(a, AFE_CONN_24BIT, 0, 0xffffffff);
	a->common_on = true;
}

/* hw_mutex must be held; both paths must be off. */
static void b8k_common_off(struct b8k_audio *a)
{
	if (!a->common_on)
		return;

	/* PMIC analog/digital global power-down (stock HAL AnalogClose). */
	ana_write(a, AUD_NCP0, 0x8000);
	ana_write(a, AUDNVREGGLB_CFG0, 0x0006);
	ana_write(a, AUDLDO_CFG0, 0x0192);
	ana_write(a, AFE_UL_DL_CON0, 0x0000);
	ana_write(a, AFE_UL_SRC_CON0_L, 0x0000);
	ana_write(a, AFE_UL_SRC_CON0_H, 0x0000);
	ana_write(a, TOP_CKPDN_SET, 0x0604);

	afe_update(a, AUDIO_AFE_TOP_CON0, 0, BIT(14));

	AudDrv_ANA_Clk_Off();
	AudDrv_Clk_Off();

	if (a->infra_was_off)
		writel(INFRA_AUDIO_BIT, a->infra + INFRA_PDN_SET);
	a->common_on = false;
}

/* ---------------------------------------------------------------- playback */

static int b8k_dac_on(struct b8k_audio *a)
{
	int ret;

	/* Digital PMIC downlink, exact 48 kHz stock-HAL sequence. */
	ret = ana_write(a, TOP_CKPDN_CLR, 0x0003);
	if (ret)
		return ret;
	ana_write(a, AFUNC_AUD_CON2, 0x0006);
	ana_write(a, AFUNC_AUD_CON0, 0xc3a1);
	ana_write(a, AFUNC_AUD_CON2, 0x0003);
	ana_write(a, AFUNC_AUD_CON2, 0x000b);
	ana_write(a, AFE_DL_SDM_CON1, 0x001e);
	ana_write(a, AFE_DL_SRC2_CON0_H, 0x7300);	/* 44.1 kHz */
	ana_write(a, AFE_UL_DL_CON0, 0x007f);
	ana_write(a, AFE_DL_SRC2_CON0_L, 0x1801);
	ana_write(a, AFE_DL_SRC2_CON1_H, 0x0000);
	ana_write(a, AFE_DL_I2S_CON, 0x00e1);
	ana_write(a, ANA_AFE_TOP_CON0, 0x0000);
	ana_write(a, AFE_I2S_FIFO_DL_CFG0, 0x004f);

	/* Cap-less HP/line path. */
	ana_update(a, AFUNC_AUD_CON2, 0x0080, 0x0080);
	ana_write(a, AUDLDO_CFG0, 0x0d92);
	ana_write(a, AUDNVREGGLB_CFG0, 0x000c);
	ana_write(a, AUD_NCP0, 0xe000);
	ana_write(a, NCP_CLKDIV_CON0, 0x102b);
	ana_write(a, NCP_CLKDIV_CON1, 0x0000);
	msleep(1);
	ana_write(a, AUDBUF_CFG0, 0x0008);
	ana_write(a, ZCD_CON0, 0x0101);
	ana_write(a, IBIASDIST_CFG0, 0x0552);
	ana_write(a, AUDBUF_CFG1, 0x0900);
	ana_write(a, AUDBUF_CFG2, 0x0082);
	ana_write(a, AUDBUF_CFG0, 0x0009);
	msleep(1);
	ana_write(a, AUDBUF_CFG1, 0x0940);
	ana_write(a, AUDBUF_CFG0, 0x000f);
	msleep(1);
	ana_write(a, AUDBUF_CFG1, 0x0100);
	ana_write(a, AUDBUF_CFG2, 0x0082);
	b8k_set_path_gain(a);
	ana_write(a, AUDCLKGEN_CFG0, 0x0001);
	ana_write(a, AUDDAC_CON0, 0x000f);
	msleep(1);
	ana_update(a, AUDBUF_CFG0, 0x0006, 0x0007);
	ana_update(a, AUDBUF_CFG0, hp_mux & HP_MUX_MASK, HP_MUX_MASK);
	ana_update(a, AFUNC_AUD_CON2, 0x0000, 0x0080);

	{
		u32 z2 = 0, z5 = 0;

		pwrap_read(ZCD_CON2, &z2);
		pwrap_read(ZCD_CON5, &z5);
		dev_info(a->dev,
			 "b8k: I2S_CON1=0x%x DAC_CON1=0x%x ZCD_CON2=0x%x ZCD_CON5=0x%x\n",
			 readl(a->afe + AFE_I2S_CON1),
			 readl(a->afe + AFE_DAC_CON1), z2, z5);
	}

	if (a->amp_enabled)
		b8k_speaker_enable(a, true);
	return 0;
}

static void b8k_dac_off(struct b8k_audio *a)
{
	b8k_speaker_enable(a, false);
	ana_write(a, AUDDAC_CON0, 0x0000);
	ana_write(a, AUDCLKGEN_CFG0, 0x0000);
	ana_write(a, AUDBUF_CFG0, 0x0000);
}

/* ---------------------------------------------------------------- capture */

/*
 * PMIC digital uplink (AudioPlatformDevice::AnalogOpen DEVICE_IN_ADC1/2),
 * 48 kHz.  The final toggling of 0x400e/0x4010 resets the UL SRC, exactly
 * like the stock HAL.
 */
static void b8k_adc_digital_on(struct b8k_audio *a)
{
	ana_write(a, TOP_CKPDN_CLR, 0x0003);
	ana_update(a, AUDCLKGEN_CFG0, 0x0000, 0x0002);
	ana_write(a, AFE_UL_SRC_CON0_L, 0x0000);
	ana_update(a, AUDCLKGEN_CFG0, 0x0002, 0x0002);
	ana_write(a, ANA_AUDIO_TOP_CON0, 0x0000);
	ana_write(a, AFE_UL_SRC_CON0_H, 0x001e);	/* UL freq code, 48 kHz */
	ana_write(a, AFE_UL_DL_CON0, 0x007f);
	ana_write(a, AFE_UL_SRC_CON0_L, 0x0201);
	ana_write(a, AFE_I2S_FIFO_UL_CFG0, 0x004f);

	udelay(600);
	ana_write(a, AFE_UL_SRC_CON0_H, 0x0000);
	udelay(600);
	ana_write(a, AFE_UL_SRC_CON0_H, 0x001e);
	udelay(600);
	ana_write(a, AFE_UL_SRC_CON0_L, 0x0000);
	udelay(600);
	ana_write(a, AFE_UL_SRC_CON0_L, 0x0201);
}

/*
 * PMIC analog ADC (AudioMachineDevice::AnalogOpen DEVICE_IN_ADC1/2).
 * MIC1 feeds ADC1 (built-in mic), MIC2 feeds ADC2 (wired headset mic).
 */
static int b8k_adc_analog_on(struct b8k_audio *a)
{
	unsigned int src = (a->capture_source == CAPSRC_HEADSET) ? 2 : 1;

	ana_write(a, AUDNVREGGLB_CFG0, 0x000c);
	ana_write(a, AUDLDO_CFG0, 0x0d92);
	ana_write(a, AUD_NCP0, 0x9000);

	/* MIC source selection: 0x71c[4:2] = source, [7:5] = source. */
	ana_update(a, AUDADC_CON0, src << 2, 0x1c);
	ana_update(a, AUDADC_CON0, src << 5, 0xe0);
	ana_update(a, AUDADC_CON0, 0x0003, 0x0003);
	msleep(1);

	if (a->capture_source == CAPSRC_HEADSET)
		ana_update(a, AUDADC_CON1, 0x00b7, 0x00ff);
	else
		ana_write(a, AUDADC_CON1, 0x0093);

	ana_write(a, NCP_CLKDIV_CON0, 0x102b);
	ana_write(a, NCP_CLKDIV_CON1, 0x0000);
	ana_write(a, AUDDIGMI_CON0, 0x0180);
	ana_write(a, AUDPREAMPGAIN_CON0, b8k_capture_gain(a->capture_volume));
	return 0;
}

static void b8k_adc_analog_off(struct b8k_audio *a)
{
	ana_update(a, AUDADC_CON0, 0x0000, 0x0003);
	ana_write(a, AUDADC_CON1, 0x00b4);
	ana_write(a, AUDDIGMI_CON0, 0x0080);
	ana_update(a, AUDLSBUF_CON0, 0x0000, 0x0003);
	ana_write(a, AUDPREAMPGAIN_CON0, 0x0000);
}

static void b8k_adc_digital_off(struct b8k_audio *a)
{
	/* AFE_UL_DL_CON0 is shared with playback; b8k_common_off() clears
	 * it once both paths are closed. */
	ana_write(a, AFE_UL_SRC_CON0_L, 0x0000);
	ana_write(a, AFE_UL_SRC_CON0_H, 0x0000);
}

/* ------------------------------------------------------------- AFE control */

/* Called from trigger() with the PCM stream lock held: no sleeping. */
static void b8k_afe_path_enable(struct b8k_audio *a, enum b8k_dir dir, bool on)
{
	unsigned long flags;
	u32 bit = (dir == B8K_PLAYBACK) ? DL1_ON : VUL_ON;
	bool other;

	spin_lock_irqsave(&a->lock, flags);
	if (dir == B8K_PLAYBACK)
		a->playback.running = on;
	else
		a->capture.running = on;
	other = (dir == B8K_PLAYBACK) ? a->capture.running : a->playback.running;
	spin_unlock_irqrestore(&a->lock, flags);

	if (on) {
		afe_update(a, AFE_DAC_CON0, AFE_ON | bit, AFE_ON | bit);
	} else {
		afe_update(a, AFE_DAC_CON0, 0, bit);
		if (!other)
			afe_update(a, AFE_DAC_CON0, 0, AFE_ON);
	}
}

/*
 * The ALSA buffer is allocated with SNDRV_DMA_TYPE_DEV (coherent), so
 * runtime->dma_addr is the physical address the AFE must be programmed
 * with.
 */
static int b8k_hw_setup_playback(struct b8k_audio *a,
				 struct snd_pcm_runtime *rt)
{
	int ret;

	if (a->playback.hw_on)
		return 0;

	/* 44.1 kHz, DL1 base/end, DL1 L/R -> DAC L/R. */
	afe_update(a, AFE_DAC_CON1, 9, 0xf);	/* DL1 44.1 kHz */
	/* Stock AudioMTKStreamOut::SetI2SOutDACAttribute() ->
	 * SetI2SDacOut(): value = (I2S_44K<<8) | (I2S_FMT=1 <<3) | EN.
	 * The format bit matters: leaving it at the reset value (EIAJ)
	 * shifts the PMIC DAC word by one bit clock (~6 dB). */
	afe_update(a, AFE_I2S_CON1, (9 << 8) | 0x09, 0xf0f);
	writel(lower_32_bits(rt->dma_addr), a->afe + AFE_DL1_BASE);
	writel(lower_32_bits(rt->dma_addr + rt->dma_bytes - 1),
	       a->afe + AFE_DL1_END);
	afe_update(a, AFE_CONN1, BIT(21), BIT(21));
	afe_update(a, AFE_CONN2, BIT(6), BIT(6));

	ret = b8k_dac_on(a);
	if (ret) {
		afe_update(a, AFE_CONN1, 0, BIT(21));
		afe_update(a, AFE_CONN2, 0, BIT(6));
		return ret;
	}
	a->playback.hw_on = true;
	return 0;
}

static void b8k_hw_teardown_playback(struct b8k_audio *a)
{
	if (!a->playback.hw_on)
		return;

	b8k_dac_off(a);
	afe_update(a, AFE_CONN1, 0, BIT(21));
	afe_update(a, AFE_CONN2, 0, BIT(6));
	a->playback.hw_on = false;
}

static int b8k_hw_setup_capture(struct b8k_audio *a,
				struct snd_pcm_runtime *rt,
				unsigned int channels)
{
	if (a->capture.hw_on)
		return 0;

	b8k_common_on(a);

	/* PMIC digital + analog ADC. */
	b8k_adc_digital_on(a);
	b8k_adc_analog_on(a);

	/* AFE VUL: 48 kHz, mono/stereo, 16-bit, ADC L/R -> VUL L/R. */
	afe_update(a, AFE_DAC_CON1, 10 << 16, 0xf << 16);
	afe_update(a, AFE_DAC_CON1, (channels == 1) ? BIT(27) : 0,
		   BIT(27));
	afe_update(a, AFE_MEMIF_PBUF_SIZE, 0, 0x3 << 22);
	afe_update(a, AFE_CONN_24BIT, 0, BIT(9) | BIT(10));
	writel(lower_32_bits(rt->dma_addr), a->afe + AFE_VUL_BASE);
	writel(lower_32_bits(rt->dma_addr + rt->dma_bytes - 1),
	       a->afe + AFE_VUL_END);
	/* AFE I2S ADC (AFE_I2S_CON2): 16-bit, I2S format, 48 kHz, enable.
	 * The stock HAL does SetI2SAdcIn() + SetI2SAdcEnable(true) before
	 * starting capture; without it the PMIC ADC data never reaches the
	 * AFE and the VUL DMA only ever sees zeros. */
	afe_update(a, AFE_I2S_CON2, 0x08000a09, 0xffffffff);
	afe_update(a, AFE_CONN3, BIT(0) | BIT(3), BIT(0) | BIT(3));

	a->capture.hw_on = true;
	return 0;
}

static void b8k_hw_teardown_capture(struct b8k_audio *a)
{
	if (!a->capture.hw_on)
		return;

	afe_update(a, AFE_CONN3, 0, BIT(0) | BIT(3));
	afe_update(a, AFE_I2S_CON2, 0, 0x1);
	b8k_adc_digital_off(a);
	b8k_adc_analog_off(a);
	a->capture.hw_on = false;
}

static enum hrtimer_restart b8k_timer(struct hrtimer *timer)
{
	struct b8k_pcm *p = container_of(timer, struct b8k_pcm, timer);
	struct b8k_audio *a = p->chip;
	struct snd_pcm_substream *s;
	unsigned long flags;
	dma_addr_t base;
	u32 reg, cur, off, period;
	bool elapsed = false;

	spin_lock_irqsave(&a->lock, flags);
	s = p->substream;
	if (!p->running || !s) {
		spin_unlock_irqrestore(&a->lock, flags);
		return HRTIMER_NORESTART;
	}
	base = s->runtime->dma_addr;
	reg = (timer == &a->playback.timer) ? AFE_DL1_CUR : AFE_VUL_CUR;
	cur = readl(a->afe + reg);
	off = (cur >= base && cur < base + snd_pcm_lib_buffer_bytes(s)) ?
		cur - base : 0;
	period = off / snd_pcm_lib_period_bytes(s);
	if (period != p->last_period) {
		p->last_period = period;
		elapsed = true;
	}
	hrtimer_forward_now(timer, ktime_set(0, 2 * NSEC_PER_MSEC));
	spin_unlock_irqrestore(&a->lock, flags);
	if (elapsed)
		snd_pcm_period_elapsed(s);
	return HRTIMER_RESTART;
}

/* ------------------------------------------------------------- PCM ops */

static int b8k_pcm_open(struct snd_pcm_substream *substream)
{
	struct b8k_audio *a = snd_pcm_substream_chip(substream);

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		substream->runtime->hw = b8k_playback_hw;
		a->playback.substream = substream;
	} else {
		substream->runtime->hw = b8k_capture_hw;
		a->capture.substream = substream;
	}
	return 0;
}

static int b8k_pcm_close(struct snd_pcm_substream *substream)
{
	struct b8k_audio *a = snd_pcm_substream_chip(substream);

	mutex_lock(&a->hw_mutex);
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		hrtimer_cancel(&a->playback.timer);
		b8k_afe_path_enable(a, B8K_PLAYBACK, false);
		b8k_hw_teardown_playback(a);
		a->playback.substream = NULL;
	} else {
		hrtimer_cancel(&a->capture.timer);
		b8k_afe_path_enable(a, B8K_CAPTURE, false);
		b8k_hw_teardown_capture(a);
		a->capture.substream = NULL;
	}
	if (!a->playback.hw_on && !a->capture.hw_on)
		b8k_common_off(a);
	mutex_unlock(&a->hw_mutex);
	return 0;
}

static int b8k_pcm_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params)
{
	struct b8k_audio *a = snd_pcm_substream_chip(substream);
	int ret;

	ret = snd_pcm_lib_malloc_pages(substream, params_buffer_bytes(params));
	if (ret < 0)
		return ret;

	mutex_lock(&a->hw_mutex);
	b8k_common_on(a);
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		ret = b8k_hw_setup_playback(a, substream->runtime);
	else
		ret = b8k_hw_setup_capture(a, substream->runtime,
					   params_channels(params));
	if (ret && !a->playback.hw_on && !a->capture.hw_on)
		b8k_common_off(a);
	mutex_unlock(&a->hw_mutex);

	if (ret)
		snd_pcm_lib_free_pages(substream);
	return ret;
}

static int b8k_pcm_hw_free(struct snd_pcm_substream *substream)
{
	struct b8k_audio *a = snd_pcm_substream_chip(substream);

	mutex_lock(&a->hw_mutex);
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		hrtimer_cancel(&a->playback.timer);
		b8k_afe_path_enable(a, B8K_PLAYBACK, false);
		b8k_hw_teardown_playback(a);
	} else {
		hrtimer_cancel(&a->capture.timer);
		b8k_afe_path_enable(a, B8K_CAPTURE, false);
		b8k_hw_teardown_capture(a);
	}
	if (!a->playback.hw_on && !a->capture.hw_on)
		b8k_common_off(a);
	mutex_unlock(&a->hw_mutex);
	return snd_pcm_lib_free_pages(substream);
}

static int b8k_pcm_prepare(struct snd_pcm_substream *substream)
{
	struct b8k_audio *a = snd_pcm_substream_chip(substream);
	struct b8k_pcm *p = (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) ?
		&a->playback : &a->capture;

	if (substream->runtime->dma_area)
		memset(substream->runtime->dma_area, 0,
		       substream->runtime->dma_bytes);
	p->last_period = 0;
	return 0;
}

static int b8k_pcm_trigger(struct snd_pcm_substream *substream, int cmd)
{
	struct b8k_audio *a = snd_pcm_substream_chip(substream);
	struct b8k_pcm *p;
	enum b8k_dir dir;
	bool hw_on;

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		p = &a->playback;
		dir = B8K_PLAYBACK;
	} else {
		p = &a->capture;
		dir = B8K_CAPTURE;
	}
	hw_on = (dir == B8K_PLAYBACK) ? a->playback.hw_on : a->capture.hw_on;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		if (!hw_on)
			return -EIO;
		b8k_afe_path_enable(a, dir, true);
		hrtimer_start(&p->timer, ktime_set(0, 2 * NSEC_PER_MSEC),
			      HRTIMER_MODE_REL);
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		/*
		 * Do NOT hrtimer_cancel() here.  trigger() runs with the PCM
		 * stream spinlock held, and the timer callback calls
		 * snd_pcm_period_elapsed(), which takes that same lock.
		 * hrtimer_cancel() would wait for the callback while the
		 * callback spins on the lock we hold -> hard deadlock with
		 * IRQs off, and the MTK watchdog resets the board.
		 * The callback notices running == false and stops itself;
		 * hw_free()/close() cancel it in process context.
		 */
		b8k_afe_path_enable(a, dir, false);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static snd_pcm_uframes_t b8k_pcm_pointer(struct snd_pcm_substream *substream)
{
	struct b8k_audio *a = snd_pcm_substream_chip(substream);
	dma_addr_t base = substream->runtime->dma_addr;
	u32 reg = (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) ?
		AFE_DL1_CUR : AFE_VUL_CUR;
	u32 cur = readl(a->afe + reg);

	if (cur < base || cur >= base + snd_pcm_lib_buffer_bytes(substream))
		return 0;
	return bytes_to_frames(substream->runtime, cur - base);
}

static const struct snd_pcm_ops b8k_pcm_ops = {
	.open = b8k_pcm_open,
	.close = b8k_pcm_close,
	.ioctl = snd_pcm_lib_ioctl,
	.hw_params = b8k_pcm_hw_params,
	.hw_free = b8k_pcm_hw_free,
	.prepare = b8k_pcm_prepare,
	.trigger = b8k_pcm_trigger,
	.pointer = b8k_pcm_pointer,
	.mmap = snd_pcm_lib_default_mmap,
};

/* --------------------------------------------------------------- controls */

static int b8k_volume_info(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = ARRAY_SIZE(hp_gain_table) - 1;
	return 0;
}

static int b8k_volume_get(struct snd_kcontrol *kcontrol,
			  struct snd_ctl_elem_value *ucontrol)
{
	struct b8k_audio *a = snd_kcontrol_chip(kcontrol);

	ucontrol->value.integer.value[0] = a->volume;
	return 0;
}

static int b8k_volume_put(struct snd_kcontrol *kcontrol,
			  struct snd_ctl_elem_value *ucontrol)
{
	struct b8k_audio *a = snd_kcontrol_chip(kcontrol);
	unsigned int v = clamp_val(ucontrol->value.integer.value[0], 0,
				   ARRAY_SIZE(hp_gain_table) - 1);
	int changed = v != a->volume;

	a->volume = v;
	/* 0..7 selects an analog PA gain step (see hp_gain_steps /
	 * spk_gain_steps); AudioFlinger still applies the fine media
	 * volume in software. */
	if (a->playback.hw_on)
		b8k_set_path_gain(a);
	return changed;
}

static const struct snd_kcontrol_new b8k_volume_control = {
	.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
	.name = "Speaker Playback Volume",
	.info = b8k_volume_info,
	.get = b8k_volume_get,
	.put = b8k_volume_put,
};

static int b8k_amp_info(struct snd_kcontrol *kcontrol,
			struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_BOOLEAN;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = 1;
	return 0;
}

static int b8k_amp_get(struct snd_kcontrol *kcontrol,
		       struct snd_ctl_elem_value *ucontrol)
{
	struct b8k_audio *a = snd_kcontrol_chip(kcontrol);

	ucontrol->value.integer.value[0] = a->amp_enabled;
	return 0;
}

/*
 * The legacy HAL turns the speaker amplifier off when a headset is
 * plugged in; the HP buffers then feed the jack only.
 */
static int b8k_amp_put(struct snd_kcontrol *kcontrol,
		       struct snd_ctl_elem_value *ucontrol)
{
	struct b8k_audio *a = snd_kcontrol_chip(kcontrol);
	bool on = !!ucontrol->value.integer.value[0];
	int changed = on != a->amp_enabled;

	a->amp_enabled = on;
	if (a->playback.hw_on) {
		if (on)
			b8k_speaker_enable(a, true);
		else
			b8k_speaker_enable(a, false);
		b8k_set_path_gain(a);
	}
	return changed;
}

static const struct snd_kcontrol_new b8k_amp_control = {
	.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
	.name = "Speaker Amp Switch",
	.info = b8k_amp_info,
	.get = b8k_amp_get,
	.put = b8k_amp_put,
};

static int b8k_capture_source_info(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_info *uinfo)
{
	static const char * const texts[] = { "Builtin", "Headset" };
	unsigned int item = uinfo->value.enumerated.item;

	uinfo->type = SNDRV_CTL_ELEM_TYPE_ENUMERATED;
	uinfo->count = 1;
	uinfo->value.enumerated.items = ARRAY_SIZE(texts);
	if (item >= ARRAY_SIZE(texts))
		item = ARRAY_SIZE(texts) - 1;
	uinfo->value.enumerated.item = item;
	strlcpy(uinfo->value.enumerated.name, texts[item],
		sizeof(uinfo->value.enumerated.name));
	return 0;
}

static int b8k_capture_source_get(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct b8k_audio *a = snd_kcontrol_chip(kcontrol);

	ucontrol->value.enumerated.item[0] = a->capture_source;
	return 0;
}

static int b8k_capture_source_put(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct b8k_audio *a = snd_kcontrol_chip(kcontrol);
	unsigned int v = clamp_val(ucontrol->value.enumerated.item[0],
				   CAPSRC_BUILTIN, CAPSRC_HEADSET);
	int changed = v != a->capture_source;

	a->capture_source = v;
	return changed;
}

static const struct snd_kcontrol_new b8k_capture_source_control = {
	.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
	.name = "Capture Source",
	.info = b8k_capture_source_info,
	.get = b8k_capture_source_get,
	.put = b8k_capture_source_put,
};

static int b8k_capture_volume_info(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = 7;
	return 0;
}

static int b8k_capture_volume_get(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct b8k_audio *a = snd_kcontrol_chip(kcontrol);

	ucontrol->value.integer.value[0] = a->capture_volume;
	return 0;
}

static int b8k_capture_volume_put(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct b8k_audio *a = snd_kcontrol_chip(kcontrol);
	unsigned int v = clamp_val(ucontrol->value.integer.value[0], 0, 7);
	int changed = v != a->capture_volume;

	a->capture_volume = v;
	if (a->capture.hw_on)
		ana_write(a, AUDPREAMPGAIN_CON0, b8k_capture_gain(v));
	return changed;
}

static const struct snd_kcontrol_new b8k_capture_volume_control = {
	.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
	.name = "Capture Volume",
	.info = b8k_capture_volume_info,
	.get = b8k_capture_volume_get,
	.put = b8k_capture_volume_put,
};

/* ----------------------------------------------------------------- probe */

static int b8k_audio_probe(struct platform_device *pdev)
{
	struct b8k_audio *a;
	int ret;

	a = kzalloc(sizeof(*a), GFP_KERNEL);
	if (!a)
		return -ENOMEM;
	a->dev = &pdev->dev;
	/* Full analog gain; the framework scales in software. */
	a->volume = ARRAY_SIZE(hp_gain_table) - 1;
	a->capture_volume = 3;		/* 18 dB, stock default */
	a->capture_source = CAPSRC_BUILTIN;
	a->amp_enabled = true;
	spin_lock_init(&a->lock);
	mutex_init(&a->hw_mutex);

	a->playback.chip = a;
	a->capture.chip = a;
	hrtimer_init(&a->playback.timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	a->playback.timer.function = b8k_timer;
	hrtimer_init(&a->capture.timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	a->capture.timer.function = b8k_timer;

	a->afe = ioremap(AFE_PHYS, AFE_SIZE);
	if (!a->afe) {
		ret = -ENOMEM;
		goto err_free;
	}
	a->infra = ioremap(INFRACFG_PHYS, INFRACFG_SIZE);
	if (!a->infra) {
		ret = -ENOMEM;
		goto err_unmap_afe;
	}

	ret = snd_card_create(-1, "B8000", THIS_MODULE, 0, &a->card);
	if (ret)
		goto err_unmap;
	strlcpy(a->card->driver, "mt6589-audio", sizeof(a->card->driver));
	strlcpy(a->card->shortname, "Lenovo B8000", sizeof(a->card->shortname));
	strlcpy(a->card->longname, "MT6589 AFE + MT6320 + SN2145B",
		sizeof(a->card->longname));

	ret = snd_pcm_new(a->card, "MT6589 DL1/VUL", 0, 1, 1, &a->pcm);
	if (ret)
		goto err_card;
	a->pcm->private_data = a;
	strlcpy(a->pcm->name, "MT6589 DL1/VUL", sizeof(a->pcm->name));
	snd_pcm_set_ops(a->pcm, SNDRV_PCM_STREAM_PLAYBACK, &b8k_pcm_ops);
	snd_pcm_set_ops(a->pcm, SNDRV_PCM_STREAM_CAPTURE, &b8k_pcm_ops);
	/* Coherent (uncached) buffer: the AFE never snoops the CPU cache. */
	ret = snd_pcm_lib_preallocate_pages_for_all(a->pcm,
			SNDRV_DMA_TYPE_DEV, &pdev->dev,
			BUFFER_BYTES, BUFFER_BYTES);
	if (ret)
		goto err_card;

	ret = snd_ctl_add(a->card, snd_ctl_new1(&b8k_volume_control, a));
	if (ret)
		goto err_card;
	ret = snd_ctl_add(a->card, snd_ctl_new1(&b8k_amp_control, a));
	if (ret)
		goto err_card;
	ret = snd_ctl_add(a->card,
			  snd_ctl_new1(&b8k_capture_source_control, a));
	if (ret)
		goto err_card;
	ret = snd_ctl_add(a->card,
			  snd_ctl_new1(&b8k_capture_volume_control, a));
	if (ret)
		goto err_card;

	ret = snd_card_register(a->card);
	if (ret)
		goto err_card;

	platform_set_drvdata(pdev, a);
	dev_info(&pdev->dev, "ALSA playback/capture card registered\n");
	return 0;

err_card:
	snd_card_free(a->card);
err_unmap:
	iounmap(a->infra);
err_unmap_afe:
	iounmap(a->afe);
err_free:
	kfree(a);
	return ret;
}

static int b8k_audio_remove(struct platform_device *pdev)
{
	struct b8k_audio *a = platform_get_drvdata(pdev);

	mutex_lock(&a->hw_mutex);
	hrtimer_cancel(&a->playback.timer);
	hrtimer_cancel(&a->capture.timer);
	b8k_afe_path_enable(a, B8K_PLAYBACK, false);
	b8k_afe_path_enable(a, B8K_CAPTURE, false);
	b8k_hw_teardown_playback(a);
	b8k_hw_teardown_capture(a);
	b8k_common_off(a);
	mutex_unlock(&a->hw_mutex);

	snd_card_free_when_closed(a->card);
	iounmap(a->infra);
	iounmap(a->afe);
	kfree(a);
	return 0;
}

static struct platform_driver b8k_audio_driver = {
	.probe = b8k_audio_probe,
	.remove = b8k_audio_remove,
	.driver = {
		.name = DRV_NAME,
		.owner = THIS_MODULE,
	},
};

static int __init b8k_audio_init(void)
{
	int ret;

	/* The coherent allocator needs a non-zero mask; the AFE consumes
	 * physical DRAM addresses, so a plain 32-bit mask is enough. */
	b8k_pdev = platform_device_register_simple(DRV_NAME, -1, NULL, 0);
	if (IS_ERR(b8k_pdev))
		return PTR_ERR(b8k_pdev);
	b8k_pdev->dev.coherent_dma_mask = DMA_BIT_MASK(32);
	b8k_pdev->dev.dma_mask = &b8k_pdev->dev.coherent_dma_mask;

	ret = platform_driver_register(&b8k_audio_driver);
	if (ret) {
		platform_device_unregister(b8k_pdev);
		return ret;
	}
	return 0;
}

static void __exit b8k_audio_exit(void)
{
	platform_driver_unregister(&b8k_audio_driver);
	platform_device_unregister(b8k_pdev);
}

module_init(b8k_audio_init);
module_exit(b8k_audio_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Lenovo B8000 MT6589 ALSA playback/capture driver");
