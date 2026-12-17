/*
 * DRAS DSP COREFPGA Module
 * DRAS FM DAB ADC DAC DSP Core Driver
 *
 * Copyright 2023 PrecisionWave AG
 *
 * Licensed under the GPL-2.

 */

#include <linux/module.h>
#include <linux/errno.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/io.h>
#include <linux/of_device.h>
#include <linux/of_platform.h>
#include <linux/of_address.h>
#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>
#include <linux/gpio/consumer.h>
#include <linux/clk.h>


#define DRIVER_NAME				"dras-fm-dab-adc-dac"
#define NB_OF_DAB_CHANNELS			12

// common DSP addresses
#define ADDR_DSP_VERSION			(0*4)
#define ADDR_ADC_PEAK				(1*4)
#define ADDR_ADC_BER_TESTER			(2*4)
#define ADDR_DAC_OVF				(3*4)
#define ADDR_PPS_CLKS				(4*4)
#define ADDR_PPS_CNT				(5*4)
#define ADDR_RANDOMNUMBER			(6*4)
#define ADDR_DL_ORDER_SYNC			(7*4)
#define ADDR_CPRI_SYNC				(22*4)
#define ADDR_DAB_TESTTONE0			(142*4)
#define ADDR_DAB_TESTTONE1			(143*4)
#define ADDR_DAB_TESTTONE2			(144*4)
#define ADDR_WATCHDOG				(128*4)
#define ADDR_DAB_TESTTONE3			(145*4)
#define ADDR_PPS_SETTINGS			(129*4)
#define ADDR_HASH				(130*4)

// FM Band
#define ADDR_TX_FM_AVG_POWER1			(8*4)
#define ADDR_TX_FM_PEAK_POWER1			(9*4)
#define ADDR_TX_FM_AVG_POWER2			(10*4)
#define ADDR_TX_FM_PEAK_POWER2			(11*4)
#define ADDR_BI0				(132*4)
#define ADDR_BI1				(133*4)
#define ADDR_BI2				(134*4)
#define ADDR_BI3				(135*4)
#define ADDR_RX_DAB_AGC_SQUELCH			(136*4)
#define ADDR_BLOCK_MOD_STARTTDELAY		(140*4)
#define ADDR_TX_BUFFER_GAIN12			(141*4)
#define ADDR_RX_FM_BAND_BURST_LENGTH		(168*4)
#define ADDR_FM_MON_DDSINC			(172*4)
#define ADDR_TX_FM_BAND_GAIN			(173*4)
#define ADDR_TX_FM_TESTTONE_AMPL21		(174*4)
#define ADDR_TX_FM_TESTTONE_AMPL43		(175*4)
#define ADDR_TX_FM_TESTTONE_DDSINC21(x)		((256+x)*4)

// DAB Band
#define ADDR_TX_DAB_AVG_POWER1			(12*4)
#define ADDR_TX_DAB_PEAK_POWER1			(13*4)
#define ADDR_TX_DAB_AVG_POWER2			(14*4)
#define ADDR_TX_DAB_PEAK_POWER2			(15*4)
#define ADDR_RX_DAB_FREQ_ERR_0TO3		(16*4)
#define ADDR_RX_DAB_FREQ_ERR_4TO7		(17*4)
#define ADDR_RX_DAB_FREQ_ERR_8TO11		(18*4)
#define ADDR_DAB_MUTE				(23*4)
#define ADDR_RX_DAB_SYNC_SETTINGS		(137*4)
#define ADDR_RX_DAB_AGC_SETTINGS		(138*4)
#define ADDR_RX_DAB_CHANNEL_FREQUENCY		(146*4)
#define ADDR_RX_DAB_MONITOR_BURST_LENGTH	(160*4)
#define ADDR_RX_DAB_MONITOR_BURST_PERIOD	(161*4)
#define ADDR_TX_DAB_DDS_BI			(162*4)
#define ADDR_RX_DAB_BAND_BURST_LENGTH		(169*4)
#define ADDR_RX_BURST_PERIODS			(170*4)
#define ADDR_CPRI_CH_PRIO			(176*4)
#define ADDR_TX_DAB_GAIN(x)			((192+x)*4)

// DAB channels
#define ADDR_RX_DAB_SYNC_RSSI(x)		((24+x)*4)
#define ADDR_BLOCK_MOD_FRAMES_SINCE_REQ(x)	((36+x*4+0)*4)
#define ADDR_BLOCK_DEMOD_FRAMES_SINCE_SOT(x)	((36+x*4+1)*4)
#define ADDR_BLOCK_UNDERRUN_FRAMES_SINCE_RST(x)	((36+x*4+2)*4)
#define ADDR_TX_DAB_DDSINC(x)			((148+x)*4)

#define ADDR_RX_BUFFER_MASK 			(164*4)
#define ADDR_TX_BUFFER_MASK 			(165*4)
#define ADDR_TX_BUFFER_MUTE_CHANNEL_MASK 	(166*4)
#define ADDR_TX_BUFFER_MUTE_LENGTH		(167*4)

#define MIN_GAIN				0x0000
#define MAX_GAIN				0xFFFF
#define MAX_DAB_FREQUENCY			240000000
#define MIN_DAB_FREQUENCY			174000000
#define MAX_FM_FREQUENCY			108100000
#define MIN_FM_FREQUENCY			87400000


// expands to:
//   CH0_<REG> + CHANNEL
// example:
//   REG_CH(0, REG_GAIN_TX1)
//     expansion:
//     CH0_REG_GAIN_TX1 + 0
#define REG_CH(CHANNEL, REG) \
	(CH0_##REG + CHANNEL)

// expands to:
//   CH0_<REG>,
//   CH1_<REG>,
//    ::   ::
//   CH31_<REG>
// example:
//   REG_ALL_CH(REG_GAIN_TX1)
//     expansion:
//     CH0_REG_GAIN_TX1
//     CH1_REG_GAIN_TX1,
//      ::   ::
//     CH31_REG_GAIN_TX1
#define REG_ALL_CH(REG) \
	CH0_##REG, \
	CH1_##REG, \
	CH2_##REG, \
	CH3_##REG, \
	CH4_##REG, \
	CH5_##REG, \
	CH6_##REG, \
	CH7_##REG, \
	CH8_##REG, \
	CH9_##REG, \
	CH10_##REG, \
	CH11_##REG

// expands to:
//   static IIO_DEVICE_ATTR(ch0_<ATTR>, <RW>, <SHOW>, <STORE>, CH0_<REG>);
//   static IIO_DEVICE_ATTR(ch1_<ATTR>, <RW>, <SHOW>, <STORE>, CH1_<REG>);
//    ::   ::
//   static IIO_DEVICE_ATTR(ch31_<ATTR>, <RW>, <SHOW>, <STORE>, CH31_<REG>);
// example:
//   IIO_DEVICE_ATTR_ALL_CH(gain_tx1, S_IRUGO | S_IWUSR, dras_fm_dab_adc_dac_show, dras_fm_dab_adc_dac_store, REG_GAIN_TX1)
//     expansion:
//     static IIO_DEVICE_ATTR(ch0_gain_tx1, S_IRUGO | S_IWUSR, dras_fm_dab_adc_dac_show, dras_fm_dab_adc_dac_store, CH0_REG_GAIN_TX1);
//     static IIO_DEVICE_ATTR(ch1_gain_tx1, S_IRUGO | S_IWUSR, dras_fm_dab_adc_dac_show, dras_fm_dab_adc_dac_store, CH1_REG_GAIN_TX1);
//      ::   ::
//     static IIO_DEVICE_ATTR(ch31_gain_tx1, S_IRUGO | S_IWUSR, dras_fm_dab_adc_dac_show, dras_fm_dab_adc_dac_store, CH31_REG_GAIN_TX1);
#define IIO_DEVICE_ATTR_ALL_CH(ATTR, RW, SHOW, STORE, REG) \
	static IIO_DEVICE_ATTR(ch0_##ATTR, RW, SHOW, STORE, CH0_##REG); \
	static IIO_DEVICE_ATTR(ch1_##ATTR, RW, SHOW, STORE, CH1_##REG); \
	static IIO_DEVICE_ATTR(ch2_##ATTR, RW, SHOW, STORE, CH2_##REG); \
	static IIO_DEVICE_ATTR(ch3_##ATTR, RW, SHOW, STORE, CH3_##REG); \
	static IIO_DEVICE_ATTR(ch4_##ATTR, RW, SHOW, STORE, CH4_##REG); \
	static IIO_DEVICE_ATTR(ch5_##ATTR, RW, SHOW, STORE, CH5_##REG); \
	static IIO_DEVICE_ATTR(ch6_##ATTR, RW, SHOW, STORE, CH6_##REG); \
	static IIO_DEVICE_ATTR(ch7_##ATTR, RW, SHOW, STORE, CH7_##REG); \
	static IIO_DEVICE_ATTR(ch8_##ATTR, RW, SHOW, STORE, CH8_##REG); \
	static IIO_DEVICE_ATTR(ch9_##ATTR, RW, SHOW, STORE, CH9_##REG); \
	static IIO_DEVICE_ATTR(ch10_##ATTR, RW, SHOW, STORE, CH10_##REG); \
	static IIO_DEVICE_ATTR(ch11_##ATTR, RW, SHOW, STORE, CH11_##REG); 

// expands to:
//   &iio_dev_attr_ch0_<ATTR>.dev_attr.attr,
//   &iio_dev_attr_ch1_<ATTR>.dev_attr.attr,
//    ::   ::
//   &iio_dev_attr_ch31_<ATTR>.dev_attr.attr,
// example:
//   IIO_ATTR_ALL_CH(gain_tx1)
//     expansion:
//     &iio_dev_attr_ch0_gain_tx1.dev_attr.attr,
//     &iio_dev_attr_ch1_gain_tx1.dev_attr.attr,
//      ::   ::
//     &iio_dev_attr_ch31_gain_tx1.dev_attr.attr
#define IIO_ATTR_ALL_CH(ATTR) \
	&iio_dev_attr_ch0_##ATTR.dev_attr.attr, \
	&iio_dev_attr_ch1_##ATTR.dev_attr.attr, \
	&iio_dev_attr_ch2_##ATTR.dev_attr.attr, \
	&iio_dev_attr_ch3_##ATTR.dev_attr.attr, \
	&iio_dev_attr_ch4_##ATTR.dev_attr.attr, \
	&iio_dev_attr_ch5_##ATTR.dev_attr.attr, \
	&iio_dev_attr_ch6_##ATTR.dev_attr.attr, \
	&iio_dev_attr_ch7_##ATTR.dev_attr.attr, \
	&iio_dev_attr_ch8_##ATTR.dev_attr.attr, \
	&iio_dev_attr_ch9_##ATTR.dev_attr.attr, \
	&iio_dev_attr_ch10_##ATTR.dev_attr.attr, \
	&iio_dev_attr_ch11_##ATTR.dev_attr.attr

enum chan_num{
	REG_ALL_CH(REG_TX_DAB_CHANNEL_FREQUENCY),	// being expanded for all channels
	REG_ALL_CH(REG_TX1_DAB_CHANNEL_GAIN),	// being expanded for all channels
	REG_ALL_CH(REG_TX2_DAB_CHANNEL_GAIN),	// being expanded for all channels
	REG_ALL_CH(REG_DAB_RSSI),	// being expanded for all channels
	REG_ALL_CH(REG_DAB_MUTE),	// being expanded for all channels
	REG_ALL_CH(REG_DAB_RESYNCS),	// being expanded for all channels
	REG_ALL_CH(REG_DAB_SYNC_CORR),	// being expanded for all channels
	REG_ALL_CH(REG_DAB_FREQ_ERR),	// being expanded for all channels
	REG_ALL_CH(REG_MOD_FRAMES_SINCE_REQ),	// being expanded for all channels
	REG_ALL_CH(REG_DEMOD_FRAMES_SINCE_SOT),	// being expanded for all channels
	REG_ALL_CH(REG_UNDERRUN_FRAMES_SINCE_RESET),	// being expanded for all channels
	REG_ALL_CH(REG_DAB_MU2_PRIO),	// being expanded for all channels
	REG_DSP_VERSION,
	REG_ADC1_PEAK_HOLD_VAL,
	REG_ADC2_PEAK_HOLD_VAL,
	REG_ADC_BER_ALTERNATE,
	REG_ADC_BER_CHECKER,
	REG_RX_DAB_BAND_BURST_LENGTH,
	REG_BURST_PERIOD,
	REG_BURST_PERIOD_SEQUENCER,
	//REG_RX_DAB_BAND_BURST_PERIOD,
	REG_RX_DAB_MONITOR_BURST_LENGTH,
	REG_RX_DAB_MONITOR_BURST_PERIOD,
	REG_RX_DAB_MONITOR_DISABLE_SYNC,
	REG_DAB_RESYNC_THRESHOLD,
	REG_DAB_SYNC_MAX_COUNTS,
	REG_DAB_SYNC_RELEASE_COUNTS,
	REG_DAB_SYNC_SATURATION_LPF,
	REG_DAB_SYNC_SATURATION_PROPORTIONAL,
	REG_DAB_SYNC_STROBE_ADJUST,
	REG_DAB_SYNC_FREQ_SCALAR,
	REG_DAB_AGC_TARGET_LEVEL,
	REG_DAB_AGC_MAX_GAIN,
	REG_DAB_AGC_SQUELCH,
	REG_DAB_EN_2X12,
	REG_DEMOD_SOURCE_CHANNEL,
	REG_DEMOD_COARSE_FREQ_ERR,
	REG_MONITOR_SOURCE_CHANNEL,
	REG_MOD_START_DELAY,
	REG_RX_DAB_CHANNEL_FREQUENCY,
	REG_RX_FM_MON_FREQUENCY,
	REG_TX_DAB_DDS_ENABLE,
	//REG_TX1_DAB_SEL_REP_MOD1_MOD2_MOD12,
	//REG_TX2_DAB_SEL_REP_MOD1_MOD2_MOD12,
	REG_RX_FM_BAND_BURST_LENGTH,
	//REG_RX_FM_BAND_BURST_PERIOD,
	REG_TX1_FM_BAND_GAIN,
	REG_TX2_FM_BAND_GAIN,
	REG_TX1_DAC_OVF,
	REG_TX2_DAC_OVF,
	REG_TX1_FM_PA_COMP_GAIN,
	REG_TX2_FM_PA_COMP_GAIN,
	REG_TX1_DAB_PA_COMP_GAIN,
	REG_TX2_DAB_PA_COMP_GAIN,
	//REG_TX1_FM_SEL_REP_MOD1_MOD2,
	//REG_TX2_FM_SEL_REP_MOD1_MOD2,
	REG_TX_FM_TESTTONE_FREQUENCY0,
	REG_TX_FM_TESTTONE_FREQUENCY1,
	REG_TX_FM_TESTTONE_FREQUENCY2,
	REG_TX_FM_TESTTONE_FREQUENCY3,
	REG_TX_FM_TESTTONE_AMPLITUDE0,
	REG_TX_FM_TESTTONE_AMPLITUDE1,
	REG_TX_FM_TESTTONE_AMPLITUDE2,
	REG_TX_FM_TESTTONE_AMPLITUDE3,
	REG_TX_DAB_TESTTONE_FREQUENCY0,
	REG_TX_DAB_TESTTONE_FREQUENCY1,
	REG_TX_DAB_TESTTONE_FREQUENCY2,
	REG_TX_DAB_TESTTONE_FREQUENCY3,
	REG_TX_DAB_TESTTONE_AMPLITUDE0,
	REG_TX_DAB_TESTTONE_AMPLITUDE1,
	REG_TX_DAB_TESTTONE_AMPLITUDE2,
	REG_TX_DAB_TESTTONE_AMPLITUDE3,
	//REG_TXBUF_ENABLE,
	REG_EN_DTF_SEQUENCER,
	REG_START_DTF_SEQUENCER,
	REG_TX_BUFFER_MASK,
	REG_RX_BUFFER_MASK,
	REG_TX_BUFFER_MUTE_CHANNEL_MASK,
	REG_TX_BUFFER_MUTE_LENGTH,
	REG_TX1_BUFFER_MUTES_FM_CHANNELS,
	REG_TX2_BUFFER_MUTES_FM_CHANNELS,
	REG_TX1_BUFFER_MUTES_DAB_CHANNELS,
	REG_TX2_BUFFER_MUTES_DAB_CHANNELS,
	REG_TX1_BUFFER_GAIN,
	REG_TX2_BUFFER_GAIN,
	REG_TX1_FM_AVG_PWR,
	REG_TX2_FM_AVG_PWR,
	REG_TX1_FM_PEAK_PWR,
	REG_TX2_FM_PEAK_PWR,
	REG_TX1_DAB_AVG_PWR,
	REG_TX2_DAB_AVG_PWR,
	REG_TX1_DAB_PEAK_PWR,
	REG_TX2_DAB_PEAK_PWR,
	//REG_FM_REP_SFP1_EN,
	//REG_FM_REP_SFP2_EN,
	//REG_FM_BI1_SFP1_EN,
	//REG_FM_BI1_SFP2_EN,
	//REG_FM_BI2_SFP1_EN,
	//REG_FM_BI2_SFP2_EN,
	//REG_10MS_SYNC_MU2_PRIO,
	REG_CPRI0_SYNC,
	REG_CPRI1_SYNC,
	REG_WATCHDOG_ENABLE,
	REG_WATCHDOG_TRIGGER,
	REG_SATURATION_MUTING_OCCURRENCE,
	//REG_EN_DL_TEST,
	//REG_DL_ORDER,
	//REG_DL_CPRI_CONTINOUS,
	//REG_DL_SYNC,
	REG_PPS_CLK_ERROR,
	REG_PPS_CLK_ERROR_NS,
	REG_PPS_CLK_ERROR_HZ,
	REG_PPS_DIRECTION_OUT_N_IN,
	REG_RX_SAMP_RATE_ADC,
	REG_GPSDO_LOCKED,
	REG_PPS_REFERENCE_FREQUENCY,
	REG_PPS_CLKS,
	REG_PPS_CNT,
	REG_RF_MUTE,
	REG_UNIT_ID,
	REG_BI0,
	REG_BI1,
	REG_BI2,
	REG_BI3,
	REG_IS_MU,
	REG_RANDOMNUMBER,
	REG_HASH,
	REG_CLK_CE
};

struct dras_fm_dab_adc_dac_state {
	struct iio_info		iio_info;
	void __iomem		*regs;
	struct mutex		lock;

	uint32_t		fs_adc;
	uint32_t		dab_band_ddc_phase;
	bool			gpsdo_locked;
  	uint32_t		pps_clk_error_ns;
  	uint32_t		pps_clk_error_hz;

	u32			gain_dab_tx[2*NB_OF_DAB_CHANNELS];
	u32			gain_dab_tx_reg[2*NB_OF_DAB_CHANNELS];
	u32			gain_fm_tx1;
	u32			gain_fm_tx2;
	u32			gain_fm_tx1_reg;
	u32			gain_fm_tx2_reg;
	u32			pa_fm_comp_gain_tx1;
	u32			pa_fm_comp_gain_tx2;
	u32			pa_dab_comp_gain_tx1;
	u32			pa_dab_comp_gain_tx2;
	u32			testtone_fm_ampl[4];
	u32			testtone_dab_ampl[4];
	bool			rf_mute;
	bool			is_remote;
	u32			fm_testtone_inc[5];
	bool		dab_en_2x12;
	u32			dab_mu2_priority;

	struct clk		*dsp_clk;
	struct gpio_desc	*clk_ce_gpio;
};

static void dras_fm_dab_adc_dac_write(struct dras_fm_dab_adc_dac_state *st, unsigned reg, u32 val)
{
	iowrite32(val, st->regs + reg);
}

static u32 dras_fm_dab_adc_dac_read(struct dras_fm_dab_adc_dac_state *st, unsigned reg)
{
	return ioread32(st->regs + reg);
}

static int dras_fm_dab_adc_dac_write_raw(struct iio_dev *indio_dev,
			       struct iio_chan_spec const *chan,
			       int val,
			       int val2,
			       long mask)
{
	int ret;

	mutex_lock(&indio_dev->mlock);

	switch (mask) {
	default:
		ret = -EINVAL;
	}

	mutex_unlock(&indio_dev->mlock);

	return ret;
}

static int dras_fm_dab_adc_dac_read_raw(struct iio_dev *indio_dev,
			   struct iio_chan_spec const *chan,
			   int *val,
			   int *val2,
			   long mask)
{
	int ret;

	mutex_lock(&indio_dev->mlock);

	switch (mask) {
	default:
		ret = -EINVAL;
	}

	mutex_unlock(&indio_dev->mlock);

	return ret;
}

static ssize_t dras_fm_dab_adc_dac_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t len)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct iio_dev_attr *this_attr = to_iio_dev_attr(attr);
	struct dras_fm_dab_adc_dac_state *st = iio_priv(indio_dev);
	long val;
	unsigned long uval;
	int ret, ret_b, i;
	u64 temp64;
	u32 temp32, temp32_1;
	u32 ch;
	int match;

	/* convert to long
	 * auto-detect decimal,
	 * octal (beginning with 0) and
	 * hexadecimal (beginning with 0x)
	 */
	ret = kstrtol(buf, 0, &val);
	ret_b = kstrtoul(buf, 0, &uval);
	if (ret < 0 && ret_b < 0)
		return ret & ret_b;
	ret = 0;

	/* channel registers */
	mutex_lock(&indio_dev->mlock);
	match = 0;
	for(ch=0; ch<NB_OF_DAB_CHANNELS; ch++){
		if((u32)this_attr->address == REG_CH(ch, REG_TX1_DAB_CHANNEL_GAIN)){
			match = 1;
			if(val<MIN_GAIN || val>MAX_GAIN){
				ret = -EINVAL;
				break;
			}
			st->gain_dab_tx[ch] = val;
			val = (st->pa_dab_comp_gain_tx1 * val)>>8;
			if(val>0xFFFF)
				val = 0xFFFF;
			st->gain_dab_tx_reg[ch] = val;
			if(!st->rf_mute){
				dras_fm_dab_adc_dac_write(st, ADDR_TX_DAB_GAIN(ch+1), val);
			}
			break;
		}
		else if((u32)this_attr->address == REG_CH(ch, REG_TX2_DAB_CHANNEL_GAIN)){
			match = 1;
			if(val<MIN_GAIN || val>MAX_GAIN){
				ret = -EINVAL;
				break;
			}
			st->gain_dab_tx[ch+NB_OF_DAB_CHANNELS] = val;
			val = (st->pa_dab_comp_gain_tx2 * val)>>8;
			if(val>0xFFFF)
				val = 0xFFFF;
			st->gain_dab_tx_reg[ch+NB_OF_DAB_CHANNELS] = val;
			if(!st->rf_mute){
				dras_fm_dab_adc_dac_write(st, ADDR_TX_DAB_GAIN(ch+1+NB_OF_DAB_CHANNELS), val);
			}
			break;
		}
		else if((u32)this_attr->address == REG_CH(ch, REG_DAB_MU2_PRIO)){
			match = 1;
			if(val<0 || val>1){
				ret = -EINVAL;
				break;
			}
			st->dab_mu2_priority &= ~(1<<ch);
			st->dab_mu2_priority |= ((uint32_t)val)<<(ch);
			temp32 = st->dab_mu2_priority;
			if(st->dab_en_2x12){
				temp32 |= st->dab_mu2_priority << 12;
			}
			else{
				temp32 |= st->dab_mu2_priority << 8;
				temp32 |= st->dab_mu2_priority << 16;
			}
			dras_fm_dab_adc_dac_write(st, ADDR_CPRI_CH_PRIO, temp32);
			break;
		}
		else if((u32)this_attr->address == REG_CH(ch, REG_TX_DAB_CHANNEL_FREQUENCY)){
			match = 1;
			if(val<MIN_DAB_FREQUENCY || val>MAX_DAB_FREQUENCY){
				ret = -EINVAL;
				break;
			}
			val += st->fs_adc>>1;
			temp64 = (u64)val << 25;
			temp64 = div_s64(temp64,st->fs_adc);
			val = (int)temp64 & 0x1FFFFFF;
			dras_fm_dab_adc_dac_write(st, ADDR_TX_DAB_DDSINC(ch), val);
			break;
		}
	}
	if(match){
		mutex_unlock(&indio_dev->mlock);
		return ret ? ret : len;
	}

	/* unique registers */
	switch ((u32)this_attr->address) {

	case REG_TX1_DAB_PA_COMP_GAIN:
		if(val<0 || val>0xFFFF){
			ret = -EINVAL;
			break;
		}
		st->pa_dab_comp_gain_tx1 = val;
		// testtone1
		temp32_1 = (st->testtone_dab_ampl[0]*46286)>>15; // val*10^(3/20)*2^15
		temp32_1 = (st->pa_dab_comp_gain_tx1 * temp32_1) >> 8;
		if(temp32_1>0xFFFF)
			temp32_1 = 0xFFFF;
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_DAB_TESTTONE0) & 0xFFFF;
		temp32 += temp32_1 << 16;
		dras_fm_dab_adc_dac_write(st, ADDR_DAB_TESTTONE0, temp32);
		// testtone2
		temp32_1 = (st->testtone_dab_ampl[1]*46286)>>15; // val*10^(3/20)*2^15
		temp32_1 = (st->pa_dab_comp_gain_tx1 * temp32_1) >> 8;
		if(temp32_1>0xFFFF)
			temp32_1 = 0xFFFF;
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_DAB_TESTTONE1) & 0xFFFF;
		temp32 += temp32_1 << 16;
		dras_fm_dab_adc_dac_write(st, ADDR_DAB_TESTTONE1, temp32);
		// txgain
		for(ch=0; ch<NB_OF_DAB_CHANNELS; ch++){
			st->gain_dab_tx_reg[ch] = (st->gain_dab_tx[ch] * st->pa_dab_comp_gain_tx1) >> 8;
			if(st->gain_dab_tx_reg[ch] > 0xFFFF)
				st->gain_dab_tx_reg[ch] = 0xFFFF;
			if(!st->rf_mute)
				dras_fm_dab_adc_dac_write(st, ADDR_TX_DAB_GAIN(ch+1), st->gain_dab_tx_reg[ch]);
		}
		break;
	case REG_TX2_DAB_PA_COMP_GAIN:
		if(val<0 || val>0xFFFF){
			ret = -EINVAL;
			break;
		}
		st->pa_dab_comp_gain_tx2 = val;
		// testtone1
		temp32_1 = (st->testtone_dab_ampl[2]*46286)>>15; // val*10^(3/20)*2^15
		temp32_1 = (st->pa_dab_comp_gain_tx2 * temp32_1) >> 8;
		if(temp32_1>0xFFFF)
			temp32_1 = 0xFFFF;
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_DAB_TESTTONE2) & 0xFFFF;
		temp32 += temp32_1 << 16;
		dras_fm_dab_adc_dac_write(st, ADDR_DAB_TESTTONE2, temp32);
		// testtone2
		temp32_1 = (st->testtone_dab_ampl[3]*46286)>>15; // val*10^(3/20)*2^15
		temp32_1 = (st->pa_dab_comp_gain_tx2 * temp32_1) >> 8;
		if(temp32_1>0xFFFF)
			temp32_1 = 0xFFFF;
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_DAB_TESTTONE3) & 0xFFFF;
		temp32 += temp32_1 << 16;
		dras_fm_dab_adc_dac_write(st, ADDR_DAB_TESTTONE3, temp32);
		// txgain
		for(ch=0; ch<NB_OF_DAB_CHANNELS; ch++){
			st->gain_dab_tx_reg[ch+NB_OF_DAB_CHANNELS] = (st->gain_dab_tx[ch+NB_OF_DAB_CHANNELS] * st->pa_dab_comp_gain_tx2) >> 8;
			if(st->gain_dab_tx_reg[ch+NB_OF_DAB_CHANNELS] > 0xFFFF)
				st->gain_dab_tx_reg[ch+NB_OF_DAB_CHANNELS] = 0xFFFF;
			if(!st->rf_mute)
				dras_fm_dab_adc_dac_write(st, ADDR_TX_DAB_GAIN(ch+1+NB_OF_DAB_CHANNELS), st->gain_dab_tx_reg[ch+NB_OF_DAB_CHANNELS]);
		}
		break;
	case REG_TX_DAB_DDS_ENABLE:
		if(val<0 || val>1){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDS_BI) & ~(0x1<<4);
		temp32 += (u32)val << 4;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_DAB_DDS_BI, temp32);
		break;
/*
	case REG_TX1_DAB_SEL_REP_MOD1_MOD2_MOD12:
		if(val<0 || val>3){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDS_BI) & ~(0x3<<0);
		temp32 += (u32)val << 0;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_DAB_DDS_BI, temp32);
		break;
	case REG_TX2_DAB_SEL_REP_MOD1_MOD2_MOD12:
		if(val<0 || val>3){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDS_BI) & ~(0x3<<2);
		temp32 += (u32)val << 2;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_DAB_DDS_BI, temp32);
		break;
*/
	case REG_RX_DAB_CHANNEL_FREQUENCY:
		if(val<MIN_DAB_FREQUENCY || val>MAX_DAB_FREQUENCY){
			ret = -EINVAL;
			break;
		}
		val = st->fs_adc - val;
		temp64 = (u64)val << 24;
		temp64 = div_s64(temp64,st->fs_adc);
		val = (int)temp64 & 0xFFFFFF;
		val = val | ((st->dab_band_ddc_phase & 0x3)<<24);
		dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_CHANNEL_FREQUENCY, val);
		break;
	case REG_RX_DAB_BAND_BURST_LENGTH:
		if(val<1 || val>0xFFFFFF){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_BAND_BURST_LENGTH) & 0xFF000000;
		temp32 += (u32)val;
		dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_BAND_BURST_LENGTH, temp32);
		break;
	case REG_BURST_PERIOD:
		if(val<1 || val>255){
			//ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_BURST_PERIODS) & 0xFFFFFF00;
		temp32 += (u32)val << 0;
		dras_fm_dab_adc_dac_write(st, ADDR_RX_BURST_PERIODS, temp32);
		break;
	case REG_BURST_PERIOD_SEQUENCER:
		if(val<1 || val>255){
			//ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_BURST_PERIODS) & 0xFFFF00FF;
		temp32 += (u32)val << 8;
		dras_fm_dab_adc_dac_write(st, ADDR_RX_BURST_PERIODS, temp32);
		break;
	case REG_RX_DAB_MONITOR_BURST_LENGTH:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_MONITOR_BURST_LENGTH, (u32)val);
		break;
	case REG_RX_DAB_MONITOR_BURST_PERIOD:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_MONITOR_BURST_PERIOD, (u32)val);
		break;
	case REG_RX_DAB_MONITOR_DISABLE_SYNC:
		if(st->is_remote)
			break;
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDS_BI) & ~(0x1 << 6);
		temp32 += ((u32)val & 0x1) << 6;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_DAB_DDS_BI, temp32);
		break;
	case REG_DAB_RESYNC_THRESHOLD:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_SYNC_SETTINGS) & ~(0x7 << 0);
		temp32 += ((u32)val & 0x7) << 0;
		dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_SYNC_SETTINGS, temp32);
		break;
	case REG_DAB_SYNC_MAX_COUNTS:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_SYNC_SETTINGS) & ~(0x7F << 3);
		temp32 += ((u32)val & 0x7F) << 3;
		dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_SYNC_SETTINGS, temp32);
		break;
	case REG_DAB_SYNC_RELEASE_COUNTS:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_SYNC_SETTINGS) & ~(0x3F << 10);
		temp32 += ((u32)val & 0x3F) << 10;
		dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_SYNC_SETTINGS, temp32);
		break;
	case REG_DAB_SYNC_SATURATION_LPF:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_SYNC_SETTINGS) & ~(0xF << 16);
		temp32 += ((u32)val & 0xF) << 16;
		dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_SYNC_SETTINGS, temp32);
		break;
	case REG_DAB_SYNC_SATURATION_PROPORTIONAL:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_SYNC_SETTINGS) & ~(0xF << 20);
		temp32 += ((u32)val & 0xF) << 20;
		dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_SYNC_SETTINGS, temp32);
		break;
	case REG_DAB_SYNC_STROBE_ADJUST:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_SYNC_SETTINGS) & ~(0xFF << 24);
		temp32 += (u32)(((int8_t)val & 0xFF) << 24);
		dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_SYNC_SETTINGS, temp32);
		break;
	case REG_DAB_SYNC_FREQ_SCALAR:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDS_BI) & ~(0x3 << 7);
		temp32 += (u32)(((int16_t)val & 0x3) << 7);
		dras_fm_dab_adc_dac_write(st, ADDR_TX_DAB_DDS_BI, temp32);
		break;
	case REG_DAB_AGC_TARGET_LEVEL:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		if(val<0 || val>65535){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_AGC_SETTINGS) & ~(0xFFFF << 16);
		temp32 += (u32)(val << 16);
		dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_AGC_SETTINGS, temp32);
		break;
	case REG_DAB_AGC_MAX_GAIN:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		if(val<0 || val>65535){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_AGC_SETTINGS) & ~0xFFFF;
		temp32 += (u32)val;
		dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_AGC_SETTINGS, temp32);
		break;
	case REG_DAB_AGC_SQUELCH:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		if(val<0 || val>65535){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_AGC_SQUELCH) & ~0xFFFF;
		temp32 += (u32)val;
		dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_AGC_SQUELCH, temp32);
		break;
	case REG_MOD_START_DELAY:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_BLOCK_MOD_STARTTDELAY) & ~0x3FFFF;
		temp32 += (u32)val & 0x3FFFF;
		dras_fm_dab_adc_dac_write(st, ADDR_BLOCK_MOD_STARTTDELAY, temp32);
		break;
	case REG_DAB_EN_2X12:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		st->dab_en_2x12 = (bool)val;
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDS_BI) & ~(0x1 << 17);
		temp32 += ((u32)val & 0x1) << 17;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_DAB_DDS_BI, temp32);
		temp32 = st->dab_mu2_priority;
		if(st->dab_en_2x12){
			temp32 |= st->dab_mu2_priority << 12;
		}
		else{
			temp32 |= st->dab_mu2_priority << 8;
			temp32 |= st->dab_mu2_priority << 16;
		}
		dras_fm_dab_adc_dac_write(st, ADDR_CPRI_CH_PRIO, temp32);
		break;
	case REG_DEMOD_SOURCE_CHANNEL:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		if(val<0 || val>11){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDS_BI) & ~(0xF << 13);
		temp32 += (u32)val << 13;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_DAB_DDS_BI, temp32);
		break;
	case REG_MONITOR_SOURCE_CHANNEL:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		if(val<0 || val>63){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDS_BI) & ~(0x3F << 23);
		temp32 += (u32)val << 23;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_DAB_DDS_BI, temp32);
		break;
	case REG_TX1_FM_BAND_GAIN:
		if(val<MIN_GAIN || val>MAX_GAIN){
			ret = -EINVAL;
			break;
		}
		st->gain_fm_tx1 = val;
		st->gain_fm_tx1_reg = (st->pa_fm_comp_gain_tx1 * val)>>8;
		if(st->gain_fm_tx1_reg > 0xFFFF)
			st->gain_fm_tx1_reg = 0xFFFF;
		if(st->rf_mute)
			break;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_FM_BAND_GAIN,
				(st->gain_fm_tx2_reg << 16) | st->gain_fm_tx1_reg);
		break;
	case REG_TX2_FM_BAND_GAIN:
		if(val<MIN_GAIN || val>MAX_GAIN){
			ret = -EINVAL;
			break;
		}
		st->gain_fm_tx2 = val;
		st->gain_fm_tx2_reg = (st->pa_fm_comp_gain_tx2 * val)>>8;
		if(st->gain_fm_tx2_reg > 0xFFFF)
			st->gain_fm_tx2_reg = 0xFFFF;
		if(st->rf_mute)
			break;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_FM_BAND_GAIN,
				(st->gain_fm_tx2_reg << 16) | st->gain_fm_tx1_reg);
		break;
	case REG_TX1_BUFFER_GAIN:
		if(val<0 || val>0xFFFF){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_BUFFER_GAIN12) & ~0xFFFF;
		temp32 += (u32)val;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_BUFFER_GAIN12, temp32);
		break;
	case REG_TX2_BUFFER_GAIN:
		if(val<0 || val>0xFFFF){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_BUFFER_GAIN12) & 0xFFFF;
		temp32 += (u32)val << 16;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_BUFFER_GAIN12, temp32);
		break;
/*
	case REG_FM_REP_SFP1_EN:
		if(val<0 || val>1){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_CPRI_CH_PRIO) & ~(1<<24);
		temp32 += ((uint32_t)val)<<(24);
		dras_fm_dab_adc_dac_write(st, ADDR_CPRI_CH_PRIO, temp32);
		break;
	case REG_FM_REP_SFP2_EN:
		if(val<0 || val>1){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_CPRI_CH_PRIO) & ~(1<<25);
		temp32 += ((uint32_t)val)<<(25);
		dras_fm_dab_adc_dac_write(st, ADDR_CPRI_CH_PRIO, temp32);
		break;
	case REG_FM_BI1_SFP1_EN:
		if(val<0 || val>1){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_CPRI_CH_PRIO) & ~(1<<26);
		temp32 += ((uint32_t)val)<<(26);
		dras_fm_dab_adc_dac_write(st, ADDR_CPRI_CH_PRIO, temp32);
		break;
	case REG_FM_BI1_SFP2_EN:
		if(val<0 || val>1){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_CPRI_CH_PRIO) & ~(1<<27);
		temp32 += ((uint32_t)val)<<(27);
		dras_fm_dab_adc_dac_write(st, ADDR_CPRI_CH_PRIO, temp32);
		break;
	case REG_FM_BI2_SFP1_EN:
		if(val<0 || val>1){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_CPRI_CH_PRIO) & ~(1<<28);
		temp32 += ((uint32_t)val)<<(28);
		dras_fm_dab_adc_dac_write(st, ADDR_CPRI_CH_PRIO, temp32);
		break;
	case REG_FM_BI2_SFP2_EN:
		if(val<0 || val>1){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_CPRI_CH_PRIO) & ~(1<<29);
		temp32 += ((uint32_t)val)<<(29);
		dras_fm_dab_adc_dac_write(st, ADDR_CPRI_CH_PRIO, temp32);
		break;
	case REG_10MS_SYNC_MU2_PRIO:
		if(val<0 || val>1){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_CPRI_CH_PRIO) & ~(1<<30);
		temp32 += ((uint32_t)val)<<(30);
		dras_fm_dab_adc_dac_write(st, ADDR_CPRI_CH_PRIO, temp32);
		break;
*/
	case REG_TX1_FM_PA_COMP_GAIN:
		if(val<0 || val>0xFFFF){
			ret = -EINVAL;
			break;
		}
		st->pa_fm_comp_gain_tx1 = val;
		// testtones
		temp32 = 0;
		for(i=0; i<=1; i++){
			temp32_1 = (st->pa_fm_comp_gain_tx1 * st->testtone_fm_ampl[i]) >> 8;
			if(temp32_1>0xFFFF)
				temp32_1 = 0xFFFF;
			temp32 += temp32_1 << (i*16);
		}
		dras_fm_dab_adc_dac_write(st, ADDR_TX_FM_TESTTONE_AMPL21, temp32);
		// txgain
		st->gain_fm_tx1_reg = (st->gain_fm_tx1 * val)>>8;
		if(st->gain_fm_tx1_reg > 0xFFFF)
			st->gain_fm_tx1_reg = 0xFFFF;
		if(st->rf_mute)
			break;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_FM_BAND_GAIN,
			(st->gain_fm_tx2_reg << 16) | st->gain_fm_tx1_reg);
		break;
	case REG_TX2_FM_PA_COMP_GAIN:
		if(val<0 || val>0xFFFF){
			ret = -EINVAL;
			break;
		}
		st->pa_fm_comp_gain_tx2 = val;
		// testtones
		temp32 = 0;
		for(i=0; i<=1; i++){
			temp32_1 = (st->pa_fm_comp_gain_tx2 * st->testtone_fm_ampl[i+2]) >> 8;
			if(temp32_1>0xFFFF)
				temp32_1 = 0xFFFF;
			temp32 += temp32_1 << (i*16);
		}
		dras_fm_dab_adc_dac_write(st, ADDR_TX_FM_TESTTONE_AMPL43, temp32);
		// txgain
		st->gain_fm_tx2_reg = (st->gain_fm_tx2 * val)>>8;
		if(st->gain_fm_tx2_reg > 0xFFFFF)
			st->gain_fm_tx2_reg = 0xFFFF;
		if(st->rf_mute)
			break;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_FM_BAND_GAIN,
			(st->gain_fm_tx2_reg << 16) | st->gain_fm_tx1_reg);
		break;
/*
	case REG_TX1_FM_SEL_REP_MOD1_MOD2:
		if(val<0 || val>2){
			ret = -EINVAL;
			break;
		}
		if(val>=1)
			val+=1;
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_FM_SEL) & ~0x3;
		temp32 += (u32)val;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_FM_SEL, temp32);
		break;
	case REG_TX2_FM_SEL_REP_MOD1_MOD2:
		if(val<0 || val>2){
			ret = -EINVAL;
			break;
		}
		if(val>=1)
			val+=1;
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_FM_SEL) & ~(0x3 << 2);
		temp32 += (u32)val << 2;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_FM_SEL, temp32);
		break;
*/
	case REG_TX_FM_TESTTONE_FREQUENCY0:
		if(val<MIN_FM_FREQUENCY || val>MAX_FM_FREQUENCY){
			ret = -EINVAL;
			break;
		}
		temp64 = (u64)st->fs_adc * 15;
		temp64 = div_s64(temp64,44); // fm_f_mix = clk*15/44
		val -= (int)temp64;
		val = -val;
		val = 3*val;
		temp64 = (u64)val << 18;
		temp64 = div_s64(temp64,st->fs_adc);
		temp32 = (u32)temp64 & 0xFFFF;
		st->fm_testtone_inc[0] = temp32;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_FM_TESTTONE_DDSINC21(0), temp32);
		break;
	case REG_TX_FM_TESTTONE_FREQUENCY1:
		if(val<MIN_FM_FREQUENCY || val>MAX_FM_FREQUENCY){
			ret = -EINVAL;
			break;
		}
		temp64 = (u64)st->fs_adc * 15;
		temp64 = div_s64(temp64,44); // fm_f_mix = clk*15/44
		val -= (int)temp64;
		val = -val;
		val = 3*val;
		temp64 = (u64)val << 18;
		temp64 = div_s64(temp64,st->fs_adc);
		temp32 = (u32)temp64 & 0xFFFF;
		st->fm_testtone_inc[1] = temp32;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_FM_TESTTONE_DDSINC21(1), temp32);
		break;
	case REG_TX_FM_TESTTONE_FREQUENCY2:
		if(val<MIN_FM_FREQUENCY || val>MAX_FM_FREQUENCY){
			ret = -EINVAL;
			break;
		}
		temp64 = (u64)st->fs_adc * 15;
		temp64 = div_s64(temp64,44); // fm_f_mix = clk*15/44
		val -= (int)temp64;
		val = -val;
		val = 3*val;
		temp64 = (u64)val << 18;
		temp64 = div_s64(temp64,st->fs_adc);
		temp32 = (u32)temp64 & 0xFFFF;
		st->fm_testtone_inc[2] = temp32;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_FM_TESTTONE_DDSINC21(2), temp32);
		break;
	case REG_TX_FM_TESTTONE_FREQUENCY3:
		if(val<MIN_FM_FREQUENCY || val>MAX_FM_FREQUENCY){
			ret = -EINVAL;
			break;
		}
		temp64 = (u64)st->fs_adc * 15;
		temp64 = div_s64(temp64,44); // fm_f_mix = clk*15/44
		val -= (int)temp64;
		val = -val;
		val = 3*val;
		temp64 = (u64)val << 18;
		temp64 = div_s64(temp64,st->fs_adc);
		temp32 = (u32)temp64 & 0xFFFF;
		st->fm_testtone_inc[3] = temp32;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_FM_TESTTONE_DDSINC21(3), temp32);
		break;
	case REG_RX_FM_MON_FREQUENCY:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		if(val<MIN_FM_FREQUENCY || val>MAX_FM_FREQUENCY){
			ret = -EINVAL;
			break;
		}
		temp64 = (u64)st->fs_adc * 15;
		temp64 = div_s64(temp64,44); // fm_f_mix = clk*15/44
		val -= (int)temp64;
		val = -val;
		val = 3*val;
		temp64 = (u64)val << 18;
		temp64 = div_s64(temp64,st->fs_adc);
		temp32 = (int)temp64 & 0xFFFF;
		st->fm_testtone_inc[4] = temp32;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_FM_TESTTONE_DDSINC21(11), temp32);
		break;
	case REG_TX_FM_TESTTONE_AMPLITUDE0:
		if(val<MIN_GAIN || val>MAX_GAIN){
			ret = -EINVAL;
			break;
		}
		st->testtone_fm_ampl[0] = val;
		val = (st->pa_fm_comp_gain_tx1 * val) >> 8;
		if(val>0xFFFF)
			val = 0xFFFF;
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_FM_TESTTONE_AMPL21) & 0xFFFF0000;
		temp32 += val;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_FM_TESTTONE_AMPL21, temp32);
		break;
	case REG_TX_FM_TESTTONE_AMPLITUDE1:
		if(val<MIN_GAIN || val>MAX_GAIN){
			ret = -EINVAL;
			break;
		}
		st->testtone_fm_ampl[1] = val;
		val = (st->pa_fm_comp_gain_tx1 * val) >> 8;
		if(val>0xFFFF)
			val = 0xFFFF;
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_FM_TESTTONE_AMPL21) & 0xFFFF;
		temp32 += val << 16;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_FM_TESTTONE_AMPL21, temp32);
		break;
	case REG_TX_FM_TESTTONE_AMPLITUDE2:
		if(val<MIN_GAIN || val>MAX_GAIN){
			ret = -EINVAL;
			break;
		}
		st->testtone_fm_ampl[2] = val;
		val = (st->pa_fm_comp_gain_tx2 * val) >> 8;
		if(val>0xFFFF)
			val = 0xFFFF;
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_FM_TESTTONE_AMPL43) & 0xFFFF0000;
		temp32 += (u32)val;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_FM_TESTTONE_AMPL43, temp32);
		break;
	case REG_TX_FM_TESTTONE_AMPLITUDE3:
		if(val<MIN_GAIN || val>MAX_GAIN){
			ret = -EINVAL;
			break;
		}
		st->testtone_fm_ampl[3] = val;
		val = (st->pa_fm_comp_gain_tx2 * val) >> 8;
		if(val>0xFFFF)
			val = 0xFFFF;
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_FM_TESTTONE_AMPL43) & 0xFFFF;
		temp32 += (u32)val << 16;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_FM_TESTTONE_AMPL43, temp32);
		break;
	case REG_TX_DAB_TESTTONE_FREQUENCY0:
		if(val<MIN_DAB_FREQUENCY || val>MAX_DAB_FREQUENCY){
			ret = -EINVAL;
			break;
		}
		val += st->fs_adc>>1;
		temp64 = (u64)val << 16;
		temp64 = div_s64(temp64,st->fs_adc);
		val = (int)temp64 & 0xFFFF;
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_DAB_TESTTONE0) & 0xFFFF0000;
		temp32 += (u32)val;
		dras_fm_dab_adc_dac_write(st, ADDR_DAB_TESTTONE0, temp32);
		break;
	case REG_TX_DAB_TESTTONE_FREQUENCY1:
		if(val<MIN_DAB_FREQUENCY || val>MAX_DAB_FREQUENCY){
			ret = -EINVAL;
			break;
		}
		val += st->fs_adc>>1;
		temp64 = (u64)val << 16;
		temp64 = div_s64(temp64,st->fs_adc);
		val = (int)temp64 & 0xFFFF;
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_DAB_TESTTONE1) & 0xFFFF0000;
		temp32 += (u32)val;
		dras_fm_dab_adc_dac_write(st, ADDR_DAB_TESTTONE1, temp32);
		break;
	case REG_TX_DAB_TESTTONE_FREQUENCY2:
		if(val<MIN_DAB_FREQUENCY || val>MAX_DAB_FREQUENCY){
			ret = -EINVAL;
			break;
		}
		val += st->fs_adc>>1;
		temp64 = (u64)val << 16;
		temp64 = div_s64(temp64,st->fs_adc);
		val = (int)temp64 & 0xFFFF;
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_DAB_TESTTONE2) & 0xFFFF0000;
		temp32 += (u32)val;
		dras_fm_dab_adc_dac_write(st, ADDR_DAB_TESTTONE2, temp32);
		break;
	case REG_TX_DAB_TESTTONE_FREQUENCY3:
		if(val<MIN_DAB_FREQUENCY || val>MAX_DAB_FREQUENCY){
			ret = -EINVAL;
			break;
		}
		val += st->fs_adc>>1;
		temp64 = (u64)val << 16;
		temp64 = div_s64(temp64,st->fs_adc);
		val = (int)temp64 & 0xFFFF;
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_DAB_TESTTONE3) & 0xFFFF0000;
		temp32 += (u32)val;
		dras_fm_dab_adc_dac_write(st, ADDR_DAB_TESTTONE3, temp32);
		break;
	case REG_TX_DAB_TESTTONE_AMPLITUDE0:
		if(val<0 || val>46286){
			ret = -EINVAL;
			break;
		}
		st->testtone_dab_ampl[0] = val;
		val = ((u32)val*46286)>>15; // val*10^(3/20)*2^15
		val = (st->pa_dab_comp_gain_tx1 * val) >> 8;
		if(val>0xFFFF)
			val = 0xFFFF;
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_DAB_TESTTONE0) & 0xFFFF;
		temp32 += (u32)val << 16;
		dras_fm_dab_adc_dac_write(st, ADDR_DAB_TESTTONE0, temp32);
		break;
	case REG_TX_DAB_TESTTONE_AMPLITUDE1:
		if(val<0 || val>46286){
			ret = -EINVAL;
			break;
		}
		st->testtone_dab_ampl[1] = val;
		val = ((u32)val*46286)>>15; // val*10^(3/20)*2^15
		val = (st->pa_dab_comp_gain_tx1 * val) >> 8;
		if(val>0xFFFF)
			val = 0xFFFF;
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_DAB_TESTTONE1) & 0xFFFF;
		temp32 += (u32)val << 16;
		dras_fm_dab_adc_dac_write(st, ADDR_DAB_TESTTONE1, temp32);
		break;
	case REG_TX_DAB_TESTTONE_AMPLITUDE2:
		if(val<0 || val>46286){
			ret = -EINVAL;
			break;
		}
		st->testtone_dab_ampl[2] = val;
		val = ((u32)val*46286)>>15; // val*10^(3/20)*2^15
		val = (st->pa_dab_comp_gain_tx2 * val) >> 8;
		if(val>0xFFFF)
			val = 0xFFFF;
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_DAB_TESTTONE2) & 0xFFFF;
		temp32 += (u32)val << 16;
		dras_fm_dab_adc_dac_write(st, ADDR_DAB_TESTTONE2, temp32);
		break;
	case REG_TX_DAB_TESTTONE_AMPLITUDE3:
		if(val<0 || val>46286){
			ret = -EINVAL;
			break;
		}
		st->testtone_dab_ampl[3] = val;
		val = ((u32)val*46286)>>15; // val*10^(3/20)*2^15
		val = (st->pa_dab_comp_gain_tx2 * val) >> 8;
		if(val>0xFFFF)
			val = 0xFFFF;
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_DAB_TESTTONE3) & 0xFFFF;
		temp32 += (u32)val << 16;
		dras_fm_dab_adc_dac_write(st, ADDR_DAB_TESTTONE3, temp32);
		break;
	case REG_RX_FM_BAND_BURST_LENGTH:
		if(val<1 || val>0xFFFFFF){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_FM_BAND_BURST_LENGTH) & 0xFF000000;
		temp32 += (u32)val;
		dras_fm_dab_adc_dac_write(st, ADDR_RX_FM_BAND_BURST_LENGTH, temp32);
		break;
/*
	case REG_RX_FM_BAND_BURST_PERIOD:
		if(val<1 || val>255){
			//ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_FM_BAND_BURST_LENGTH) & 0xFFFFFF;
		temp32 += (u32)val << 24;
		dras_fm_dab_adc_dac_write(st, ADDR_RX_FM_BAND_BURST_LENGTH, temp32);
		break;
*/
	case REG_WATCHDOG_ENABLE:
		if(val<0 || val>1){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_WATCHDOG) & ~(0x1<<2);
		temp32 += (u32)val << 2;
		dras_fm_dab_adc_dac_write(st, ADDR_WATCHDOG, temp32);
		break;
/*
	case REG_TXBUF_ENABLE:
		if(val<0 || val>1){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_WATCHDOG) & ~(0x1<<0);
		temp32 += (u32)val << 0;
		dras_fm_dab_adc_dac_write(st, ADDR_WATCHDOG, temp32);
		break;
*/
	case REG_TX_BUFFER_MASK:
		dras_fm_dab_adc_dac_write(st, ADDR_TX_BUFFER_MASK, (u32)uval);
		break;
	case REG_RX_BUFFER_MASK:
		dras_fm_dab_adc_dac_write(st, ADDR_RX_BUFFER_MASK, (u32)uval);
		break;
	case REG_TX_BUFFER_MUTE_CHANNEL_MASK:
		if(val<0 || val>0xFFFFFF){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_BUFFER_MUTE_CHANNEL_MASK) & 0xFF000000;
		temp32 += (u32)val;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_BUFFER_MUTE_CHANNEL_MASK, temp32);
		break;
	case REG_TX_BUFFER_MUTE_LENGTH:
		dras_fm_dab_adc_dac_write(st, ADDR_TX_BUFFER_MUTE_LENGTH, (u32)uval);
		break;
	case REG_EN_DTF_SEQUENCER:
		if(val<0 || val>3){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_BAND_BURST_LENGTH) & ~(0x3<<28);
		temp32 += (u32)val << 28;
		dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_BAND_BURST_LENGTH, temp32);
		break;
	case REG_START_DTF_SEQUENCER:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		if(val<0 || val>1){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_BAND_BURST_LENGTH) & ~(0x1<<30);
		temp32 += (u32)val << 30;
		dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_BAND_BURST_LENGTH, temp32);
		break;
	case REG_TX1_BUFFER_MUTES_FM_CHANNELS:
		if(val<0 || val>1){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_BAND_BURST_LENGTH) & ~(0x1<<26);
		temp32 += (u32)val << 26;
		dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_BAND_BURST_LENGTH, temp32);
		break;
	case REG_TX2_BUFFER_MUTES_FM_CHANNELS:
		if(val<0 || val>1){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_BAND_BURST_LENGTH) & ~(0x1<<27);
		temp32 += (u32)val << 27;
		dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_BAND_BURST_LENGTH, temp32);
		break;
	case REG_TX1_BUFFER_MUTES_DAB_CHANNELS:
		if(val<0 || val>1){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_BAND_BURST_LENGTH) & ~(0x1<<24);
		temp32 += (u32)val << 24;
		dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_BAND_BURST_LENGTH, temp32);
		break;
	case REG_TX2_BUFFER_MUTES_DAB_CHANNELS:
		if(val<0 || val>1){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_BAND_BURST_LENGTH) & ~(0x1<<25);
		temp32 += (u32)val << 25;
		dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_BAND_BURST_LENGTH, temp32);
		break;
	case REG_WATCHDOG_TRIGGER:
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_WATCHDOG) & ~(0x1<<3);
		temp32 += 1 << 3;
		dras_fm_dab_adc_dac_write(st, ADDR_WATCHDOG, temp32);
		temp32 &= ~(1 << 3);
		dras_fm_dab_adc_dac_write(st, ADDR_WATCHDOG, temp32);
		break;
	case REG_SATURATION_MUTING_OCCURRENCE:
		if(val<0 || val>4095){
			val=4095;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_WATCHDOG) & ~(0xfff<<4);
		temp32 += (u32)val << 4;
		dras_fm_dab_adc_dac_write(st, ADDR_WATCHDOG, temp32);
		break;
/*
	case REG_EN_DL_TEST:
		if(val<0 || val>1){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDS_BI) & ~(0x1<<5);
		temp32 += (u32)val << 5;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_DAB_DDS_BI, temp32);
		break;
*/
	case REG_PPS_CLK_ERROR_NS:
		st->pps_clk_error_ns = (u32)val;
		break;
	case REG_PPS_CLK_ERROR_HZ:
		st->pps_clk_error_hz = (u32)val;
		break;
	case REG_PPS_DIRECTION_OUT_N_IN:
		if(val<0 || val>1){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_PPS_SETTINGS) & ~(1<<29);
		temp32 += (u32)val<<29;
		dras_fm_dab_adc_dac_write(st, ADDR_PPS_SETTINGS, temp32);
		break;
	case REG_PPS_REFERENCE_FREQUENCY:
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_PPS_SETTINGS) & ~(0x1FFFFFFF);
		temp32 += (u32)val & 0x1FFFFFFF;
		dras_fm_dab_adc_dac_write(st, ADDR_PPS_SETTINGS, temp32);
		break;
	case REG_GPSDO_LOCKED:
		st->gpsdo_locked = (u32)val & 0x1;
		break;
	case REG_RF_MUTE:
		if((bool)val == st->rf_mute){
			break;
		}
		st->rf_mute = (bool)val;
		if(st->rf_mute){
			for(ch=0; ch<(2*NB_OF_DAB_CHANNELS); ch++){
				dras_fm_dab_adc_dac_write(st, ADDR_TX_DAB_GAIN(ch+1), 0);
			}
			dras_fm_dab_adc_dac_write(st, ADDR_TX_FM_BAND_GAIN, 0);
		}else{
			for(ch=0; ch<(2*NB_OF_DAB_CHANNELS); ch++){
				dras_fm_dab_adc_dac_write(st, ADDR_TX_DAB_GAIN(ch+1), st->gain_dab_tx_reg[ch]);
			}
			dras_fm_dab_adc_dac_write(st, ADDR_TX_FM_BAND_GAIN,
					(st->gain_fm_tx2_reg << 16) | st->gain_fm_tx1_reg);
		}
		break;
	case REG_UNIT_ID:
		if(val<0 || val>31){
			ret = -EINVAL;
			break;
		}
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDS_BI) & ~(0x1F<<18);
		temp32 += (u32)val<<18;
		dras_fm_dab_adc_dac_write(st, ADDR_TX_DAB_DDS_BI, temp32);
		break;
	case REG_BI0:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		dras_fm_dab_adc_dac_write(st, ADDR_BI0, (u32)uval);
		break;
	case REG_BI1:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		dras_fm_dab_adc_dac_write(st, ADDR_BI1, (u32)uval);
		break;
	case REG_BI2:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		dras_fm_dab_adc_dac_write(st, ADDR_BI2, (u32)uval);
		break;
	case REG_BI3:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		dras_fm_dab_adc_dac_write(st, ADDR_BI3, (u32)uval);
		break;
	case REG_HASH:
		if(st->is_remote){
			ret = -ENODEV;
			break;
		}
		dras_fm_dab_adc_dac_write(st, ADDR_HASH, (u32)val);
		break;
	case REG_CLK_CE:
		if (!st->clk_ce_gpio) {
			ret = -ENODEV;
			break;
		}
		gpiod_set_value(st->clk_ce_gpio, (u32)val);
		break;
	default:
		ret = -ENODEV;
		break;
	}
	mutex_unlock(&indio_dev->mlock);

	return ret ? ret : len;
}

static ssize_t dras_fm_dab_adc_dac_show(struct device *dev,
			struct device_attribute *attr,
			char *buf)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct iio_dev_attr *this_attr = to_iio_dev_attr(attr);
	struct dras_fm_dab_adc_dac_state *st = iio_priv(indio_dev);
	int val;
	int ret = 0;
	u64 temp64;
	u32 ch, temp32;
	int match;
	int64_t freq_err;

	/* channel registers */
	mutex_lock(&indio_dev->mlock);
	match = 0;
	for(ch=0; ch<NB_OF_DAB_CHANNELS; ch++){
		if((u32)this_attr->address == REG_CH(ch, REG_TX1_DAB_CHANNEL_GAIN)){
			match = 1;
			val = st->gain_dab_tx[ch];
			break;
		}
		else if((u32)this_attr->address == REG_CH(ch, REG_TX2_DAB_CHANNEL_GAIN)){
			match = 1;
			val = st->gain_dab_tx[ch+NB_OF_DAB_CHANNELS];
			break;
		}
		else if((u32)this_attr->address == REG_CH(ch, REG_TX_DAB_CHANNEL_FREQUENCY)){
			match = 1;
			val = dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDSINC(ch)) & 0x1FFFFFF;

			temp64 = (u64)val * st->fs_adc;
			val = (u32)(temp64 >> 25);
			val += st->fs_adc>>1;
			break;
		}
		else if((u32)this_attr->address == REG_CH(ch, REG_DAB_RSSI)){
			match = 1;
			val = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_SYNC_RSSI(ch)) & 0xFFFFF;
			break;
		}
		else if((u32)this_attr->address == REG_CH(ch, REG_DAB_MUTE)){
			match = 1;
			val = dras_fm_dab_adc_dac_read(st, ADDR_DAB_MUTE);
			val = (val >> ch) & 1;
			break;
		}
		else if((u32)this_attr->address == REG_CH(ch, REG_DAB_RESYNCS)){
			match = 1;
			val = (dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_SYNC_RSSI(ch)) >>20) & 0xF;
			break;
		}
		else if((u32)this_attr->address == REG_CH(ch, REG_DAB_SYNC_CORR)){
			match = 1;
			val = (int8_t)((dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_SYNC_RSSI(ch)) >>24) & 0xFF);
			break;
		}
		else if((u32)this_attr->address == REG_CH(ch, REG_DAB_FREQ_ERR)){
			match = 1;
			switch(ch / 4){
			case 0:
				val = (int8_t)((dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_FREQ_ERR_0TO3) >>((ch % 4)*8)) & 0xFF);
				break;
			case 1:
				val = (int8_t)((dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_FREQ_ERR_4TO7) >>((ch % 4)*8)) & 0xFF);
				break;
			case 2:
				val = (int8_t)((dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_FREQ_ERR_8TO11) >>((ch % 4)*8)) & 0xFF);
				break;
			default:
				break;
			}
			freq_err = (int64_t)val * st->fs_adc;
			val = (int)(freq_err >> 25);
			break;
		}else if((u32)this_attr->address == REG_CH(ch, REG_DAB_MU2_PRIO)){
			match = 1;
			val = st->dab_mu2_priority;
			break;
		}else if((u32)this_attr->address == REG_CH(ch, REG_MOD_FRAMES_SINCE_REQ)){
			match = 1;
			val = dras_fm_dab_adc_dac_read(st, ADDR_BLOCK_MOD_FRAMES_SINCE_REQ(ch));
			break;
		}else if((u32)this_attr->address == REG_CH(ch, REG_DEMOD_FRAMES_SINCE_SOT)){
			match = 1;
			val = dras_fm_dab_adc_dac_read(st, ADDR_BLOCK_DEMOD_FRAMES_SINCE_SOT(ch));
			break;
		}else if((u32)this_attr->address == REG_CH(ch, REG_UNDERRUN_FRAMES_SINCE_RESET)){
			match = 1;
			val = dras_fm_dab_adc_dac_read(st, ADDR_BLOCK_UNDERRUN_FRAMES_SINCE_RST(ch));
			break;
		}
	}
	if(match){
		mutex_unlock(&indio_dev->mlock);
		if(ret==0)
			ret = sprintf(buf, "%d\n", val);
		return ret;
	}

	/* unique registers */
	switch ((u32)this_attr->address) {
	case REG_DSP_VERSION:
		val = dras_fm_dab_adc_dac_read(st, ADDR_DSP_VERSION);
		break;
	case REG_RX_SAMP_RATE_ADC:
		val = st->fs_adc;
		break;
	case REG_ADC1_PEAK_HOLD_VAL: // swap channels wrong on dras_fm_dab_adc_dac DSP
		val = (dras_fm_dab_adc_dac_read(st, ADDR_ADC_PEAK) >> 16);
		break;
	case REG_ADC2_PEAK_HOLD_VAL: // swap channels wrong on dras_fm_dab_adc_dac DSP
		val = (dras_fm_dab_adc_dac_read(st, ADDR_ADC_PEAK) & 0xFFFF);
		break;
	case REG_ADC_BER_ALTERNATE:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_ADC_BER_TESTER) & 0xFFFF);
		break;
	case REG_ADC_BER_CHECKER:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_ADC_BER_TESTER) >> 16);
		break;
	case REG_RX_DAB_CHANNEL_FREQUENCY:
		val = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_CHANNEL_FREQUENCY);
		temp64 = (u64)val * st->fs_adc;
		val = (u32)(temp64 >> 24);
		val = st->fs_adc - val;
		break;
	case REG_TX_DAB_DDS_ENABLE:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDS_BI) >> 4) & 0x1;
		break;
/*
	case REG_TX1_DAB_SEL_REP_MOD1_MOD2_MOD12:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDS_BI) >> 0) & 0x3;
		break;
	case REG_TX2_DAB_SEL_REP_MOD1_MOD2_MOD12:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDS_BI) >> 2) & 0x3;
		break;
*/
	case REG_RX_DAB_BAND_BURST_LENGTH:
		val = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_BAND_BURST_LENGTH) & 0xFFFFFF;
		break;
/*
	case REG_RX_DAB_BAND_BURST_PERIOD:
		val = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_BAND_BURST_LENGTH) >> 24;
		break;
*/
	case REG_RX_DAB_MONITOR_BURST_LENGTH:
		val = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_MONITOR_BURST_LENGTH);
		break;
	case REG_RX_DAB_MONITOR_BURST_PERIOD:
		val = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_MONITOR_BURST_PERIOD);
		break;
	case REG_RX_DAB_MONITOR_DISABLE_SYNC:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDS_BI) >> 6) & 0x1;
		break;
	case REG_DAB_RESYNC_THRESHOLD:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_SYNC_SETTINGS) >> 0) & 0x7;
		break;
	case REG_DAB_SYNC_MAX_COUNTS:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_SYNC_SETTINGS) >> 3) & 0x7F;
		break;
	case REG_DAB_SYNC_RELEASE_COUNTS:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_SYNC_SETTINGS) >> 10) & 0x3F;
		break;
	case REG_DAB_SYNC_SATURATION_LPF:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_SYNC_SETTINGS) >> 16) & 0xF;
		break;
	case REG_DAB_SYNC_SATURATION_PROPORTIONAL:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_SYNC_SETTINGS) >> 20) & 0xF;
		break;
	case REG_DAB_SYNC_STROBE_ADJUST:
		val = (int8_t)((dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_SYNC_SETTINGS) >> 24) & 0xFF);
		break;
	case REG_DAB_SYNC_FREQ_SCALAR:
		val = (int16_t)((dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDS_BI) >> 7) & 0x3);
		break;
	case REG_DAB_AGC_TARGET_LEVEL:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_AGC_SETTINGS) >> 16) & 0xFFFF;
		break;
	case REG_DAB_AGC_MAX_GAIN:
		val = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_AGC_SETTINGS) & 0xFFFF;
		break;
	case REG_DAB_AGC_SQUELCH:
		val = dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_AGC_SQUELCH) & 0xFFFF;
		break;
	case REG_MOD_START_DELAY:
		val = dras_fm_dab_adc_dac_read(st, ADDR_BLOCK_MOD_STARTTDELAY) & 0x3FFFF;
		break;
	case REG_MONITOR_SOURCE_CHANNEL:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDS_BI) >> 23) & 0x3F;
		break;
	case REG_DEMOD_SOURCE_CHANNEL:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDS_BI) >> 13) & 0xF;
		break;
	case REG_DEMOD_COARSE_FREQ_ERR:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_DAC_OVF) >> 2) & 0x3F;
		val = -(val-4*8)*(1000/8);
		break;
	case REG_DAB_EN_2X12:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDS_BI) >> 17) & 0x1;
		break;
	case REG_RX_FM_BAND_BURST_LENGTH:
		val = dras_fm_dab_adc_dac_read(st, ADDR_RX_FM_BAND_BURST_LENGTH) & 0xFFFFFF;
		break;
	case REG_BURST_PERIOD: //REG_RX_FM_BAND_BURST_PERIOD:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_RX_BURST_PERIODS) >>0) & 0xFF;
		break;
	case REG_BURST_PERIOD_SEQUENCER: //REG_RX_FM_BAND_BURST_PERIOD:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_RX_BURST_PERIODS) >>8) & 0xFF;
		break;
	case REG_TX1_BUFFER_GAIN:
		val = dras_fm_dab_adc_dac_read(st, ADDR_TX_BUFFER_GAIN12) & 0xFFFF;
		break;
	case REG_TX2_BUFFER_GAIN:
		val = dras_fm_dab_adc_dac_read(st, ADDR_TX_BUFFER_GAIN12) >> 16;
		break;
	case REG_TX1_FM_BAND_GAIN:
		val = st->gain_fm_tx1;
		break;
	case REG_TX2_FM_BAND_GAIN:
		val = st->gain_fm_tx2;
		break;
	case REG_TX1_FM_PA_COMP_GAIN:
		val = st->pa_fm_comp_gain_tx1;
		break;
	case REG_TX2_FM_PA_COMP_GAIN:
		val = st->pa_fm_comp_gain_tx2;
		break;
	case REG_TX1_DAB_PA_COMP_GAIN:
		val = st->pa_dab_comp_gain_tx1;
		break;
	case REG_TX2_DAB_PA_COMP_GAIN:
		val = st->pa_dab_comp_gain_tx2;
		break;
	case REG_TX1_DAC_OVF:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_DAC_OVF) >> 0) & 0x1;
		break;
	case REG_TX2_DAC_OVF:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_DAC_OVF) >> 1) & 0x1;
		break;
/*
	case REG_TX1_FM_SEL_REP_MOD1_MOD2:
		val = dras_fm_dab_adc_dac_read(st, ADDR_TX_FM_SEL) & 0x3;
		if(val>1)
			val-=1;
		break;
	case REG_TX2_FM_SEL_REP_MOD1_MOD2:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_TX_FM_SEL) >> 2) & 0x3;
		if(val>1)
			val-=1;
		break;
*/
	case REG_TX_FM_TESTTONE_FREQUENCY0:
		val = (int32_t)st->fm_testtone_inc[0] & 0xFFFF;
		if(val>1<<15){
			temp64 = (u64)val * st->fs_adc;
			val = ((int)(temp64 >> 18)) - (st->fs_adc>>2); // f_test = fm_f_mix+(fm_dds_inc*clk/2^18-clk/4)/3
		}else{
			temp64 = (u64)val * st->fs_adc;
			val = (u32)(temp64 >> 18); // f_test = fm_f_mix+fm_dds_inc*clk/2^18/3
		}
		val = val/3;
		val = -val;
		temp64 = (u64)st->fs_adc * 15;
		temp64 = div_s64(temp64,44); // fm_f_mix = clk*15/44
		val += (int)temp64;
		break;
	case REG_TX_FM_TESTTONE_FREQUENCY1:
		val = (int32_t)st->fm_testtone_inc[1] & 0xFFFF;
		if(val>1<<15){
			temp64 = (u64)val * st->fs_adc;
			val = ((int)(temp64 >> 18)) - (st->fs_adc>>2); // f_test = fm_f_mix+(fm_dds_inc*clk/2^18-clk/4)/3
		}else{
			temp64 = (u64)val * st->fs_adc;
			val = (u32)(temp64 >> 18); // f_test = fm_f_mix+fm_dds_inc*clk/2^18/3
		}
		val = val/3;
		val = -val;
		temp64 = (u64)st->fs_adc * 15;
		temp64 = div_s64(temp64,44); // fm_f_mix = clk*15/44
		val += (int)temp64;
		break;
	case REG_TX_FM_TESTTONE_FREQUENCY2:
		val = (int32_t)st->fm_testtone_inc[2] & 0xFFFF;
		if(val>1<<15){
			temp64 = (u64)val * st->fs_adc;
			val = ((int)(temp64 >> 18)) - (st->fs_adc>>2); // f_test = fm_f_mix+(fm_dds_inc*clk/2^18-clk/4)/3
		}else{
			temp64 = (u64)val * st->fs_adc;
			val = (u32)(temp64 >> 18); // f_test = fm_f_mix+fm_dds_inc*clk/2^18/3
		}
		val = val/3;
		val = -val;
		temp64 = (u64)st->fs_adc * 15;
		temp64 = div_s64(temp64,44); // fm_f_mix = clk*15/44
		val += (int)temp64;
		break;
	case REG_TX_FM_TESTTONE_FREQUENCY3:
		val = (int32_t)st->fm_testtone_inc[3] & 0xFFFF;
		if(val>1<<15){
			temp64 = (u64)val * st->fs_adc;
			val = ((int)(temp64 >> 18)) - (st->fs_adc>>2); // f_test = fm_f_mix+(fm_dds_inc*clk/2^18-clk/4)/3
		}else{
			temp64 = (u64)val * st->fs_adc;
			val = (u32)(temp64 >> 18); // f_test = fm_f_mix+fm_dds_inc*clk/2^18/3
		}
		val = val/3;
		val = -val;
		temp64 = (u64)st->fs_adc * 15;
		temp64 = div_s64(temp64,44); // fm_f_mix = clk*15/44
		val += (int)temp64;
		break;
	case REG_RX_FM_MON_FREQUENCY:
		val = (int32_t)st->fm_testtone_inc[4] & 0xFFFF;
		if(val>1<<15){
			temp64 = (u64)val * st->fs_adc;
			val = ((int)(temp64 >> 18)) - (st->fs_adc>>2); // f_test = fm_f_mix+(fm_dds_inc*clk/2^18-clk/4)/3
		}else{
			temp64 = (u64)val * st->fs_adc;
			val = (u32)(temp64 >> 18); // f_test = fm_f_mix+fm_dds_inc*clk/2^18/3
		}
		val = val/3;
		val = -val;
		temp64 = (u64)st->fs_adc * 15;
		temp64 = div_s64(temp64,44); // fm_f_mix = clk*15/44
		val += (int)temp64;
		break;
	case REG_TX_FM_TESTTONE_AMPLITUDE0:
		val = st->testtone_fm_ampl[0];
		break;
	case REG_TX_FM_TESTTONE_AMPLITUDE1:
		val = st->testtone_fm_ampl[1];
		break;
	case REG_TX_FM_TESTTONE_AMPLITUDE2:
		val = st->testtone_fm_ampl[2];
		break;
	case REG_TX_FM_TESTTONE_AMPLITUDE3:
		val = st->testtone_fm_ampl[3];
		break;
	case REG_TX_DAB_TESTTONE_FREQUENCY0:
		val = dras_fm_dab_adc_dac_read(st, ADDR_DAB_TESTTONE0) & 0xFFFF;
		temp64 = (u64)val * st->fs_adc;
		val = (u32)(temp64 >> 16);
		val += st->fs_adc>>1;
		break;
	case REG_TX_DAB_TESTTONE_FREQUENCY1:
		val = dras_fm_dab_adc_dac_read(st, ADDR_DAB_TESTTONE1) & 0xFFFF;
		temp64 = (u64)val * st->fs_adc;
		val = (u32)(temp64 >> 16);
		val += st->fs_adc>>1;
		break;
	case REG_TX_DAB_TESTTONE_FREQUENCY2:
		val = dras_fm_dab_adc_dac_read(st, ADDR_DAB_TESTTONE2) & 0xFFFF;
		temp64 = (u64)val * st->fs_adc;
		val = (u32)(temp64 >> 16);
		val += st->fs_adc>>1;
		break;
	case REG_TX_DAB_TESTTONE_FREQUENCY3:
		val = dras_fm_dab_adc_dac_read(st, ADDR_DAB_TESTTONE3) & 0xFFFF;
		temp64 = (u64)val * st->fs_adc;
		val = (u32)(temp64 >> 16);
		val += st->fs_adc>>1;
		break;
	case REG_TX_DAB_TESTTONE_AMPLITUDE0:
		val = st->testtone_dab_ampl[0];
		break;
	case REG_TX_DAB_TESTTONE_AMPLITUDE1:
		val = st->testtone_dab_ampl[1];
		break;
	case REG_TX_DAB_TESTTONE_AMPLITUDE2:
		val = st->testtone_dab_ampl[2];
		break;
	case REG_TX_DAB_TESTTONE_AMPLITUDE3:
		val = st->testtone_dab_ampl[3];
		break;
	case REG_TX1_FM_AVG_PWR:
		val = dras_fm_dab_adc_dac_read(st, ADDR_TX_FM_AVG_POWER1) & 0x7FFFFFFF;
		break;
	case REG_TX2_FM_AVG_PWR:
		val = dras_fm_dab_adc_dac_read(st, ADDR_TX_FM_AVG_POWER2) & 0x7FFFFFFF;
		break;
	case REG_TX1_FM_PEAK_PWR:
		val = dras_fm_dab_adc_dac_read(st, ADDR_TX_FM_PEAK_POWER1) & 0x7FFFFFFF;
		break;
	case REG_TX2_FM_PEAK_PWR:
		val = dras_fm_dab_adc_dac_read(st, ADDR_TX_FM_PEAK_POWER2) & 0x7FFFFFFF;
		break;
	case REG_TX1_DAB_AVG_PWR:
		val = dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_AVG_POWER1) & 0x7FFFFFFF;
		break;
	case REG_TX2_DAB_AVG_PWR:
		val = dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_AVG_POWER2) & 0x7FFFFFFF;
		break;
	case REG_TX1_DAB_PEAK_PWR:
		val = dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_PEAK_POWER1) & 0x7FFFFFFF;
		break;
	case REG_TX2_DAB_PEAK_PWR:
		val = dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_PEAK_POWER2) & 0x7FFFFFFF;
		break;
/*
	case REG_FM_REP_SFP1_EN:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_CPRI_CH_PRIO) >> 24) & 0x1;
		break;
	case REG_FM_REP_SFP2_EN:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_CPRI_CH_PRIO) >> 25) & 0x1;
		break;
	case REG_FM_BI1_SFP1_EN:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_CPRI_CH_PRIO) >> 26) & 0x1;
		break;
	case REG_FM_BI1_SFP2_EN:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_CPRI_CH_PRIO) >> 27) & 0x1;
		break;
	case REG_FM_BI2_SFP1_EN:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_CPRI_CH_PRIO) >> 28) & 0x1;
		break;
	case REG_FM_BI2_SFP2_EN:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_CPRI_CH_PRIO) >> 29) & 0x1;
		break;
	case REG_10MS_SYNC_MU2_PRIO:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_CPRI_CH_PRIO) >> 30) & 0x1;
		break;
*/
	case REG_CPRI0_SYNC:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_CPRI_SYNC) >> 0) & 0x1;
		break;
	case REG_CPRI1_SYNC:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_CPRI_SYNC) >> 1) & 0x1;
		break;
	case REG_WATCHDOG_ENABLE:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_WATCHDOG) >> 2) & 0x1;
		break;
/*
	case REG_TXBUF_ENABLE:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_WATCHDOG) >> 0) & 0x1;
		break;
*/
	case REG_TX_BUFFER_MASK:
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_BUFFER_MASK);
		ret = sprintf(buf, "%08x\n", temp32);
		break;
	case REG_RX_BUFFER_MASK:
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_RX_BUFFER_MASK);
		ret = sprintf(buf, "%08x\n", temp32);
		break;
	case REG_TX_BUFFER_MUTE_CHANNEL_MASK:
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_TX_BUFFER_MUTE_CHANNEL_MASK);
		ret = sprintf(buf, "%08x\n", temp32);
		break;
	case REG_TX_BUFFER_MUTE_LENGTH:
		val = dras_fm_dab_adc_dac_read(st, ADDR_TX_BUFFER_MUTE_LENGTH) & 0xFFFFFF;
		break;
	case REG_EN_DTF_SEQUENCER:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_BAND_BURST_LENGTH) >> 28) & 0x3;
		break;
	case REG_START_DTF_SEQUENCER:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_BAND_BURST_LENGTH) >> 30) & 0x1;
		break;
	case REG_TX1_BUFFER_MUTES_FM_CHANNELS:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_BAND_BURST_LENGTH) >> 26) & 0x1;
		break;
	case REG_TX2_BUFFER_MUTES_FM_CHANNELS:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_BAND_BURST_LENGTH) >> 27) & 0x1;
		break;
	case REG_TX1_BUFFER_MUTES_DAB_CHANNELS:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_BAND_BURST_LENGTH) >> 24) & 0x1;
		break;
	case REG_TX2_BUFFER_MUTES_DAB_CHANNELS:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_RX_DAB_BAND_BURST_LENGTH) >> 25) & 0x1;
		break;
	case REG_WATCHDOG_TRIGGER:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_WATCHDOG) >> 3) & 0x1;
		break;
	case REG_SATURATION_MUTING_OCCURRENCE:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_WATCHDOG) >> 4) & 0xfff;
		break;
	case REG_PPS_DIRECTION_OUT_N_IN:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_PPS_SETTINGS) >>29) & 1;
		break;
	case REG_PPS_CLK_ERROR:
		val = dras_fm_dab_adc_dac_read(st, ADDR_PPS_CLKS) & 0x1FFFFFFF;
		break;
	case REG_PPS_CLK_ERROR_HZ:
		val = st->pps_clk_error_hz;
		break;
	case REG_PPS_CLK_ERROR_NS:
		val = st->pps_clk_error_ns;
		break;
	case REG_PPS_REFERENCE_FREQUENCY:
		val = dras_fm_dab_adc_dac_read(st, ADDR_PPS_SETTINGS) & 0x1FFFFFFF;
		break;
	case REG_PPS_CNT:
		val = dras_fm_dab_adc_dac_read(st, ADDR_PPS_CNT);
		break;
	case REG_GPSDO_LOCKED:
		val = st->gpsdo_locked;
		break;
	case REG_RF_MUTE:
		val = st->rf_mute;
		break;
	case REG_UNIT_ID:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDS_BI) >> 18) & 0x1F;
		break;
	case REG_BI0:
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_BI0);
		ret = sprintf(buf, "%08x\n", temp32);
		break;
	case REG_BI1:
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_BI1);
		ret = sprintf(buf, "%08x\n", temp32);
		break;
	case REG_BI2:
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_BI2);
		ret = sprintf(buf, "%08x\n", temp32);
		break;
	case REG_BI3:
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_BI3);
		ret = sprintf(buf, "%08x\n", temp32);
		break;
	case REG_IS_MU:
		val = 1 - st->is_remote;
		break;
/*
	case REG_EN_DL_TEST:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_TX_DAB_DDS_BI)>>5) & 1;
		break;
	case REG_DL_ORDER:
		temp32 = dras_fm_dab_adc_dac_read(st, ADDR_DL_ORDER_SYNC) & 0xFFFFFF;
		ret = sprintf(buf, "%06x\n", temp32);
		break;
	case REG_DL_CPRI_CONTINOUS:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_DL_ORDER_SYNC)>>24) & 1;
		break;
	case REG_DL_SYNC:
		val = (dras_fm_dab_adc_dac_read(st, ADDR_DL_ORDER_SYNC)>>25) & 1;
		break;
*/
	case REG_HASH:
		val = dras_fm_dab_adc_dac_read(st, ADDR_HASH);
		break;
	case REG_RANDOMNUMBER:
		val = dras_fm_dab_adc_dac_read(st, ADDR_RANDOMNUMBER);
		break;
	case REG_CLK_CE:
		if (!st->clk_ce_gpio) {
			ret = -ENODEV;
			break;
		}
		ret = sprintf(buf, "%d (dir: %d)\n",
			      gpiod_get_value(st->clk_ce_gpio),
			      gpiod_get_direction(st->clk_ce_gpio));
		break;
	default:
		ret = -ENODEV;
		break;
	}
	mutex_unlock(&indio_dev->mlock);

	if(ret==0)
		ret = sprintf(buf, "%d\n", val);

	return ret;
}


IIO_DEVICE_ATTR_ALL_CH(tx1_dab_gain, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX1_DAB_CHANNEL_GAIN);

IIO_DEVICE_ATTR_ALL_CH(tx2_dab_gain, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX2_DAB_CHANNEL_GAIN);

IIO_DEVICE_ATTR_ALL_CH(dab_frequency, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_DAB_CHANNEL_FREQUENCY);

IIO_DEVICE_ATTR_ALL_CH(dab_rssi, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DAB_RSSI);

IIO_DEVICE_ATTR_ALL_CH(dab_mute, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DAB_MUTE);

IIO_DEVICE_ATTR_ALL_CH(dab_resyncs, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DAB_RESYNCS);

IIO_DEVICE_ATTR_ALL_CH(dab_sync_correction, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DAB_SYNC_CORR);

IIO_DEVICE_ATTR_ALL_CH(dab_frequency_error, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DAB_FREQ_ERR);

IIO_DEVICE_ATTR_ALL_CH(dab_sfp2_priority, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DAB_MU2_PRIO);

IIO_DEVICE_ATTR_ALL_CH(dab_mod_frames_since_req, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_MOD_FRAMES_SINCE_REQ);

IIO_DEVICE_ATTR_ALL_CH(dab_demod_frames_since_sot, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DEMOD_FRAMES_SINCE_SOT);

IIO_DEVICE_ATTR_ALL_CH(dab_underrun_frames_since_rst, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_UNDERRUN_FRAMES_SINCE_RESET);

static IIO_DEVICE_ATTR(dsp_version, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DSP_VERSION);

static IIO_DEVICE_ATTR(adc1_peak_hold_value, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_ADC1_PEAK_HOLD_VAL);

static IIO_DEVICE_ATTR(adc2_peak_hold_value, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_ADC2_PEAK_HOLD_VAL);

static IIO_DEVICE_ATTR(adc_ber_alternate, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_ADC_BER_ALTERNATE);

static IIO_DEVICE_ATTR(adc_ber_checker, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_ADC_BER_CHECKER);

static IIO_DEVICE_ATTR(rx_dab_band_burst_length, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_RX_DAB_BAND_BURST_LENGTH);

static IIO_DEVICE_ATTR(burst_period, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_BURST_PERIOD);

static IIO_DEVICE_ATTR(burst_period_sequencer, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_BURST_PERIOD_SEQUENCER);
/*
static IIO_DEVICE_ATTR(rx_dab_band_burst_period, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_RX_DAB_BAND_BURST_PERIOD);
*/
static IIO_DEVICE_ATTR(rx_dab_monitor_burst_period, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_RX_DAB_MONITOR_BURST_PERIOD);

static IIO_DEVICE_ATTR(rx_dab_monitor_burst_length, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_RX_DAB_MONITOR_BURST_LENGTH);

static IIO_DEVICE_ATTR(rx_dab_monitor_disable_sync, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_RX_DAB_MONITOR_DISABLE_SYNC);

static IIO_DEVICE_ATTR(rx_dab_resync_threshold, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DAB_RESYNC_THRESHOLD);

static IIO_DEVICE_ATTR(rx_dab_sync_max_counts, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DAB_SYNC_MAX_COUNTS);

static IIO_DEVICE_ATTR(rx_dab_sync_release_counts, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DAB_SYNC_RELEASE_COUNTS);

static IIO_DEVICE_ATTR(rx_dab_sync_saturation_lpf, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DAB_SYNC_SATURATION_LPF);

static IIO_DEVICE_ATTR(rx_dab_sync_saturation_proportional, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DAB_SYNC_SATURATION_PROPORTIONAL);

static IIO_DEVICE_ATTR(rx_dab_sync_strobe_adjust, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DAB_SYNC_STROBE_ADJUST);

static IIO_DEVICE_ATTR(rx_dab_sync_freq_scalar, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DAB_SYNC_FREQ_SCALAR);

static IIO_DEVICE_ATTR(dab_agc_target_level, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DAB_AGC_TARGET_LEVEL);

static IIO_DEVICE_ATTR(dab_agc_max_gain, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DAB_AGC_MAX_GAIN);

static IIO_DEVICE_ATTR(dab_agc_squelch, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DAB_AGC_SQUELCH);

static IIO_DEVICE_ATTR(dab_enable_2x12, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DAB_EN_2X12);

static IIO_DEVICE_ATTR(dab_mod_start_delay, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_MOD_START_DELAY);

static IIO_DEVICE_ATTR(dab_demod_source_channel, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DEMOD_SOURCE_CHANNEL);

static IIO_DEVICE_ATTR(dab_demod_coarse_frequency_error, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DEMOD_COARSE_FREQ_ERR);

static IIO_DEVICE_ATTR(dab_monitor_source_channel, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_MONITOR_SOURCE_CHANNEL);

static IIO_DEVICE_ATTR(rx_dab_monitor_frequency, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_RX_DAB_CHANNEL_FREQUENCY);

static IIO_DEVICE_ATTR(tx_dab_dds_enable, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_DAB_DDS_ENABLE);
/*
static IIO_DEVICE_ATTR(tx1_dab_sel_rep_mod1_mod2_mod12, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX1_DAB_SEL_REP_MOD1_MOD2_MOD12);

static IIO_DEVICE_ATTR(tx2_dab_sel_rep_mod1_mod2_mod12, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX2_DAB_SEL_REP_MOD1_MOD2_MOD12);
*/
static IIO_DEVICE_ATTR(rx_fm_band_burst_length, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_RX_FM_BAND_BURST_LENGTH);
/*
static IIO_DEVICE_ATTR(rx_fm_band_burst_period, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_RX_FM_BAND_BURST_PERIOD);
*/
/*
static IIO_DEVICE_ATTR(tx_buffer_enable, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TXBUF_ENABLE);
*/
static IIO_DEVICE_ATTR(tx_buffer_mask, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_BUFFER_MASK);

static IIO_DEVICE_ATTR(rx_buffer_mask, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_RX_BUFFER_MASK);

static IIO_DEVICE_ATTR(tx_buffer_mute_channel_mask, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_BUFFER_MUTE_CHANNEL_MASK);

static IIO_DEVICE_ATTR(tx_buffer_mute_length, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_BUFFER_MUTE_LENGTH);

static IIO_DEVICE_ATTR(enable_dtf_sequencer, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_EN_DTF_SEQUENCER);

static IIO_DEVICE_ATTR(start_dtf_sequencer, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_START_DTF_SEQUENCER);

static IIO_DEVICE_ATTR(tx1_buffer_mutes_fm_channels, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX1_BUFFER_MUTES_FM_CHANNELS);

static IIO_DEVICE_ATTR(tx2_buffer_mutes_fm_channels, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX2_BUFFER_MUTES_FM_CHANNELS);

static IIO_DEVICE_ATTR(tx1_buffer_mutes_dab_channels, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX1_BUFFER_MUTES_DAB_CHANNELS);

static IIO_DEVICE_ATTR(tx2_buffer_mutes_dab_channels, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX2_BUFFER_MUTES_DAB_CHANNELS);

static IIO_DEVICE_ATTR(tx1_buffer_gain, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX1_BUFFER_GAIN);

static IIO_DEVICE_ATTR(tx2_buffer_gain, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX2_BUFFER_GAIN);

static IIO_DEVICE_ATTR(tx1_fm_band_gain, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX1_FM_BAND_GAIN);

static IIO_DEVICE_ATTR(tx2_fm_band_gain, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX2_FM_BAND_GAIN);

static IIO_DEVICE_ATTR(tx1_dac_overflow, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX1_DAC_OVF);

static IIO_DEVICE_ATTR(tx2_dac_overflow, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX2_DAC_OVF);

static IIO_DEVICE_ATTR(tx1_fm_pa_comp_gain, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX1_FM_PA_COMP_GAIN);

static IIO_DEVICE_ATTR(tx2_fm_pa_comp_gain, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX2_FM_PA_COMP_GAIN);

static IIO_DEVICE_ATTR(tx1_dab_pa_comp_gain, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX1_DAB_PA_COMP_GAIN);

static IIO_DEVICE_ATTR(tx2_dab_pa_comp_gain, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX2_DAB_PA_COMP_GAIN);
/*
static IIO_DEVICE_ATTR(tx1_fm_sel_rep_mod1_mod2, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX1_FM_SEL_REP_MOD1_MOD2);

static IIO_DEVICE_ATTR(tx2_fm_sel_rep_mod1_mod2, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX2_FM_SEL_REP_MOD1_MOD2);
*/

static IIO_DEVICE_ATTR(rx_fm_monitor_frequency, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_RX_FM_MON_FREQUENCY);

static IIO_DEVICE_ATTR(tx1_fm_testtone_frequency1, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_FM_TESTTONE_FREQUENCY0);

static IIO_DEVICE_ATTR(tx1_fm_testtone_frequency2, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_FM_TESTTONE_FREQUENCY1);

static IIO_DEVICE_ATTR(tx2_fm_testtone_frequency1, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_FM_TESTTONE_FREQUENCY2);

static IIO_DEVICE_ATTR(tx2_fm_testtone_frequency2, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_FM_TESTTONE_FREQUENCY3);

static IIO_DEVICE_ATTR(tx1_fm_testtone_amplitude1, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_FM_TESTTONE_AMPLITUDE0);

static IIO_DEVICE_ATTR(tx1_fm_testtone_amplitude2, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_FM_TESTTONE_AMPLITUDE1);

static IIO_DEVICE_ATTR(tx2_fm_testtone_amplitude1, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_FM_TESTTONE_AMPLITUDE2);

static IIO_DEVICE_ATTR(tx2_fm_testtone_amplitude2, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_FM_TESTTONE_AMPLITUDE3);

static IIO_DEVICE_ATTR(tx1_dab_testtone_frequency1, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_DAB_TESTTONE_FREQUENCY0);

static IIO_DEVICE_ATTR(tx1_dab_testtone_frequency2, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_DAB_TESTTONE_FREQUENCY1);

static IIO_DEVICE_ATTR(tx2_dab_testtone_frequency1, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_DAB_TESTTONE_FREQUENCY2);

static IIO_DEVICE_ATTR(tx2_dab_testtone_frequency2, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_DAB_TESTTONE_FREQUENCY3);

static IIO_DEVICE_ATTR(tx1_dab_testtone_amplitude1, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_DAB_TESTTONE_AMPLITUDE0);

static IIO_DEVICE_ATTR(tx1_dab_testtone_amplitude2, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_DAB_TESTTONE_AMPLITUDE1);

static IIO_DEVICE_ATTR(tx2_dab_testtone_amplitude1, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_DAB_TESTTONE_AMPLITUDE2);

static IIO_DEVICE_ATTR(tx2_dab_testtone_amplitude2, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX_DAB_TESTTONE_AMPLITUDE3);

static IIO_DEVICE_ATTR(tx1_fm_avg_power, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX1_FM_AVG_PWR);

static IIO_DEVICE_ATTR(tx2_fm_avg_power, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX2_FM_AVG_PWR);

static IIO_DEVICE_ATTR(tx1_fm_peak_power, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX1_FM_PEAK_PWR);

static IIO_DEVICE_ATTR(tx2_fm_peak_power, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX2_FM_PEAK_PWR);

static IIO_DEVICE_ATTR(tx1_dab_avg_power, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX1_DAB_AVG_PWR);

static IIO_DEVICE_ATTR(tx2_dab_avg_power, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX2_DAB_AVG_PWR);

static IIO_DEVICE_ATTR(tx1_dab_peak_power, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX1_DAB_PEAK_PWR);

static IIO_DEVICE_ATTR(tx2_dab_peak_power, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_TX2_DAB_PEAK_PWR);
/*
static IIO_DEVICE_ATTR(fm_rep_sfp1_enable, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_FM_REP_SFP1_EN);

static IIO_DEVICE_ATTR(fm_rep_sfp2_enable, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_FM_REP_SFP2_EN);

static IIO_DEVICE_ATTR(fm_bi1_sfp1_enable, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_FM_BI1_SFP1_EN);

static IIO_DEVICE_ATTR(fm_bi1_sfp2_enable, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_FM_BI1_SFP2_EN);

static IIO_DEVICE_ATTR(fm_bi2_sfp1_enable, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_FM_BI2_SFP1_EN);

static IIO_DEVICE_ATTR(fm_bi2_sfp2_enable, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_FM_BI2_SFP2_EN);

static IIO_DEVICE_ATTR(10ms_sync_sfp2_priority, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_10MS_SYNC_MU2_PRIO);
*/
static IIO_DEVICE_ATTR(cpri0_sync, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_CPRI0_SYNC);

static IIO_DEVICE_ATTR(cpri1_sync, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_CPRI1_SYNC);

static IIO_DEVICE_ATTR(watchdog_enable, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_WATCHDOG_ENABLE);

static IIO_DEVICE_ATTR(watchdog_trigger, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_WATCHDOG_TRIGGER);

static IIO_DEVICE_ATTR(saturation_muting_occurrence, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_SATURATION_MUTING_OCCURRENCE);

static IIO_DEVICE_ATTR(pps_direction_out_n_in, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_PPS_DIRECTION_OUT_N_IN);

static IIO_DEVICE_ATTR(pps_clk_error, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_PPS_CLK_ERROR);

static IIO_DEVICE_ATTR(pps_clk_error_ns, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_PPS_CLK_ERROR_NS);

static IIO_DEVICE_ATTR(pps_clk_error_hz, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_PPS_CLK_ERROR_HZ);

static IIO_DEVICE_ATTR(pps_reference_frequency, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_PPS_REFERENCE_FREQUENCY);

static IIO_DEVICE_ATTR(gpsdo_locked, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_GPSDO_LOCKED);

static IIO_DEVICE_ATTR(pps_cnt, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_PPS_CNT);

static IIO_DEVICE_ATTR(rx_samp_rate_adc, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_RX_SAMP_RATE_ADC);

static IIO_DEVICE_ATTR(rf_mute, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_RF_MUTE);

static IIO_DEVICE_ATTR(unit_id, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_UNIT_ID);

static IIO_DEVICE_ATTR(breakin_mask0, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_BI0);

static IIO_DEVICE_ATTR(breakin_mask1, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_BI1);

static IIO_DEVICE_ATTR(breakin_mask2, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_BI2);

static IIO_DEVICE_ATTR(breakin_mask3, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_BI3);

static IIO_DEVICE_ATTR(is_mu, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_IS_MU);
/*
static IIO_DEVICE_ATTR(enable_downlink_test, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_EN_DL_TEST);

static IIO_DEVICE_ATTR(downlink_order, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DL_ORDER);

static IIO_DEVICE_ATTR(downlink_cpri_continous, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DL_CPRI_CONTINOUS);

static IIO_DEVICE_ATTR(downlink_sync, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_DL_SYNC);
*/
static IIO_DEVICE_ATTR(hash, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_HASH);

static IIO_DEVICE_ATTR(randomnumber, S_IRUGO,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_RANDOMNUMBER);

static IIO_DEVICE_ATTR(clk_ce, S_IRUGO | S_IWUSR,
			dras_fm_dab_adc_dac_show,
			dras_fm_dab_adc_dac_store,
			REG_CLK_CE);

static struct attribute *dras_fm_dab_adc_dac_attributes[] = {
	IIO_ATTR_ALL_CH(tx1_dab_gain),
	IIO_ATTR_ALL_CH(tx2_dab_gain),
	IIO_ATTR_ALL_CH(dab_frequency),
	IIO_ATTR_ALL_CH(dab_rssi),
	IIO_ATTR_ALL_CH(dab_mute),
	IIO_ATTR_ALL_CH(dab_resyncs),
	IIO_ATTR_ALL_CH(dab_sync_correction),
	IIO_ATTR_ALL_CH(dab_frequency_error),
	IIO_ATTR_ALL_CH(dab_sfp2_priority),
	IIO_ATTR_ALL_CH(dab_mod_frames_since_req),
	IIO_ATTR_ALL_CH(dab_demod_frames_since_sot),
	IIO_ATTR_ALL_CH(dab_underrun_frames_since_rst),
	&iio_dev_attr_dsp_version.dev_attr.attr,
	&iio_dev_attr_adc1_peak_hold_value.dev_attr.attr,
	&iio_dev_attr_adc2_peak_hold_value.dev_attr.attr,
	&iio_dev_attr_adc_ber_alternate.dev_attr.attr,
	&iio_dev_attr_adc_ber_checker.dev_attr.attr,
	&iio_dev_attr_rx_dab_band_burst_length.dev_attr.attr,
	//&iio_dev_attr_rx_dab_band_burst_period.dev_attr.attr,
	&iio_dev_attr_burst_period.dev_attr.attr,
	&iio_dev_attr_burst_period_sequencer.dev_attr.attr,
	&iio_dev_attr_rx_dab_monitor_burst_length.dev_attr.attr,
	&iio_dev_attr_rx_dab_monitor_burst_period.dev_attr.attr,
	&iio_dev_attr_rx_dab_monitor_disable_sync.dev_attr.attr,
	&iio_dev_attr_rx_dab_resync_threshold.dev_attr.attr,
	&iio_dev_attr_rx_dab_sync_max_counts.dev_attr.attr,
	&iio_dev_attr_rx_dab_sync_release_counts.dev_attr.attr,
	&iio_dev_attr_rx_dab_sync_saturation_lpf.dev_attr.attr,
	&iio_dev_attr_rx_dab_sync_saturation_proportional.dev_attr.attr,
	&iio_dev_attr_rx_dab_sync_strobe_adjust.dev_attr.attr,
	&iio_dev_attr_rx_dab_sync_freq_scalar.dev_attr.attr,
	&iio_dev_attr_dab_agc_target_level.dev_attr.attr,
	&iio_dev_attr_dab_agc_max_gain.dev_attr.attr,
	&iio_dev_attr_dab_agc_squelch.dev_attr.attr,
	&iio_dev_attr_dab_enable_2x12.dev_attr.attr,
	&iio_dev_attr_dab_mod_start_delay.dev_attr.attr,
	&iio_dev_attr_dab_demod_source_channel.dev_attr.attr,
	&iio_dev_attr_dab_demod_coarse_frequency_error.dev_attr.attr,
	&iio_dev_attr_dab_monitor_source_channel.dev_attr.attr,
	&iio_dev_attr_rx_dab_monitor_frequency.dev_attr.attr,
	&iio_dev_attr_tx_dab_dds_enable.dev_attr.attr,
	//&iio_dev_attr_tx1_dab_sel_rep_mod1_mod2_mod12.dev_attr.attr,
	//&iio_dev_attr_tx2_dab_sel_rep_mod1_mod2_mod12.dev_attr.attr,
	&iio_dev_attr_rx_fm_band_burst_length.dev_attr.attr,
	//&iio_dev_attr_rx_fm_band_burst_period.dev_attr.attr,
	//&iio_dev_attr_tx_buffer_enable.dev_attr.attr,
	&iio_dev_attr_tx_buffer_mask.dev_attr.attr,
	&iio_dev_attr_rx_buffer_mask.dev_attr.attr,
	&iio_dev_attr_tx_buffer_mute_channel_mask.dev_attr.attr,
	&iio_dev_attr_tx_buffer_mute_length.dev_attr.attr,
	&iio_dev_attr_enable_dtf_sequencer.dev_attr.attr,
	&iio_dev_attr_start_dtf_sequencer.dev_attr.attr,
	&iio_dev_attr_tx1_buffer_mutes_fm_channels.dev_attr.attr,
	&iio_dev_attr_tx2_buffer_mutes_fm_channels.dev_attr.attr,
	&iio_dev_attr_tx1_buffer_mutes_dab_channels.dev_attr.attr,
	&iio_dev_attr_tx2_buffer_mutes_dab_channels.dev_attr.attr,
	&iio_dev_attr_tx1_buffer_gain.dev_attr.attr,
	&iio_dev_attr_tx2_buffer_gain.dev_attr.attr,
	&iio_dev_attr_tx1_fm_band_gain.dev_attr.attr,
	&iio_dev_attr_tx2_fm_band_gain.dev_attr.attr,
	&iio_dev_attr_tx1_dac_overflow.dev_attr.attr,
	&iio_dev_attr_tx2_dac_overflow.dev_attr.attr,
	&iio_dev_attr_tx1_fm_pa_comp_gain.dev_attr.attr,
	&iio_dev_attr_tx2_fm_pa_comp_gain.dev_attr.attr,
	&iio_dev_attr_tx1_dab_pa_comp_gain.dev_attr.attr,
	&iio_dev_attr_tx2_dab_pa_comp_gain.dev_attr.attr,
	//&iio_dev_attr_tx1_fm_sel_rep_mod1_mod2.dev_attr.attr,
	//&iio_dev_attr_tx2_fm_sel_rep_mod1_mod2.dev_attr.attr,
	&iio_dev_attr_rx_fm_monitor_frequency.dev_attr.attr,
	&iio_dev_attr_tx1_fm_testtone_frequency1.dev_attr.attr,
	&iio_dev_attr_tx1_fm_testtone_frequency2.dev_attr.attr,
	&iio_dev_attr_tx2_fm_testtone_frequency1.dev_attr.attr,
	&iio_dev_attr_tx2_fm_testtone_frequency2.dev_attr.attr,
	&iio_dev_attr_tx1_fm_testtone_amplitude1.dev_attr.attr,
	&iio_dev_attr_tx1_fm_testtone_amplitude2.dev_attr.attr,
	&iio_dev_attr_tx2_fm_testtone_amplitude1.dev_attr.attr,
	&iio_dev_attr_tx2_fm_testtone_amplitude2.dev_attr.attr,
	&iio_dev_attr_tx1_dab_testtone_frequency1.dev_attr.attr,
	&iio_dev_attr_tx1_dab_testtone_frequency2.dev_attr.attr,
	&iio_dev_attr_tx2_dab_testtone_frequency1.dev_attr.attr,
	&iio_dev_attr_tx2_dab_testtone_frequency2.dev_attr.attr,
	&iio_dev_attr_tx1_dab_testtone_amplitude1.dev_attr.attr,
	&iio_dev_attr_tx1_dab_testtone_amplitude2.dev_attr.attr,
	&iio_dev_attr_tx2_dab_testtone_amplitude1.dev_attr.attr,
	&iio_dev_attr_tx2_dab_testtone_amplitude2.dev_attr.attr,
	&iio_dev_attr_tx1_fm_avg_power.dev_attr.attr,
	&iio_dev_attr_tx2_fm_avg_power.dev_attr.attr,
	&iio_dev_attr_tx1_fm_peak_power.dev_attr.attr,
	&iio_dev_attr_tx2_fm_peak_power.dev_attr.attr,
	&iio_dev_attr_tx1_dab_avg_power.dev_attr.attr,
	&iio_dev_attr_tx2_dab_avg_power.dev_attr.attr,
	&iio_dev_attr_tx1_dab_peak_power.dev_attr.attr,
	&iio_dev_attr_tx2_dab_peak_power.dev_attr.attr,
	//&iio_dev_attr_fm_rep_sfp1_enable.dev_attr.attr,
	//&iio_dev_attr_fm_rep_sfp2_enable.dev_attr.attr,
	//&iio_dev_attr_fm_bi1_sfp1_enable.dev_attr.attr,
	//&iio_dev_attr_fm_bi1_sfp2_enable.dev_attr.attr,
	//&iio_dev_attr_fm_bi2_sfp1_enable.dev_attr.attr,
	//&iio_dev_attr_fm_bi2_sfp2_enable.dev_attr.attr,
	//&iio_dev_attr_10ms_sync_sfp2_priority.dev_attr.attr,
	&iio_dev_attr_cpri0_sync.dev_attr.attr,
	&iio_dev_attr_cpri1_sync.dev_attr.attr,
	&iio_dev_attr_watchdog_enable.dev_attr.attr,
	&iio_dev_attr_watchdog_trigger.dev_attr.attr,
	&iio_dev_attr_saturation_muting_occurrence.dev_attr.attr,
	&iio_dev_attr_rx_samp_rate_adc.dev_attr.attr,
	&iio_dev_attr_pps_direction_out_n_in.dev_attr.attr,
	&iio_dev_attr_pps_clk_error.dev_attr.attr,
	&iio_dev_attr_pps_clk_error_ns.dev_attr.attr,
	&iio_dev_attr_pps_clk_error_hz.dev_attr.attr,
	&iio_dev_attr_pps_reference_frequency.dev_attr.attr,
	&iio_dev_attr_pps_cnt.dev_attr.attr,
	&iio_dev_attr_gpsdo_locked.dev_attr.attr,
	&iio_dev_attr_rf_mute.dev_attr.attr,
	&iio_dev_attr_unit_id.dev_attr.attr,
	&iio_dev_attr_breakin_mask0.dev_attr.attr,
	&iio_dev_attr_breakin_mask1.dev_attr.attr,
	&iio_dev_attr_breakin_mask2.dev_attr.attr,
	&iio_dev_attr_breakin_mask3.dev_attr.attr,
	&iio_dev_attr_is_mu.dev_attr.attr,
	//&iio_dev_attr_enable_downlink_test.dev_attr.attr,
	//&iio_dev_attr_downlink_order.dev_attr.attr,
	//&iio_dev_attr_downlink_cpri_continous.dev_attr.attr,
	//&iio_dev_attr_downlink_sync.dev_attr.attr,
	&iio_dev_attr_hash.dev_attr.attr,
	&iio_dev_attr_randomnumber.dev_attr.attr,
	&iio_dev_attr_clk_ce.dev_attr.attr,
	NULL,
};


static const struct attribute_group dras_fm_dab_adc_dac_attribute_group = {
	.attrs = dras_fm_dab_adc_dac_attributes,
};

static const struct iio_info dras_fm_dab_adc_dac_info = {
	.read_raw = &dras_fm_dab_adc_dac_read_raw,
	.write_raw = &dras_fm_dab_adc_dac_write_raw,
	.attrs = &dras_fm_dab_adc_dac_attribute_group,
};

static const struct iio_chan_spec dras_fm_dab_adc_dac_channels[] = {				// add more channels here if desired
};

/* Match table for of_platform binding */
static const struct of_device_id dras_fm_dab_adc_dac_of_match[] = {
	{ .compatible = "fpga,dras-fm-dab-adc-dac", },
	{ },
};

MODULE_DEVICE_TABLE(of, dras_fm_dab_adc_dac_of_match);

static int dras_fm_dab_adc_dac_probe(struct platform_device *pdev)
{
	const struct of_device_id *id;						// return of of_match_node()
	struct device_node *np = pdev->dev.of_node;			// param of of_match_node()
	struct resource *res;
	struct dras_fm_dab_adc_dac_state *st;
	struct iio_dev *indio_dev;
	int ret, ch;

	if (!np)
		return -ENODEV;

	dev_dbg(&pdev->dev, "Device Tree Probing \'%s\'\n",
			np->name);

	/* looking for "compatible" */
	id = of_match_device(dras_fm_dab_adc_dac_of_match, &pdev->dev);
	if (!id)
		return -ENODEV;

	/* allocate some kernel space for the driver attributes
	 * devm_kzalloc: When the device is detached from the system
	 *               or the driver for the device is unloaded,
	 *               that memory is freed automatically
	 */
	indio_dev = iio_device_alloc(&pdev->dev, sizeof(*st));
	if (!indio_dev)
		return -ENOMEM;

	st = iio_priv(indio_dev);

//	st->adc_freq = pdata->adc_freq;

	/* get information about the structure of the device resource,
	 * map device resource to kernel space
	 * devm_ioremap_resource: When the device is detached from the system
	 *                        or the driver for the device is unloaded,
	 *                        that memory is unmapped automatically
	 */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	st->regs = devm_ioremap_resource(&pdev->dev, res);
	if (!st->regs) {
		ret = -ENOMEM;
		goto err_iio_device_free;
	}
//	printk("\nDDC-DUC at 0x%08llX mapped to 0x%p\n",
//			(unsigned long long)res->start, st->regs);

	st->dsp_clk = devm_clk_get(&pdev->dev, "dsp_clk");
	if (IS_ERR_OR_NULL(st->dsp_clk)) {
		ret = PTR_ERR(st->dsp_clk);
		dev_err(&pdev->dev, "Failed to get DSP clock (%d)\n", ret);
		goto err_iio_device_free;
	}

	if(of_property_read_u32(np, "required,fs-adc", &st->fs_adc)){
		printk("DRAS-FM-DAB-ADC-DAC: ***ERROR! \"required,fs-adc\" missing in devicetree?\n");
		goto err_iio_device_free;
	}
	if(st->fs_adc == 0){
		printk("DRAS-FM-DAB-ADC-DAC: ***ERROR! \"required,fs-adc\" equal to 0 Hz\n");
		goto err_iio_device_free;
	}
	if(of_property_read_u32(np, "optional,dab-band-ddc-phase", &st->dab_band_ddc_phase)){
		st->dab_band_ddc_phase = 0;
	}
	printk("DRAS-FM-DAB-ADC-DAC: dab-band-ddc-phase = %d\n", st->dab_band_ddc_phase);
	if(of_property_read_bool(np, "is-remote")){
		st->is_remote = 1;
		printk("DRAS-FM-DAB-ADC-DAC: is-remote\n");
	}else{
		st->is_remote = 0;
	}

	/* get and initialize clock enable GPIO
	   GPIOD_OUT_HIGH: configure as output and output high
	 */
	st->clk_ce_gpio = devm_gpiod_get_optional(&pdev->dev, "clk-ce",  GPIOD_OUT_HIGH | GPIOD_FLAGS_BIT_NONEXCLUSIVE);
	if (IS_ERR(st->clk_ce_gpio)) {
		ret = PTR_ERR(st->clk_ce_gpio);
		goto err_iio_device_free;
	}

	indio_dev->name = np->name;
	indio_dev->channels = dras_fm_dab_adc_dac_channels;
	indio_dev->num_channels = ARRAY_SIZE(dras_fm_dab_adc_dac_channels);
	indio_dev->info = &dras_fm_dab_adc_dac_info;
	indio_dev->modes = INDIO_DIRECT_MODE;

	/* initially mute TX of both RF bands */
	st->rf_mute = true;
	st->pa_fm_comp_gain_tx1 = 256;
	st->pa_fm_comp_gain_tx2 = 256;
	st->pa_dab_comp_gain_tx1 = 256;
	st->pa_dab_comp_gain_tx2 = 256;
	for(ch=0; ch<(2*NB_OF_DAB_CHANNELS); ch++){
		st->gain_dab_tx[ch] = 0;
	}
	st->gain_fm_tx1 = 0;
	st->gain_fm_tx2 = 0; 
   	// dras_fm_dab_adc_dac_write(st, ADDR_TX_DAB_BAND_GAIN, 0);
   	// dras_fm_dab_adc_dac_write(st, ADDR_TX_FM_BAND_GAIN, 0);

	//dras_fm_dab_adc_dac_write(st, ADDR_RX_FM_BAND_BURST_PERIOD, 2389333); 	// Fs/10 > 10Hz update rate
	//dras_fm_dab_adc_dac_write(st, ADDR_RX_FM_BAND_BURST_LENGTH, 2048);	// 11.7kHz RBW @ 2k FFT
	//dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_BAND_BURST_PERIOD, 14336000); // Fs/10 > 10Hz update rate
	//dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_BAND_BURST_LENGTH, 4096);	// 35kHz RBW @ 4k FFT
	dras_fm_dab_adc_dac_write(st, ADDR_RX_DAB_CHANNEL_FREQUENCY, (st->dab_band_ddc_phase & 0x3)<<24);

	ret = iio_device_register(indio_dev);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, indio_dev);
	return 0;

err_iio_device_free:
	iio_device_free(indio_dev);
	return ret;
}

static int dras_fm_dab_adc_dac_remove(struct platform_device *pdev)
{
	struct iio_dev *indio_dev = platform_get_drvdata(pdev);
	iio_device_unregister(indio_dev);
	iio_device_free(indio_dev);
	return 0;
}

static struct platform_driver dras_fm_dab_adc_dac_driver = {
	.probe		= dras_fm_dab_adc_dac_probe,
	.remove		= dras_fm_dab_adc_dac_remove,
	.driver = {
		.name = DRIVER_NAME,
		.owner = THIS_MODULE,
		.of_match_table = dras_fm_dab_adc_dac_of_match,
	},
};

module_platform_driver(dras_fm_dab_adc_dac_driver);

MODULE_AUTHOR("Andreas Zutter <zutter@precisionwave.com>");
MODULE_DESCRIPTION("DRAS FM DAB ADC DAC FPGA-IP driver");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("platform:"DRIVER_NAME);
