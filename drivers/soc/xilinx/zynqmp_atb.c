// SPDX-License-Identifier: GPL-2.0-or-later
/**
 * Implementation of Xilinx ZynqMP AXI Timeout Block peripheral driver.
 *
 * Copyright (C) 2025 ICEYE,
 * Maciej Andrzejewski <maciej.andrzejewski@iceye.com>
 */

#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/slab.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/printk.h>

// ATB register base for FPD and LTB
#define FPD_SLCR_ATB_BASE_ADDR 0x00FD616000
#define LPD_SLCR_ATB_BASE_ADDR 0x00FF416000

// ATB register offsets
#define ERR_ATB_ISR_REG 0x00
#define ERR_ATB_IMR_REG 0x04
#define ERR_ATB_IER_REG 0x08
#define ERR_ATB_IDR_REG 0x0C
#define ATB_CMD_STORE_EN_REG 0x10
#define ATB_RESP_EN_REG 0x14
#define ATB_RESP_TYPE_REG 0x18
#define ATB_PRESCALE_REG 0x20

#define ATB_PRESCALER_EN_MASK 0x10000
#define ATB_PRESCALER_TIMEOUT_VAL 0x100

// ATB interrupt masks
#define LPD_ATB_LPDM_MASK 0x1

#define LPD_ATB_AFIFS2_MASK 0x2
#define FPD_ATB_FPDS_MASK 0x1
#define FPD_ATB_AFIFS0_MASK 0x2
#define FPD_ATB_AFIFS1_MASK 0x4

// IRQ numbers
#define IRQ_PLATFORM_SPECIFIC_OFFSET 32
#define IRQ_ZYNQMP_GIC_ATB_FPD (153 - IRQ_PLATFORM_SPECIFIC_OFFSET)
#define IRQ_ZYNQMP_GIC_ATB_LPD (86 - IRQ_PLATFORM_SPECIFIC_OFFSET)

#define MOD_NAME "atb"

/**
 * atb_domain_config - ATB domain configuration structure
 * @base: SLCR base address mapping
 * @opt_val: Holds bit mask for ATB instance selection
 * @irq: Mapped IRQ number
 * @init: ATB domain has been initialized
 */
struct atb_domain_config {
	void __iomem *base;

	u32 opt_val;
	int irq;
	bool init;
};

/**
 * atb_config - ATB all domains configuration structure
 * @fpd: FPD domain configuration
 * @lpd: LPD domain configuration
 */
struct atb_config {
	struct atb_domain_config fpd;
	struct atb_domain_config lpd;
};

/**
 * atb_read - Read from ATB register
 * @cfg: Pointer to ATB domain configuration
 * @addr: Register offset
 * @return: Read value
 */
static inline u32 atb_read(struct atb_domain_config *cfg, uintptr_t addr)
{
	return readl(cfg->base + addr);
}

/**
 * atb_write - Write to ATB register
 * @cfg: Pointer to ATB domain configuration
 * @value: Value to write
 * @addr: Register offset
 */
static inline void atb_write(struct atb_domain_config *cfg, u32 value,
			     uintptr_t addr)
{
	writel(value, cfg->base + addr);
}

/**
 * irq_handler - IRQ handler for ATB timeouts
 * @irq: IRQ number. Must be one of IRQ_ZYNQMP_GIC_ATB_FPD or
 * IRQ_ZYNQMP_GIC_ATB_LPD
 * @data: Pointer to platform device
 */
static irqreturn_t irq_handler(int irq, void *data)
{
	irqreturn_t ret = IRQ_NONE;
	u32 val;
	struct atb_config *config;

	config = platform_get_drvdata((struct platform_device *)data);
	if (!config) {
		printk_deferred(KERN_ERR "%s: config is NULL in %s\n", MOD_NAME,
				__func__);
		return IRQ_NONE;
	}

	if (irq == config->fpd.irq && config->fpd.init) {
		val = atb_read(&config->fpd, ERR_ATB_ISR_REG);

		if (val & FPD_ATB_FPDS_MASK) {
			atb_write(&config->fpd, FPD_ATB_FPDS_MASK,
				  ERR_ATB_ISR_REG);
			ret = IRQ_HANDLED;
			printk_deferred(KERN_ERR
					"%s: Timeout detected on ATB FPD: FPDS\n",
					MOD_NAME);
		}
		if (val & FPD_ATB_AFIFS0_MASK) {
			atb_write(&config->fpd, FPD_ATB_AFIFS0_MASK,
				  ERR_ATB_ISR_REG);
			ret = IRQ_HANDLED;
			printk_deferred(
				KERN_ERR
				"%s: Timeout detected on ATB FPD: AFIFS0\n",
				MOD_NAME);
		}
		if (val & FPD_ATB_AFIFS1_MASK) {
			atb_write(&config->fpd, FPD_ATB_AFIFS1_MASK,
				  ERR_ATB_ISR_REG);
			ret = IRQ_HANDLED;
			printk_deferred(
				KERN_ERR
				"%s: Timeout detected on ATB FPD: AFIFS1\n",
				MOD_NAME);
		}
	} else if (irq == config->lpd.irq && config->lpd.init) {
		val = atb_read(&config->lpd, ERR_ATB_ISR_REG);

		if (val & LPD_ATB_LPDM_MASK) {
			atb_write(&config->lpd, LPD_ATB_LPDM_MASK,
				  ERR_ATB_ISR_REG);
			ret = IRQ_HANDLED;
			printk_deferred(KERN_ERR
					"%s: Timeout detected on ATB LPD: LPDM\n",
					MOD_NAME);
		}
		if (val & LPD_ATB_AFIFS2_MASK) {
			atb_write(&config->lpd, LPD_ATB_AFIFS2_MASK,
				  ERR_ATB_ISR_REG);
			ret = IRQ_HANDLED;
			printk_deferred(
				KERN_ERR
				"%s: Timeout detected on ATB LPD: AFIFS2\n",
				MOD_NAME);
		}
	}

	return ret;
}

/**
 * read_dts - Read DTS configuration for the driver
 * @config: Pointer to driver configuration
 * @return: 0 on success, otherwise error code
 */
static int read_dts(struct device *dev, struct atb_config *config)
{
	struct device_node *np;

	np = of_find_node_by_name(NULL, MOD_NAME);
	if (!np) {
		dev_err(dev, "unable to find device tree node '%s'", MOD_NAME);
		return -ENODEV;
	}

	// FPD domain
	config->fpd.opt_val = 0;
	if (of_property_read_bool(np, "fpd_afifs1_enable"))
		config->fpd.opt_val |= FPD_ATB_AFIFS1_MASK;
	if (of_property_read_bool(np, "fpd_afifs0_enable"))
		config->fpd.opt_val |= FPD_ATB_AFIFS0_MASK;
	if (of_property_read_bool(np, "fpd_fpds_enable"))
		config->fpd.opt_val |= FPD_ATB_FPDS_MASK;

	// LPD domain
	config->lpd.opt_val = 0;
	if (of_property_read_bool(np, "lpd_afifs2_enable"))
		config->lpd.opt_val |= LPD_ATB_AFIFS2_MASK;
	if (of_property_read_bool(np, "lpd_lpdm_enable"))
		config->lpd.opt_val |= LPD_ATB_LPDM_MASK;

	dev_dbg(dev, "FPD option mask: %u, LPD option mask: %u",
		config->fpd.opt_val, config->lpd.opt_val);

	return 0;
}

/**
 * map_irq - Map IRQ number to IRQ domain
 * @dev: Pointer to device
 * @irq: IRQ number
 * @return: Mapped IRQ number
 */
static int map_irq(struct device *dev, int irq)
{
	int irq_mapped;
	struct device_node *node;
	struct irq_domain *domain;
	struct irq_fwspec spec = { .param_count = 3,
				   .param = { 0 /* gic */, irq,
					      4 /* high level */ } };

	node = of_find_node_by_name(NULL, "interrupt-controller");
	if (!node) {
		dev_err(dev, "could not find GIC device node");
		return -EFAULT;
	}

	domain = irq_find_host(node);
	if (!domain) {
		dev_err(dev, "could not find IRQ domain");
		return -EFAULT;
	}

	spec.fwnode = domain->fwnode;

	irq_mapped = irq_create_fwspec_mapping(&spec);
	dev_dbg(dev, "mapped IRQ %d, onto: %d", irq, irq_mapped);

	return irq_mapped;
}

/**
 * atb_domain_setup - Setup ATB in a domain
 * @cfg: Pointer to ATB domain configuration
 * @pdev: Pointer to platform device
 * @base: Base address of the ATB domain
 * @irq: IRQ number
 * @domain_name: Domain name
 * @irq_name: IRQ name
 * @return: 0 on success, otherwise error code
 */
static int atb_domain_setup(struct atb_domain_config *cfg,
			    struct platform_device *pdev, uintptr_t base,
			    int irq, const char *domain_name,
			    const char *irq_name)
{
	struct device *dev = &pdev->dev;

	// get physical address
	cfg->base = devm_ioremap(dev, base, SZ_64);
	if (!cfg->base) {
		dev_err(dev, "failed to map %s base address", domain_name);
		return -1;
	}

	// map IRQ
	irq = map_irq(dev, irq);
	if (irq <= 0) {
		dev_err(dev, "failed to map ATB %s IRQ", domain_name);
		return -2;
	}
	cfg->irq = irq;

	// request IRQ
	if (devm_request_irq(dev, irq, irq_handler, IRQF_SHARED, irq_name,
			     pdev)) {
		dev_err(dev, "failed to request ATB %s IRQ.", domain_name);
		return -3;
	}

	// disable ATB for configuration
	atb_write(cfg, 0x0, ATB_RESP_EN_REG);

	// response type: ATB returns 'SLVERR' on timeout
	// which results in app 'bus fault'
	atb_write(cfg, cfg->opt_val, ATB_RESP_TYPE_REG);
	atb_write(cfg, cfg->opt_val, ATB_CMD_STORE_EN_REG);

	// timeout prescaler: 16b - enable, 15:0b - prescaler value
	// based on 100 MHz clock
	atb_write(cfg, (ATB_PRESCALER_EN_MASK + ATB_PRESCALER_TIMEOUT_VAL),
		  ATB_PRESCALE_REG);

	// clear interrupt flags
	atb_write(cfg, cfg->opt_val, ERR_ATB_ISR_REG);

	// enable selected interrupts
	atb_write(cfg, cfg->opt_val, ERR_ATB_IER_REG);

	// enable ATB
	atb_write(cfg, cfg->opt_val, ATB_RESP_EN_REG);

	cfg->init = true;

	return 0;
}

/**
 * atb_probe - Probe function for the driver
 * @pdev: Pointer to platform device
 * @return: 0 on success, otherwise error code
 */
static int atb_probe(struct platform_device *pdev)
{
	int ret;
	struct atb_config *config;
	struct device *dev = &pdev->dev;

	config = devm_kzalloc(dev, sizeof(*config), GFP_KERNEL);
	if (!config)
		return -ENOMEM;

	platform_set_drvdata(pdev, config);

	// read DTS config
	ret = read_dts(dev, config);
	if (ret) {
		dev_err(dev, "failed to read DTS: %d", ret);
		goto err;
	}

	// configure FPD
	ret = atb_domain_setup(&config->fpd, pdev, FPD_SLCR_ATB_BASE_ADDR,
			       IRQ_ZYNQMP_GIC_ATB_FPD, "FPD", "atb_fpd_irq");
	if (ret) {
		dev_err(dev, "failed to setup FPD domain: %d", ret);
		goto err;
	} else {
		dev_info(dev, "ATB FPD configured");
	}

	// configure LPD
	ret = atb_domain_setup(&config->lpd, pdev, LPD_SLCR_ATB_BASE_ADDR,
			       IRQ_ZYNQMP_GIC_ATB_LPD, "LPD", "atb_lpd_irq");
	if (ret) {
		dev_err(dev, "failed to setup LPD domain: %d", ret);
		goto err_fpd;
	} else {
		dev_info(dev, "ATB LPD configured");
	}

	return 0;

err_fpd:
	if (config->fpd.init)
		atb_write(&config->fpd, 0x0, ATB_RESP_EN_REG);
err:
	return -EFAULT;
}

/**
 * atb_remove - Remove function for the driver
 * @pdev: Pointer to platform device
 * @return: 0 on success, otherwise error code
 */
static int atb_remove(struct platform_device *pdev)
{
	int val, reg;
	struct device *dev = &pdev->dev;
	struct atb_config *config = platform_get_drvdata(pdev);

	if (!config) {
		dev_err(dev, "config is NULL in remove");
		return -EFAULT;
	}

	// disable ATB
	if (config->fpd.init) {
		val = config->fpd.opt_val;
		reg = atb_read(&config->fpd, ATB_RESP_EN_REG);
		val &= ~reg;
		atb_write(&config->fpd, val, ATB_RESP_EN_REG);
	}
	if (config->lpd.init) {
		val = config->lpd.opt_val;
		reg = atb_read(&config->lpd, ATB_RESP_EN_REG);
		val &= ~reg;
		atb_write(&config->lpd, val, ATB_RESP_EN_REG);
	}

	return 0;
}

static const struct of_device_id atb_of_match[] = {
	{
		.compatible = "xlnx,zynqmp-atb",
	},
	{},
};

static struct platform_driver atb_driver = {
	.probe = atb_probe,
	.remove = atb_remove,
	.driver = {
		.name = MOD_NAME,
		.of_match_table = atb_of_match,
	},
};

static int __init atb_early_init(void)
{
	return platform_driver_register(&atb_driver);
}

arch_initcall(atb_early_init);
