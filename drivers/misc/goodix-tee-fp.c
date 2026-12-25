// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goodix fingerprint sensors behind a trusted application
 *
 * The sensor hangs on an SPI controller that belongs to the TEE. The trusted
 * application does all transfers and keeps pictures and templates to itself.
 * It has no access to the supply, the reset line, the clock of the controller
 * and the interrupt of the sensor, so this driver works them for its client.
 *
 * Based on gf_spi_tee.c from the kernel sources of the Nothing CMF Phone 2 Pro.
 */

#include <linux/atomic.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/regulator/consumer.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include <uapi/misc/goodix_tee_fp.h>

struct goodix_fp {
	struct miscdevice misc;
	struct regulator *vdd;
	struct gpio_desc *reset;
	struct clk *clk;
	struct pinctrl *pinctrl;
	struct pinctrl_state *pins_off;
	struct pinctrl_state *pins_on;
	int irq;
	struct mutex lock; /* protects the states below */
	bool open;
	bool power_on;
	bool clk_on;
	bool irq_on;
	atomic_t events;
	wait_queue_head_t wait;
};

static irqreturn_t goodix_fp_irq(int irq, void *data)
{
	struct goodix_fp *fp = data;

	atomic_inc(&fp->events);
	wake_up_interruptible(&fp->wait);
	return IRQ_HANDLED;
}

static int goodix_fp_set_power(struct goodix_fp *fp, bool on)
{
	int ret;

	if (fp->power_on == on)
		return 0;
	gpiod_set_value_cansleep(fp->reset, 1);
	if (on) {
		ret = regulator_enable(fp->vdd);
		if (ret)
			return ret;
		usleep_range(15000, 16000);
		gpiod_set_value_cansleep(fp->reset, 0);
		ret = pinctrl_select_state(fp->pinctrl, fp->pins_on);
	} else {
		/* Do not feed the sensor through its SPI lines */
		pinctrl_select_state(fp->pinctrl, fp->pins_off);
		ret = regulator_disable(fp->vdd);
	}
	fp->power_on = on;
	return ret;
}

static int goodix_fp_set_clk(struct goodix_fp *fp, bool on)
{
	int ret;

	if (fp->clk_on == on)
		return 0;
	if (on) {
		ret = clk_prepare_enable(fp->clk);
		if (ret)
			return ret;
	} else {
		clk_disable_unprepare(fp->clk);
	}
	fp->clk_on = on;
	return 0;
}

static int goodix_fp_set_irq(struct goodix_fp *fp, bool on)
{
	if (fp->irq_on == on)
		return 0;
	if (on)
		enable_irq(fp->irq);
	else
		disable_irq(fp->irq);
	fp->irq_on = on;
	return 0;
}

static long goodix_fp_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct goodix_fp *fp = container_of(file->private_data, struct goodix_fp, misc);

	guard(mutex)(&fp->lock);
	switch (cmd) {
	case GF_IOC_RESET:
		gpiod_set_value_cansleep(fp->reset, 1);
		usleep_range(5000, 6000);
		/* Without its supply the sensor stays in reset */
		if (fp->power_on) {
			gpiod_set_value_cansleep(fp->reset, 0);
			msleep(60);
		}
		return 0;
	case GF_IOC_ENABLE_IRQ:
	case GF_IOC_DISABLE_IRQ:
		return goodix_fp_set_irq(fp, cmd == GF_IOC_ENABLE_IRQ);
	case GF_IOC_ENABLE_SPI_CLK:
	case GF_IOC_DISABLE_SPI_CLK:
		return goodix_fp_set_clk(fp, cmd == GF_IOC_ENABLE_SPI_CLK);
	case GF_IOC_ENABLE_POWER:
	case GF_IOC_DISABLE_POWER:
		return goodix_fp_set_power(fp, cmd == GF_IOC_ENABLE_POWER);
	default:
		return -ENOTTY;
	}
}

static ssize_t goodix_fp_read(struct file *file, char __user *buf, size_t count, loff_t *pos)
{
	struct goodix_fp *fp = container_of(file->private_data, struct goodix_fp, misc);
	int ret;

	if (!count)
		return 0;
	while (atomic_dec_if_positive(&fp->events) < 0) {
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(fp->wait, atomic_read(&fp->events));
		if (ret)
			return ret;
	}
	return put_user(1, buf) ? -EFAULT : 1;
}

static __poll_t goodix_fp_poll(struct file *file, poll_table *wait)
{
	struct goodix_fp *fp = container_of(file->private_data, struct goodix_fp, misc);

	poll_wait(file, &fp->wait, wait);
	return atomic_read(&fp->events) ? EPOLLIN | EPOLLRDNORM : 0;
}

static int goodix_fp_open(struct inode *inode, struct file *file)
{
	struct goodix_fp *fp = container_of(file->private_data, struct goodix_fp, misc);

	guard(mutex)(&fp->lock);
	if (fp->open)
		return -EBUSY;
	fp->open = true;
	atomic_set(&fp->events, 0);
	return nonseekable_open(inode, file);
}

static int goodix_fp_release(struct inode *inode, struct file *file)
{
	struct goodix_fp *fp = container_of(file->private_data, struct goodix_fp, misc);

	guard(mutex)(&fp->lock);
	goodix_fp_set_irq(fp, false);
	goodix_fp_set_clk(fp, false);
	goodix_fp_set_power(fp, false);
	fp->open = false;
	return 0;
}

static const struct file_operations goodix_fp_fops = {
	.owner = THIS_MODULE,
	.open = goodix_fp_open,
	.release = goodix_fp_release,
	.read = goodix_fp_read,
	.poll = goodix_fp_poll,
	.unlocked_ioctl = goodix_fp_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static int goodix_fp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct goodix_fp *fp;
	int ret;

	fp = devm_kzalloc(dev, sizeof(*fp), GFP_KERNEL);
	if (!fp)
		return -ENOMEM;

	fp->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(fp->vdd))
		return dev_err_probe(dev, PTR_ERR(fp->vdd), "no supply\n");

	fp->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(fp->reset))
		return dev_err_probe(dev, PTR_ERR(fp->reset), "no reset line\n");

	fp->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(fp->clk))
		return dev_err_probe(dev, PTR_ERR(fp->clk), "no clock\n");

	/* The driver core has selected the pins for the unpowered sensor */
	fp->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(fp->pinctrl))
		return dev_err_probe(dev, PTR_ERR(fp->pinctrl), "no pins\n");
	fp->pins_off = pinctrl_lookup_state(fp->pinctrl, PINCTRL_STATE_DEFAULT);
	fp->pins_on = pinctrl_lookup_state(fp->pinctrl, "active");
	if (IS_ERR(fp->pins_off) || IS_ERR(fp->pins_on))
		return dev_err_probe(dev, -ENODEV, "no pin states\n");

	ret = devm_mutex_init(dev, &fp->lock);
	if (ret)
		return ret;
	init_waitqueue_head(&fp->wait);

	fp->irq = platform_get_irq(pdev, 0);
	if (fp->irq < 0)
		return fp->irq;
	ret = devm_request_irq(dev, fp->irq, goodix_fp_irq, IRQF_NO_AUTOEN, "goodix_fp", fp);
	if (ret)
		return ret;

	fp->misc.minor = MISC_DYNAMIC_MINOR;
	fp->misc.name = "goodix_fp";
	fp->misc.fops = &goodix_fp_fops;
	fp->misc.parent = dev;
	platform_set_drvdata(pdev, fp);
	return misc_register(&fp->misc);
}

static void goodix_fp_remove(struct platform_device *pdev)
{
	struct goodix_fp *fp = platform_get_drvdata(pdev);

	misc_deregister(&fp->misc);
}

static const struct of_device_id goodix_fp_of_match[] = {
	{ .compatible = "goodix,gw9598" },
	{ }
};
MODULE_DEVICE_TABLE(of, goodix_fp_of_match);

static struct platform_driver goodix_fp_driver = {
	.probe = goodix_fp_probe,
	.remove = goodix_fp_remove,
	.driver = {
		.name = "goodix-tee-fp",
		.of_match_table = goodix_fp_of_match,
		/* An open file keeps the module, but not the device */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(goodix_fp_driver);

MODULE_DESCRIPTION("Goodix fingerprint sensors behind a trusted application");
MODULE_LICENSE("GPL");
