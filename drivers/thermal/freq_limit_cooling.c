// SPDX-License-Identifier: GPL-2.0-only
/*
 * Cooling by fixed frequency limits from the device tree
 *
 * Each cooling state is one limit for the clock of a CPU cluster or of the GPU.
 */

#include <linux/cpufreq.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/property.h>
#include <linux/thermal.h>
#include <linux/units.h>

#define FREQ_LIMIT_MAX_STATES	16

struct freq_limit {
	bool is_cpu;
	union {
		struct freq_qos_request cpu_req;
		struct dev_pm_qos_request dev_req;
	};
	unsigned long state;
	int num;
	u32 hz[FREQ_LIMIT_MAX_STATES];
};

static int freq_limit_get_max_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct freq_limit *fl = cdev->devdata;

	*state = fl->num;
	return 0;
}

static int freq_limit_get_cur_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct freq_limit *fl = cdev->devdata;

	*state = fl->state;
	return 0;
}

static int freq_limit_set_cur_state(struct thermal_cooling_device *cdev, unsigned long state)
{
	struct freq_limit *fl = cdev->devdata;
	s32 khz;
	int ret;

	if (state > fl->num)
		return -EINVAL;

	khz = state ? fl->hz[state - 1] / HZ_PER_KHZ : FREQ_QOS_MAX_DEFAULT_VALUE;
	if (fl->is_cpu)
		ret = freq_qos_update_request(&fl->cpu_req, khz);
	else
		ret = dev_pm_qos_update_request(&fl->dev_req, khz);
	if (ret < 0)
		return ret;

	fl->state = state;
	return 0;
}

static const struct thermal_cooling_device_ops freq_limit_ops = {
	.get_max_state = freq_limit_get_max_state,
	.get_cur_state = freq_limit_get_cur_state,
	.set_cur_state = freq_limit_set_cur_state,
};

static void freq_limit_remove_cpu(void *req)
{
	freq_qos_remove_request(req);
}

static void freq_limit_remove_dev(void *req)
{
	dev_pm_qos_remove_request(req);
}

static int freq_limit_add_cpu(struct device *dev, struct freq_limit *fl, int cpu)
{
	struct cpufreq_policy *policy = cpufreq_cpu_get(cpu);
	int ret;

	if (!policy)
		return dev_err_probe(dev, -EPROBE_DEFER, "CPU %d has no cpufreq\n", cpu);

	fl->is_cpu = true;
	ret = freq_qos_add_request(&policy->constraints, &fl->cpu_req, FREQ_QOS_MAX,
				   FREQ_QOS_MAX_DEFAULT_VALUE);
	cpufreq_cpu_put(policy);
	if (ret < 0)
		return ret;

	return devm_add_action_or_reset(dev, freq_limit_remove_cpu, &fl->cpu_req);
}

static int freq_limit_add_dev(struct device *dev, struct freq_limit *fl, struct device_node *np)
{
	struct platform_device *target = of_find_device_by_node(np);
	int ret;

	if (!target)
		return dev_err_probe(dev, -EPROBE_DEFER, "no device %pOF\n", np);

	/* devfreq follows the requests on its parent, now or when it probes */
	ret = dev_pm_qos_add_request(&target->dev, &fl->dev_req, DEV_PM_QOS_MAX_FREQUENCY,
				     PM_QOS_MAX_FREQUENCY_DEFAULT_VALUE);
	put_device(&target->dev);
	if (ret < 0)
		return ret;

	return devm_add_action_or_reset(dev, freq_limit_remove_dev, &fl->dev_req);
}

static int freq_limit_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct thermal_cooling_device *cdev;
	struct freq_limit *fl;
	int cpu, ret;

	fl = devm_kzalloc(dev, sizeof(*fl), GFP_KERNEL);
	if (!fl)
		return -ENOMEM;

	fl->num = device_property_count_u32(dev, "limits-hz");
	if (fl->num < 1 || fl->num > FREQ_LIMIT_MAX_STATES)
		return dev_err_probe(dev, -EINVAL, "bad limits-hz\n");

	ret = device_property_read_u32_array(dev, "limits-hz", fl->hz, fl->num);
	if (ret)
		return ret;

	struct device_node *np __free(device_node) = of_parse_phandle(dev->of_node, "device", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "no device to limit\n");

	cpu = of_cpu_node_to_id(np);
	if (cpu >= 0)
		ret = freq_limit_add_cpu(dev, fl, cpu);
	else
		ret = freq_limit_add_dev(dev, fl, np);
	if (ret)
		return ret;

	cdev = devm_thermal_of_cooling_device_register(dev, 0, dev_name(dev), fl,
						       &freq_limit_ops);

	return PTR_ERR_OR_ZERO(cdev);
}

static const struct of_device_id freq_limit_of_match[] = {
	{ .compatible = "frequency-limit-cooling" },
	{ }
};
MODULE_DEVICE_TABLE(of, freq_limit_of_match);

static struct platform_driver freq_limit_driver = {
	.driver = {
		.name = "freq-limit-cooling",
		.of_match_table = freq_limit_of_match,
	},
	.probe = freq_limit_probe,
};
module_platform_driver(freq_limit_driver);

MODULE_DESCRIPTION("Cooling by fixed frequency limits");
MODULE_LICENSE("GPL");
