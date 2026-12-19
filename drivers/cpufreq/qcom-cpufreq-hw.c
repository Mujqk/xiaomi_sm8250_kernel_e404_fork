// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2018-2020, The Linux Foundation. All rights reserved.
 */

#include <linux/capability.h>
#if defined(CONFIG_BOARD_MUNCH) && defined(CONFIG_E404_ATTRIBUTES)
#include <linux/e404_attributes.h>
#define MUNCH_EFFCPU (early_effcpu == 1)
#else
#define MUNCH_EFFCPU false
#endif
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/timekeeping.h>
#include <linux/math64.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/pm_opp.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/topology.h>
#include <linux/units.h>
#include <linux/bitfield.h>
#include <linux/qcom-cpufreq-hw.h>
#include <linux/fie.h>
#include <linux/energy_model.h>
#include <linux/cpu_cooling.h>

#define CREATE_TRACE_POINTS
#include <trace/events/dcvsh.h>

#define LUT_MAX_ENTRIES			40U
#define CORE_COUNT_VAL(val)		(((val) & (GENMASK(18, 16))) >> 16)
#define LUT_ROW_SIZE			32
#define CLK_HW_DIV			2
#define GT_IRQ_STATUS			BIT(2)
#define MAX_FN_SIZE			20
#define LIMITS_POLLING_DELAY_MS		1

#define CYCLE_CNTR_OFFSET(c, m, acc_count)				\
			(acc_count ? ((c - cpumask_first(m) + 1) * 4) : 0)

enum {
	CPUFREQ_HW_LOW_TEMP_LEVEL,
	CPUFREQ_HW_HIGH_TEMP_LEVEL,
};

enum {
	REG_ENABLE,
	REG_FREQ_LUT_TABLE,
	REG_VOLT_LUT_TABLE,
	REG_PERF_STATE,
	REG_CYCLE_CNTR,
	REG_DOMAIN_STATE,
	REG_INTR_EN,
	REG_INTR_CLR,
	REG_INTR_STATUS,

	REG_ARRAY_SIZE,
};

static unsigned int lut_row_size = LUT_ROW_SIZE;
static unsigned int lut_max_entries = LUT_MAX_ENTRIES;
static bool accumulative_counter;
static bool hp_registered;

struct skipped_freq {
	bool skip;
	u32 freq;
	u32 cc;
	u32 prev_index;
	u32 prev_freq;
	u32 prev_cc;
	u32 high_temp_index;
	u32 low_temp_index;
	u32 final_index;
	spinlock_t lock;
};

struct cpufreq_qcom {
#ifdef CONFIG_BOARD_MUNCH
	u32 ab_seq;
	u32 gold_stage;
	bool prime_domain;
	bool prime_notify;
	bool prime_tested;
	char ab_report[192];
#endif
	struct cpufreq_frequency_table *table;
	cpumask_t *opp_cpus;
	void __iomem *reg_bases[REG_ARRAY_SIZE];
	cpumask_t related_cpus;
	unsigned int max_cores;
	unsigned int lut_max_entries;
	unsigned long xo_rate;
	unsigned long cpu_hw_rate;
	unsigned long dcvsh_freq_limit;
	unsigned int max_freq;
	struct delayed_work freq_poll_work;
	struct mutex dcvsh_lock;
	struct device_attribute freq_limit_attr;
	struct skipped_freq skip_data;
	int dcvsh_irq;
	char dcvsh_irq_name[MAX_FN_SIZE];

	struct device *irq_dev;
	struct thermal_cooling_device *cdev;
	enum {
		LMH_OFFLINE,
		LMH_ARMED,
		LMH_POLLING,
	} lmh_state;
};

struct cpufreq_counter {
	u64 total_cycle_counter;
	u32 prev_cycle_counter;
	spinlock_t lock;
};

struct cpufreq_cooling_cdev {
	struct cpufreq_cooling_cdev *next;
	int cpu_id;
	bool cpu_cooling_state;
	struct thermal_cooling_device *cdev;
	struct device_node *np;
};

struct cpufreq_qcom_boost {
	struct cpufreq_qcom *c;
	unsigned int max_index;
};

static DEFINE_PER_CPU(struct cpufreq_qcom_boost, cpufreq_boost_pcpu);

static const u16 cpufreq_qcom_std_offsets[REG_ARRAY_SIZE] = {
	[REG_ENABLE]		= 0x0,
	[REG_FREQ_LUT_TABLE]	= 0x110,
	[REG_VOLT_LUT_TABLE]	= 0x114,
	[REG_PERF_STATE]	= 0x920,
	[REG_CYCLE_CNTR]	= 0x9c0,
};

static const u16 cpufreq_qcom_epss_std_offsets[REG_ARRAY_SIZE] = {
	[REG_ENABLE]		= 0x0,
	[REG_FREQ_LUT_TABLE]	= 0x100,
	[REG_VOLT_LUT_TABLE]	= 0x200,
	[REG_PERF_STATE]	= 0x320,
	[REG_CYCLE_CNTR]	= 0x3c4,
	[REG_DOMAIN_STATE]	= 0x020,
	[REG_INTR_EN]		= 0x304,
	[REG_INTR_CLR]		= 0x308,
	[REG_INTR_STATUS]	= 0x30C,
};

static struct cpufreq_counter qcom_cpufreq_counter[NR_CPUS];
static struct cpufreq_qcom *qcom_freq_domain_map[NR_CPUS];

static unsigned int qcom_cpufreq_hw_get(unsigned int cpu);

static ssize_t dcvsh_freq_limit_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct cpufreq_qcom *c = container_of(attr, struct cpufreq_qcom,
						freq_limit_attr);
	return snprintf(buf, PAGE_SIZE, "%lu\n", READ_ONCE(c->dcvsh_freq_limit));
}

static void qcom_lmh_dcvs_notify(struct cpufreq_qcom *c)
{
	int cpu = cpumask_first(&c->related_cpus);
	struct device *dev = get_cpu_device(cpu);
	unsigned long freq_hz, requested_freq, throttled_freq, thermal_pressure;
	struct dev_pm_opp *opp;

	if (!dev)
		return;

	/*
	 * Get the h/w throttled frequency, normalize it using the registered
	 * OPP table and use it to calculate thermal pressure. Normalization
	 * avoids acting on a raw HW frequency that falls between two OPP
	 * entries, which would produce an inaccurate pressure value.
	 */
	freq_hz = (readl_relaxed(c->reg_bases[REG_DOMAIN_STATE]) & 0xff)
			* c->xo_rate;

	opp = dev_pm_opp_find_freq_floor(dev, &freq_hz);
	if (IS_ERR(opp) && PTR_ERR(opp) == -ERANGE)
		opp = dev_pm_opp_find_freq_ceil(dev, &freq_hz);

	if (IS_ERR(opp))
		dev_warn(dev, "Can't find the OPP for throttling: %pe!\n", opp);
	else
		dev_pm_opp_put(opp);

	throttled_freq = thermal_pressure = freq_hz / HZ_PER_KHZ;
	requested_freq = qcom_cpufreq_hw_get(cpu);

	/*
	 * In the unlikely case the policy is unregistered, do not enable
	 * polling or the h/w interrupt.
	 */
	mutex_lock(&c->dcvsh_lock);
	if (c->lmh_state != LMH_POLLING)
		goto out;

	/* Release only the LMh vote when hardware meets the request. */
	if (throttled_freq >= requested_freq) {
		thermal_pressure = c->max_freq;
		c->lmh_state = LMH_ARMED;
		enable_irq(c->dcvsh_irq);
		trace_dcvsh_throttle(cpu, 0);
	} else {
		mod_delayed_work(system_highpri_wq, &c->freq_poll_work,
				 msecs_to_jiffies(LIMITS_POLLING_DELAY_MS));
	}

	/*
	 * Route the LMh-reported throttled frequency through FIE's thermal
	 * pressure aggregation. FIE combines this with its own measured HW
	 * throttle detection for a more accurate thermal pressure report.
	 * Only re-send the cpufreq thermal source when the LMh-reported cap
	 * actually changes.
	 */
	if (READ_ONCE(c->dcvsh_freq_limit) != thermal_pressure) {
		WRITE_ONCE(c->dcvsh_freq_limit, thermal_pressure);
		fie_cpufreq_pressure(cpu,
				     thermal_pressure >= c->max_freq ?
				     UINT_MAX : thermal_pressure);
	}

	trace_dcvsh_freq(cpu, requested_freq, throttled_freq, thermal_pressure);

out:
	mutex_unlock(&c->dcvsh_lock);
}

static void limits_dcvsh_poll(struct work_struct *work)
{
	struct cpufreq_qcom *c = container_of(work, struct cpufreq_qcom,
					      freq_poll_work.work);

	qcom_lmh_dcvs_notify(c);
}

static bool dcvsh_core_count_change(struct cpufreq_qcom *c)
{
	bool ret = false;
	unsigned long freq, flags;
	u32 index, regval;

	spin_lock_irqsave(&c->skip_data.lock, flags);
	index = readl_relaxed(c->reg_bases[REG_PERF_STATE]);

	freq = readl_relaxed(c->reg_bases[REG_DOMAIN_STATE]) & GENMASK(7, 0);
	freq = DIV_ROUND_CLOSEST_ULL(freq * c->xo_rate, 1000);

	if ((index == c->skip_data.final_index) &&
			(freq == c->skip_data.prev_freq)) {
		regval = readl_relaxed(c->reg_bases[REG_INTR_CLR]);
		regval |= GT_IRQ_STATUS;
		writel_relaxed(regval, c->reg_bases[REG_INTR_CLR]);
		pr_debug("core count change index IRQ received\n");
		ret = true;
	}

	spin_unlock_irqrestore(&c->skip_data.lock, flags);

	return ret;
}

static irqreturn_t dcvsh_handle_isr(int irq, void *data)
{
	struct cpufreq_qcom *c = data;
	u32 regval;

	regval = readl_relaxed(c->reg_bases[REG_INTR_STATUS]);
	if (!(regval & GT_IRQ_STATUS))
		return IRQ_HANDLED;

	/* Keep downstream skip_data handling intact */
	if (c->skip_data.skip && dcvsh_core_count_change(c))
		return IRQ_HANDLED;

	mutex_lock(&c->dcvsh_lock);
	if (c->lmh_state != LMH_ARMED)
		goto out;

	c->lmh_state = LMH_POLLING;
	disable_irq_nosync(irq);

	regval = readl_relaxed(c->reg_bases[REG_INTR_CLR]);
	regval |= GT_IRQ_STATUS;
	writel_relaxed(regval, c->reg_bases[REG_INTR_CLR]);

	trace_dcvsh_throttle(cpumask_first(&c->related_cpus), 1);
	mod_delayed_work(system_highpri_wq, &c->freq_poll_work, 0);
out:
	mutex_unlock(&c->dcvsh_lock);

	return IRQ_HANDLED;
}

u64 qcom_cpufreq_get_cpu_cycle_counter(int cpu)
{
	struct cpufreq_counter *cpu_counter;
	struct cpufreq_qcom *cpu_domain;
	u64 cycle_counter_ret;
	unsigned long flags;
	u16 offset;
	u32 val;

	cpu_domain = qcom_freq_domain_map[cpu];
	cpu_counter = &qcom_cpufreq_counter[cpu];
	spin_lock_irqsave(&cpu_counter->lock, flags);

	offset = CYCLE_CNTR_OFFSET(cpu, &cpu_domain->related_cpus,
					accumulative_counter);
	val = readl_relaxed_no_log(cpu_domain->reg_bases[REG_CYCLE_CNTR] +
				   offset);

	/* Subtract at the hardware counter width before widening the delta. */
	cpu_counter->total_cycle_counter +=
		(u32)(val - cpu_counter->prev_cycle_counter);
	cpu_counter->prev_cycle_counter = val;
	cycle_counter_ret = cpu_counter->total_cycle_counter;
	spin_unlock_irqrestore(&cpu_counter->lock, flags);

	return cycle_counter_ret;
}
EXPORT_SYMBOL_GPL(qcom_cpufreq_get_cpu_cycle_counter);

static int
qcom_cpufreq_hw_target_index(struct cpufreq_policy *policy,
			     unsigned int index)
{
	struct cpufreq_qcom *c = policy->driver_data;
	unsigned long flags;

	if (c->skip_data.skip && index == c->skip_data.high_temp_index) {
		spin_lock_irqsave(&c->skip_data.lock, flags);
		index = c->skip_data.final_index;
		writel_relaxed(index, c->reg_bases[REG_PERF_STATE]);
		fie_rate_set(policy->cpu, c->table[index].driver_data);
		spin_unlock_irqrestore(&c->skip_data.lock, flags);
	} else {
		local_irq_save(flags);
#ifdef CONFIG_BOARD_MUNCH
		if (c->prime_domain) {
			spin_lock(&c->skip_data.lock);
			writel_relaxed(index, c->reg_bases[REG_PERF_STATE]);
			spin_unlock(&c->skip_data.lock);
		} else if (cpumask_first(&c->related_cpus) == 4) {
			spin_lock(&c->skip_data.lock);
			c->ab_seq++;
			writel(index, c->reg_bases[REG_PERF_STATE]);
			spin_unlock(&c->skip_data.lock);
		} else
#endif
			writel_relaxed(index, c->reg_bases[REG_PERF_STATE]);
		fie_rate_set(policy->cpu, c->table[index].driver_data);
		local_irq_restore(flags);
	}

	return 0;
}

static unsigned int qcom_cpufreq_hw_get(unsigned int cpu)
{
	struct cpufreq_qcom *c;
	unsigned int index;

	c = qcom_freq_domain_map[cpu];
	if (!c)
		return 0;

	/* The domain and LUT remain valid when this CPU is offline. */
	index = readl_relaxed(c->reg_bases[REG_PERF_STATE]);
	index = min(index, c->lut_max_entries - 1);

	return c->table[index].driver_data;
}

static unsigned int
qcom_cpufreq_hw_fast_switch(struct cpufreq_policy *policy,
			    unsigned int target_freq)
{
	int index;

	index = policy->cached_resolved_idx;
	if (index < 0)
		return 0;

	if (qcom_cpufreq_hw_target_index(policy, index))
		return 0;

	return policy->freq_table[index].frequency;
}

static int qcom_cpufreq_hw_cpu_init(struct cpufreq_policy *policy)
{
	struct em_data_callback em_cb = EM_DATA_CB(of_dev_pm_opp_get_cpu_power);
	struct cpufreq_qcom *c;
	struct device *cpu_dev;
	unsigned int max_freq;
	int i, ret;

	cpu_dev = get_cpu_device(policy->cpu);
	if (!cpu_dev) {
		pr_err("%s: failed to get cpu%d device\n", __func__,
				policy->cpu);
		return -ENODEV;
	}

	c = qcom_freq_domain_map[policy->cpu];
	if (!c) {
		pr_err("No scaling support for CPU%d\n", policy->cpu);
		return -ENODEV;
	}

	cpumask_copy(policy->cpus, &c->related_cpus);

	ret = dev_pm_opp_get_opp_count(cpu_dev);
	if (ret <= 0)
		dev_err(cpu_dev, "OPP table is not ready\n");

	policy->fast_switch_possible = true;
	policy->freq_table = c->table;

	/*
	 * Register this frequency domain with FIE now that the freq table is
	 * populated. Scan the table for the max frequency since cpuinfo.max_freq
	 * isn't set until after cpu_init returns.
	 */
	max_freq = 0;
	for (i = 0; policy->freq_table[i].frequency != CPUFREQ_TABLE_END; i++) {
		if (policy->freq_table[i].frequency != CPUFREQ_ENTRY_INVALID &&
		    policy->freq_table[i].frequency > max_freq)
			max_freq = policy->freq_table[i].frequency;
	}
	c->max_freq = max_freq;
	fie_init_cpu_domain(policy->cpus, max_freq);
	fie_rate_set(policy->cpu, qcom_cpufreq_hw_get(policy->cpu));

	policy->driver_data = c;
	policy->dvfs_possible_from_any_cpu = true;

	em_register_perf_domain(policy->cpus, ret, &em_cb);

	if (c->dcvsh_irq > 0 && !c->irq_dev) {
		snprintf(c->dcvsh_irq_name, sizeof(c->dcvsh_irq_name),
					"dcvsh-irq-%d", policy->cpu);
		/* 4.19 lacks IRQF_NO_AUTOEN; set internal flag pre-request. */
		irq_set_status_flags(c->dcvsh_irq, IRQ_NOAUTOEN);
		ret = devm_request_threaded_irq(cpu_dev, c->dcvsh_irq, NULL,
			dcvsh_handle_isr, IRQF_TRIGGER_HIGH | IRQF_ONESHOT |
			IRQF_NO_SUSPEND, c->dcvsh_irq_name, c);
		if (ret) {
			dev_err(cpu_dev, "Failed to register irq %d\n", ret);
			return ret;
		}

		c->irq_dev = get_device(cpu_dev);
		writel_relaxed(0x0, c->reg_bases[REG_INTR_CLR]);

		sysfs_attr_init(&c->freq_limit_attr.attr);
		c->freq_limit_attr.attr.name = "dcvsh_freq_limit";
		c->freq_limit_attr.show = dcvsh_freq_limit_show;
		c->freq_limit_attr.attr.mode = 0444;
		c->dcvsh_freq_limit = U32_MAX;
		if (device_create_file(cpu_dev, &c->freq_limit_attr))
			c->freq_limit_attr.attr.name = NULL;
	}

	return 0;
}

#ifdef CONFIG_BOARD_MUNCH
/* Read the cached rows only. driver_data retains kHz even after DT filtering. */
static ssize_t show_e404_lut(struct cpufreq_policy *policy, char *buf)
{
	const struct cpufreq_qcom *c = policy->driver_data;
	unsigned int i;
	size_t len = 0;

	if (!c || !c->table)
		return -ENODEV;

	for (i = 0; i < c->lut_max_entries && len < PAGE_SIZE - 1; i++) {
		const struct cpufreq_frequency_table *row = &c->table[i];

		len += scnprintf(buf + len, PAGE_SIZE - len,
				 "index=%u kHz=%u dt=%s boost=%u\n",
				 i, row->driver_data,
				 row->frequency == CPUFREQ_ENTRY_INVALID ?
				 "filtered" : "pass",
				 (unsigned int)!!(row->flags & CPUFREQ_BOOST_FREQ));
	}

	return len;
}
cpufreq_freq_attr_ro(e404_lut);

/* Read EPSS rows on demand. Never register the tail as selectable OPPs. */
static ssize_t show_e404_lut_raw(struct cpufreq_policy *policy, char *buf)
{
	const struct cpufreq_qcom *c = policy->driver_data;
	unsigned int i, count = min(lut_max_entries, LUT_MAX_ENTRIES);
	size_t len = 0;

	if (!c || !c->table || lut_row_size != sizeof(u32))
		return -ENODEV;

	for (i = 0; i < count && len < PAGE_SIZE - 1; i++) {
		u32 off = i * sizeof(u32);
		u32 f = readl_relaxed(c->reg_bases[REG_FREQ_LUT_TABLE] + off);
		u32 v = readl_relaxed(c->reg_bases[REG_VOLT_LUT_TABLE] + off);
		unsigned int khz = 0;
		const char *state = "tail";

		if (i < c->lut_max_entries)
			state = c->table[i].frequency == CPUFREQ_ENTRY_INVALID ?
				"filtered" : "pass";
		else if (i == c->lut_max_entries)
			state = "end";

		if (f >> 30)
			khz = c->xo_rate * (f & 0xff) / 1000;
		else if (f || v || i < c->lut_max_entries)
			khz = c->cpu_hw_rate / 1000;

		len += scnprintf(buf + len, PAGE_SIZE - len,
				 "i=%u %s kHz=%u uV=%u cores=%u f=%08x v=%08x\n",
				 i, state, khz, (v & 0xfff) * 1000,
				 (f >> 16) & 0xf, f, v);
	}

	return len;
}
cpufreq_freq_attr_ro(e404_lut_raw);

/* Effective cycles per wall time, including any idle or throttled periods. */
static ssize_t show_e404_measured(struct cpufreq_policy *policy, char *buf)
{
	const struct cpufreq_qcom *c = policy->driver_data;
	unsigned int cpu = policy->cpu;
	void __iomem *counter;
	u32 first, delta;
	u64 start, elapsed, khz;

	if (!c || !cpumask_test_cpu(cpu, &c->related_cpus) || !cpu_online(cpu))
		return -ENODEV;

	counter = c->reg_bases[REG_CYCLE_CNTR] +
		  CYCLE_CNTR_OFFSET(cpu, &c->related_cpus, accumulative_counter);
	first = readl(counter);
	start = ktime_get_ns();
	usleep_range(10000, 11000);
	delta = readl(counter) - first;
	elapsed = ktime_get_ns() - start;
	if (elapsed < 1000000 || elapsed > 100000000)
		return -EAGAIN;

	khz = div64_u64((u64)delta * 1000000, elapsed);
	if (khz > 4000000)
		return -EAGAIN;
	return scnprintf(buf, PAGE_SIZE,
			 "cpu=%u cycles=%u ns=%llu effective_kHz=%llu\n",
			 cpu, delta, (unsigned long long)elapsed,
			 (unsigned long long)khz);
}
cpufreq_freq_attr_ro(e404_measured);

/* Manual Gold EPSS test only. Never publish the duplicate row as an OPP. */
#define GOLD_STOCK 0x4004007eU
#define GOLD_CHECK 0x4004007aU
#define GOLD_TRIAL 0x40040080U

static bool gold_allowed(struct cpufreq_policy *policy, struct cpufreq_qcom *c)
{
	unsigned long limit = READ_ONCE(c->dcvsh_freq_limit);

	return policy->max >= 2419200 && (!limit || limit >= 2419200) &&
		READ_ONCE(c->lmh_state) != LMH_POLLING;
}

static u32 gold_sample(struct cpufreq_qcom *c)
{
	void __iomem *ctr = c->reg_bases[REG_CYCLE_CNTR] +
		CYCLE_CNTR_OFFSET(4, &c->related_cpus, accumulative_counter);
	u64 start, ns, khz;
	u32 first, delta;

	first = readl(ctr);
	start = ktime_get_ns();
	udelay(250);
	delta = readl(ctr) - first;
	ns = ktime_get_ns() - start;
	if (ns < 200000 || ns > 1000000)
		return 0;
	khz = div64_u64((u64)delta * 1000000, ns);
	return khz <= 4000000 ? khz : 0;
}

static ssize_t show_lut_test(struct cpufreq_policy *policy, char *buf)
{
	struct cpufreq_qcom *c = policy->driver_data;

	if (!c || (policy->cpu != 4 && policy->cpu != 7))
		return -ENODEV;
	return scnprintf(buf, PAGE_SIZE, "%s\n", c->ab_report[0] ?
			 c->ab_report : "idle");
}

/*
 * CPUFreq holds the CPU hotplug read lock and policy write semaphore.
 * Fast switches take skip_data.lock and supersede the temporary vote.
 * A rejected MMIO write can cause an external abort before cleanup.
 */
static ssize_t store_gold_test(struct cpufreq_policy *policy,
			       const char *buf, size_t count)
{
	struct cpufreq_qcom *c = policy->driver_data;
	void __iomem *freq, *volt, *row, *reg;
	unsigned long flags;
	bool trial = sysfs_streq(buf, "try2457");
	bool ok;
	u32 i, idx, seq, echo, restored, after;
	u32 a = 0, b = 0, seen = 0, end = 0, last;

	if (!trial && !sysfs_streq(buf, "probe"))
		return -EINVAL;
	if (!c || policy->cpu != 4 || cpumask_first(&c->related_cpus) != 4 ||
	    c->skip_data.skip || lut_row_size != 4 || lut_max_entries < 20 ||
	    c->lut_max_entries != 18 || c->xo_rate != 19200000 ||
	    c->table[17].frequency != 2419200 || c->table[16].frequency != 2342400)
		return -ENODEV;
	if (c->gold_stage != (trial ? 1 : 0))
		return -EPERM;

	freq = c->reg_bases[REG_FREQ_LUT_TABLE];
	volt = c->reg_bases[REG_VOLT_LUT_TABLE];
	reg = c->reg_bases[REG_PERF_STATE];
	row = freq + 18 * 4;
	if (readl(freq + 16 * 4) != GOLD_CHECK)
		return -ENODEV;
	for (i = 17; i <= 19; i++) {
		if (readl(freq + i * 4) != GOLD_STOCK ||
		    readl(volt + i * 4) != 0x001103b8)
			return -ENODEV;
	}

	preempt_disable();
	spin_lock_irqsave(&c->skip_data.lock, flags);
	seq = c->ab_seq;
	idx = readl(reg);
	if (idx > 17 || !gold_allowed(policy, c))
		goto skip;
	if (trial) {
		if (idx != 17)
			goto skip;
		spin_unlock_irqrestore(&c->skip_data.lock, flags);
		a = gold_sample(c);
		spin_lock_irqsave(&c->skip_data.lock, flags);
		idx = readl(reg);
		if (idx != 17 || seq != c->ab_seq || !gold_allowed(policy, c) ||
		    a < 2400000 || a > 2435000)
			goto skip;
	}

	if (readl(row) != GOLD_STOCK || readl(volt + 18 * 4) != 0x001103b8)
		goto skip;
	c->gold_stage = 2;
	writel(trial ? GOLD_TRIAL : GOLD_CHECK, row);
	echo = readl(row);
	if (trial && echo == GOLD_TRIAL && gold_allowed(policy, c) &&
	    readl(reg) == 17 && readl(freq + 17 * 4) == GOLD_STOCK &&
	    readl(volt + 18 * 4) == 0x001103b8) {
		writel(18, reg);
		seen = readl(reg);
		if (seen == 18) {
			spin_unlock_irqrestore(&c->skip_data.lock, flags);
			b = gold_sample(c);
			spin_lock_irqsave(&c->skip_data.lock, flags);
		}
		end = readl(reg);
		if (seq == c->ab_seq)
			writel(17, reg);
	}
	after = readl(reg);
	last = readl(row);
	writel(GOLD_STOCK, row);
	restored = readl(row);
	ok = restored == GOLD_STOCK && after <= 17 &&
		readl(freq + 17 * 4) == GOLD_STOCK &&
		readl(freq + 19 * 4) == GOLD_STOCK &&
		readl(volt + 18 * 4) == 0x001103b8;
	if (trial)
		ok = ok && last == GOLD_TRIAL && seq == c->ab_seq &&
			seen == 18 && end == 18 &&
			after == 17 && b && gold_allowed(policy, c);
	spin_unlock_irqrestore(&c->skip_data.lock, flags);
	preempt_enable();

	if (!trial) {
		if (ok && echo == GOLD_CHECK && last == GOLD_CHECK)
			c->gold_stage = 1;
		scnprintf(c->ab_report, sizeof(c->ab_report),
			  "ready=%d echo=%08x last=%08x restored=%08x after=%u",
			  c->gold_stage == 1, echo, last, restored, after);
	} else {
		scnprintf(c->ab_report, sizeof(c->ab_report),
			  "valid=%d echo=%08x last=%08x restored=%08x after=%u "
			  "A_kHz=%u B_kHz=%u seen=%u end=%u",
			  ok, echo, last, restored, after, a, b, seen, end);
	}
	return count;
skip:
	spin_unlock_irqrestore(&c->skip_data.lock, flags);
	preempt_enable();
	scnprintf(c->ab_report, sizeof(c->ab_report),
		  "skipped idx=%u max_kHz=%u", idx, policy->max);
	return count;
}

/*
 * One manual readback test on an inactive row. Never vote for the marker.
 * An external abort or SError may prevent restoration. No VOLT writes.
 */
#define PRIME20_STOCK 0x400300a6U
#define PRIME20_MARK  (PRIME20_STOCK & ~2U) /* L=164, one bit lower */
#define PRIME20_LOG   "E404_PRIME_LUT_TEST: cpu=7 domain=2 row=20 "

static ssize_t store_prime_test(struct cpufreq_policy *policy,
				const char *buf, size_t count)
{
	struct cpufreq_qcom *c = policy->driver_data;
	void __iomem *freq, *volt, *row, *reg, *state;
	unsigned long flags;
	u32 before, after, ratio, orig, echo, last, restored;
	const char *result = "busy";
	bool intact, stable;
	ssize_t ret = -EBUSY;

	if (!sysfs_streq(buf, "probe20"))
		return -EINVAL;
	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (!c || policy->cpu != 7 || !c->prime_domain)
		return -ENODEV;
	if (c->prime_tested) {
		pr_info(PRIME20_LOG "already attempted, keeping original report\n");
		return -EALREADY;
	}
	if (!READ_ONCE(c->prime_notify) || !c->irq_dev ||
	    IS_ERR_OR_NULL(c->cdev) || !c->table ||
	    cpumask_weight(&c->related_cpus) != 1 ||
	    !cpumask_test_cpu(7, &c->related_cpus) ||
	    lut_row_size != sizeof(u32) || lut_max_entries != 40 ||
	    c->lut_max_entries != 21 || c->xo_rate != 19200000 ||
	    c->max_cores != 4 || c->max_freq != 3187200 ||
	    c->table[19].frequency != 2841600 ||
	    c->table[20].frequency != 3187200 ||
	    c->table[21].frequency != CPUFREQ_TABLE_END ||
	    !c->skip_data.skip || c->skip_data.high_temp_index != 20 ||
	    c->skip_data.low_temp_index != 21) {
		result = "layout_or_cooling";
		ret = -ENODEV;
		goto skipped;
	}

	freq = c->reg_bases[REG_FREQ_LUT_TABLE];
	volt = c->reg_bases[REG_VOLT_LUT_TABLE];
	row = freq + 20 * sizeof(u32);
	reg = c->reg_bases[REG_PERF_STATE];
	state = c->reg_bases[REG_DOMAIN_STATE];

	if (!mutex_trylock(&c->dcvsh_lock))
		goto skipped;
	spin_lock_irqsave(&c->skip_data.lock, flags);
	if (!READ_ONCE(c->prime_notify) || c->skip_data.final_index != 21 ||
	    c->lmh_state != LMH_ARMED ||
	    READ_ONCE(c->dcvsh_freq_limit) < 3187200 ||
	    policy->max != 3187200)
		goto unlock_skip;

	orig = readl(row);
	if (orig != PRIME20_STOCK || readl(freq + 19 * 4) != 0x40040094 ||
	    readl(freq + 21 * 4) != 0x400400a6 ||
	    readl(volt + 20 * 4) != 0x00140438 ||
	    readl(volt + 21 * 4) != 0x00150438) {
		result = "stock_mismatch";
		ret = -ENODEV;
		goto unlock_skip;
	}

	before = readl(reg);
	ratio = readl(state) & 0xff;
	if (before >= 20 || !ratio || ratio > 148 ||
	    c->table[before].frequency != ratio * 19200U ||
	    readl(reg) != before ||
	    (readl(c->reg_bases[REG_INTR_STATUS]) & GT_IRQ_STATUS))
		goto unlock_skip;

	/* No branches, delays, logging or early returns before restoration. */
	c->prime_tested = true;
	writel(PRIME20_MARK, row);
	echo = readl(row);
	last = readl(row);
	writel(orig, row);
	restored = readl(row);
	after = readl(reg);
	intact = restored == orig && readl(freq + 21 * 4) == 0x400400a6 &&
		readl(volt + 20 * 4) == 0x00140438 &&
		readl(volt + 21 * 4) == 0x00150438;
	stable = after == before && (readl(state) & 0xff) == ratio &&
		 !(readl(c->reg_bases[REG_INTR_STATUS]) & GT_IRQ_STATUS);
	spin_unlock_irqrestore(&c->skip_data.lock, flags);
	mutex_unlock(&c->dcvsh_lock);

	if (!intact)
		result = "restore_failed";
	else if (!stable)
		result = "state_changed";
	else if (echo == PRIME20_MARK && last == PRIME20_MARK)
		result = "marker_seen";
	else if (echo == orig && last == orig)
		result = "unchanged";
	else
		result = "inconclusive";

	scnprintf(c->ab_report, sizeof(c->ab_report),
		  "result=%s orig=%08x test=%08x echo=%08x last=%08x "
		  "restored=%08x before=%u after=%u",
		  result, orig, PRIME20_MARK, echo, last, restored, before, after);
	if (!intact) {
		pr_crit(PRIME20_LOG "%s\n", c->ab_report);
		return -EIO;
	}
	pr_info(PRIME20_LOG "%s\n", c->ab_report);
	return count;

unlock_skip:
	spin_unlock_irqrestore(&c->skip_data.lock, flags);
	mutex_unlock(&c->dcvsh_lock);
skipped:
	scnprintf(c->ab_report, sizeof(c->ab_report),
		  "result=skipped reason=%s", result);
	pr_info(PRIME20_LOG "%s\n", c->ab_report);
	return ret;
}

static ssize_t store_lut_test(struct cpufreq_policy *policy,
			      const char *buf, size_t count)
{
	if (policy->cpu == 7)
		return store_prime_test(policy, buf, count);
	return store_gold_test(policy, buf, count);
}

static struct freq_attr e404_lut_test =
	__ATTR(e404_lut_test, 0600, show_lut_test, store_lut_test);
#endif

static struct freq_attr *qcom_cpufreq_hw_attr[] = {
#ifdef CONFIG_BOARD_MUNCH
	&e404_lut,
	&e404_lut_raw,
	&e404_measured,
	&e404_lut_test,
#endif
	&cpufreq_freq_attr_scaling_available_freqs,
	&cpufreq_freq_attr_scaling_boost_freqs,
	NULL
};

static void qcom_cpufreq_ready(struct cpufreq_policy *policy)
{
	struct device_node *np;
	unsigned int cpu = policy->cpu;

	struct cpufreq_qcom *c = qcom_freq_domain_map[cpu];

	if (c->irq_dev) {
		irq_set_affinity_hint(c->dcvsh_irq, &c->related_cpus);
		mutex_lock(&c->dcvsh_lock);

		c->lmh_state = LMH_ARMED;
		enable_irq(c->dcvsh_irq);
		mutex_unlock(&c->dcvsh_lock);
	}

	if (c->cdev)
		return;

	np = of_cpu_device_node_get(cpu);
	if (WARN_ON(!np))
		return;

	/*
	 * For now, just loading the cooling device;
	 * thermal DT code takes care of matching them.
	 */
	if (of_find_property(np, "#cooling-cells", NULL)) {
		c->cdev = of_cpufreq_cooling_register(policy);
		if (IS_ERR(c->cdev)) {
			pr_err("running cpufreq for CPU%d without cooling dev: %ld\n",
			       cpu, PTR_ERR(c->cdev));
			c->cdev = NULL;
		}
	}

	of_node_put(np);
}

static int qcom_cpufreq_exit(struct cpufreq_policy *policy)
{
	struct cpufreq_qcom *c = qcom_freq_domain_map[policy->cpu];

	cpufreq_cooling_unregister(c->cdev);
	c->cdev = NULL;
	return 0;
}

static int qcom_cpufreq_hw_cpu_online(struct cpufreq_policy *policy)
{
	/* The IRQ stays masked until the policy is ready. */
	fie_rate_set(policy->cpu, qcom_cpufreq_hw_get(policy->cpu));
	return 0;
}

static int qcom_cpufreq_hw_cpu_offline(struct cpufreq_policy *policy)
{
	struct cpufreq_qcom *c = qcom_freq_domain_map[policy->cpu];

	fie_rate_set(policy->cpu, 0);
	if (!c || !c->irq_dev)
		return 0;

	mutex_lock(&c->dcvsh_lock);
	/* Polling already owns the disable balanced by the next ->ready(). */
	if (c->lmh_state == LMH_ARMED)
		disable_irq_nosync(c->dcvsh_irq);
	c->lmh_state = LMH_OFFLINE;
	mutex_unlock(&c->dcvsh_lock);

	synchronize_irq(c->dcvsh_irq);
	cancel_delayed_work_sync(&c->freq_poll_work);
	irq_set_affinity_hint(c->dcvsh_irq, NULL);

	fie_cpufreq_pressure(cpumask_first(&c->related_cpus), UINT_MAX);
	WRITE_ONCE(c->dcvsh_freq_limit, U32_MAX);
	trace_dcvsh_throttle(cpumask_first(&c->related_cpus), 0);

	return 0;
}

static struct cpufreq_driver cpufreq_qcom_hw_driver = {
	.flags		= CPUFREQ_NEED_INITIAL_FREQ_CHECK |
			  CPUFREQ_HAVE_GOVERNOR_PER_POLICY,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= qcom_cpufreq_hw_target_index,
	.get		= qcom_cpufreq_hw_get,
	.init		= qcom_cpufreq_hw_cpu_init,
	.fast_switch    = qcom_cpufreq_hw_fast_switch,
	.name		= "qcom-cpufreq-hw",
	.attr		= qcom_cpufreq_hw_attr,
	.boost_enabled	= true,
	.ready		= qcom_cpufreq_ready,
	.online		= qcom_cpufreq_hw_cpu_online,
	.offline	= qcom_cpufreq_hw_cpu_offline,
	.exit		= qcom_cpufreq_exit,
};

static int cpuhp_qcom_online(unsigned int cpu)
{
	struct cpufreq_qcom_boost *b = &per_cpu(cpufreq_boost_pcpu, cpu);
	struct cpufreq_qcom *c = b->c;

	/* A running sibling already has a governor managing this clock. */
	if (cpumask_intersects(&c->related_cpus, cpu_online_mask))
		return 0;

	/* Set the max frequency by default before the governor takes over */
	writel_relaxed(b->max_index, c->reg_bases[REG_PERF_STATE]);
	return 0;
}

static bool of_find_freq(u32 *of_table, int of_len, long frequency)
{
	int i;

	if (!of_table)
		return true;

	for (i = 0; i < of_len; i++) {
		if (frequency == of_table[i])
			return true;
	}

	return false;
}

#ifdef CONFIG_BOARD_MUNCH
#define MUNCH_PRIME_KHZ 3398400U
#define MUNCH_PRIME_HZ  (MUNCH_PRIME_KHZ * HZ_PER_KHZ)

/* CPU7 notify needs two alternate rows at the same top frequency. */
static bool munch_prime_pair(struct cpufreq_qcom *c, unsigned int i,
			     u32 cores, u32 uv)
{
	u32 next, next_uv, j;

	if (!i || i + 1 >= lut_max_entries || lut_row_size != sizeof(u32) ||
	    c->max_cores != 4 || cores != 3 || !uv || c->skip_data.skip ||
	    c->xo_rate != 19200000 || c->dcvsh_irq <= 0 ||
	    cpumask_weight(&c->related_cpus) != 1 ||
	    !cpumask_test_cpu(7, &c->related_cpus) ||
	    c->table[i - 1].frequency != 3187200 ||
	    !IS_ENABLED(CONFIG_CPU_THERMAL) || !IS_ENABLED(CONFIG_THERMAL_OF))
		return false;

	for (j = 0; j < i; j++)
		if (c->table[j].frequency == CPUFREQ_ENTRY_INVALID ||
		    (j && c->table[j].frequency <= c->table[j - 1].frequency))
			return false;

	next = readl_relaxed(c->reg_bases[REG_FREQ_LUT_TABLE] +
			     (i + 1) * lut_row_size);
	next_uv = readl_relaxed(c->reg_bases[REG_VOLT_LUT_TABLE] +
				(i + 1) * lut_row_size);
	return (next >> 30) && FIELD_GET(GENMASK(19, 16), next) == 4 &&
	       (next & 0xff) * c->xo_rate == MUNCH_PRIME_HZ &&
	       (next_uv & 0xfff) * 1000 == uv;
}
#endif

static int qcom_cpufreq_hw_read_lut(struct platform_device *pdev,
				    struct cpufreq_qcom *c,
				    int domain_index)
{
	struct device *dev = &pdev->dev, *cpu_dev;
	void __iomem *base_freq, *base_volt;
	u32 data, src, lval, i, core_count, prev_cc, prev_freq, cur_freq, volt;
	u32 vc;
	u32 max_cc = 0;
	unsigned long cpu;
	int ret, of_len = 0, max_index = -1, startup_index = -1;
	u32 *of_table = NULL;
	char tbl_name[32];
	bool invalidate_freq;

	c->table = devm_kcalloc(dev, lut_max_entries + 1,
				sizeof(*c->table), GFP_KERNEL);
	if (!c->table)
		return -ENOMEM;

	c->opp_cpus = devm_kcalloc(dev, lut_max_entries, sizeof(*c->opp_cpus),
				  GFP_KERNEL);
	if (!c->opp_cpus)
		return -ENOMEM;

	snprintf(tbl_name, sizeof(tbl_name), MUNCH_EFFCPU ?
		 "qcom,effcpufreq-table-%d" : "qcom,cpufreq-table-%d",
		 domain_index);
	if (of_find_property(dev->of_node, tbl_name, &of_len) && of_len > 0) {
		of_len /= sizeof(*of_table);

		of_table = devm_kcalloc(dev, of_len, sizeof(*of_table),
					GFP_KERNEL);
		if (!of_table) {
			ret = -ENOMEM;
			goto err_cpufreq_table;
		}

		ret = of_property_read_u32_array(dev->of_node, tbl_name,
						 of_table, of_len);
		if (ret)
			goto err_of_table;
	}

	spin_lock_init(&c->skip_data.lock);
	base_freq = c->reg_bases[REG_FREQ_LUT_TABLE];
	base_volt = c->reg_bases[REG_VOLT_LUT_TABLE];

	prev_cc = 0;
	prev_freq = CPUFREQ_ENTRY_INVALID;

	for (i = 0; i < lut_max_entries; i++) {
		data = readl_relaxed(base_freq + i * lut_row_size);
		src = (data & GENMASK(31, 30)) >> 30;
		lval = data & GENMASK(7, 0);
		core_count = CORE_COUNT_VAL(data);

		if (of_device_is_compatible(dev->of_node, "qcom,cpufreq-hw-epss"))
			core_count = FIELD_GET(GENMASK(19, 16), data);

		/*
		 * Take the first LUT row's core_count as the non-boost
		 * baseline and treat any row below it as CPUFREQ_BOOST_FREQ.
		 */
		if (i == 0)
			max_cc = core_count;

		data = readl_relaxed(base_volt + i * lut_row_size);
		volt = (data & GENMASK(11, 0)) * 1000;
		vc = data & GENMASK(21, 16);

		if (src)
			c->table[i].frequency = c->xo_rate * lval / 1000;
		else
			c->table[i].frequency = c->cpu_hw_rate / 1000;

		/* Keep hardware readback in kHz even for rows hidden by DT. */
		cur_freq = c->table[i].frequency;
		c->table[i].driver_data = cur_freq;

		dev_dbg(dev, "index=%d freq=%d, core_count %d\n",
			i, c->table[i].frequency, core_count);

#ifdef CONFIG_BOARD_MUNCH
		/* A DT entry alone cannot create a hardware operating point. */
		if (domain_index == 2 && cur_freq == MUNCH_PRIME_KHZ &&
		    (!i || c->table[i - 1].frequency != cur_freq) &&
		    (MUNCH_EFFCPU || !of_table ||
		     !of_find_freq(of_table, of_len, cur_freq) ||
		     !munch_prime_pair(c, i, core_count, volt))) {
			if (c->skip_data.low_temp_index == i)
				c->skip_data.skip = false;
			dev_warn(dev, "E404_PRIME: reject row=%u dt/pair/cooling\n", i);
			break;
		}
		pr_info("E404_LUT: cluster=%d index=%u kHz=%u uV=%u cores=%u dt=%s vc=%u\n",
			 domain_index, i, cur_freq, volt, core_count,
			 of_find_freq(of_table, of_len, cur_freq) ? "pass" : "filtered",
			 vc >> 16);
#endif
		if (!of_find_freq(of_table, of_len, c->table[i].frequency)) {
			c->table[i].frequency = CPUFREQ_ENTRY_INVALID;
			cur_freq = CPUFREQ_ENTRY_INVALID;
			invalidate_freq = true;
		} else {
			/*
			 * Flag as boost if core count drops below the baseline, BUT
			 * explicitly exclude the row used for the downstream thermal
			 * cooling device (skip_data), which must remain a normal
			 * selectable frequency for the thermal daemon to target.
			*/
			if (core_count < max_cc && core_count != (c->max_cores - 1))
				c->table[i].flags = CPUFREQ_BOOST_FREQ;

			if (core_count != c->max_cores) {
				if (core_count == c->max_cores - 1 && i &&
				    i + 1 < lut_max_entries &&
				    c->table[i - 1].driver_data != cur_freq) {
					c->skip_data.skip = true;
					c->skip_data.high_temp_index = i;
					c->skip_data.freq = cur_freq;
					c->skip_data.cc = core_count;
					c->skip_data.final_index = i + 1;
					c->skip_data.low_temp_index = i + 1;
					c->skip_data.prev_freq =
						c->table[i - 1].driver_data;
					c->skip_data.prev_index = i - 1;
					c->skip_data.prev_cc = prev_cc;
				} else if (core_count != c->max_cores - 1) {
					cur_freq = CPUFREQ_ENTRY_INVALID;
					c->table[i].flags = CPUFREQ_BOOST_FREQ;
				}
			}

			/*
			 * Two of the same frequencies with the same core counts means
			 * end of table.
			 */
			if (i > 0 && c->table[i - 1].frequency ==
					c->table[i].frequency) {
					struct cpufreq_frequency_table *prev =
								&c->table[i - 1];

					/* A repeated end marker is not a thermal alternate. */
					if (c->skip_data.low_temp_index == i &&
					    prev_cc == core_count)
						c->skip_data.skip = false;

					if (prev_freq == CPUFREQ_ENTRY_INVALID)
						prev->flags = CPUFREQ_BOOST_FREQ;
				break;
			}
			invalidate_freq = false;
			/* Retain the previous selectable row for the startup vote. */
			startup_index = max_index;
			max_index = i;
		}

		prev_cc = core_count;
		prev_freq = cur_freq;

		if (invalidate_freq)
			continue;

		for_each_cpu(cpu, &c->related_cpus) {
			unsigned long hz = c->table[i].frequency * HZ_PER_KHZ;
			struct dev_pm_opp *opp;

			cpu_dev = get_cpu_device(cpu);
			if (!cpu_dev)
				continue;

			/* Duplicate OPPs also return success from dev_pm_opp_add(). */
			if (dev_pm_opp_get_opp_count(cpu_dev) > 0) {
				opp = dev_pm_opp_find_freq_exact(cpu_dev, hz, true);
				if (!IS_ERR(opp)) {
					dev_pm_opp_put(opp);
					continue;
				}
			}

			if (!dev_pm_opp_add(cpu_dev, hz, volt))
				cpumask_set_cpu(cpu, &c->opp_cpus[i]);
		}
	}

	if (max_index < 0)
		return -EINVAL;
#ifdef CONFIG_BOARD_MUNCH
	if (domain_index == 2 && !MUNCH_EFFCPU) {
		struct dev_pm_opp *opp;
		unsigned long uv = 0;
		u32 lut_uv;
		bool listed = of_table &&
			of_find_freq(of_table, of_len, MUNCH_PRIME_KHZ);

		cpu_dev = get_cpu_device(7);
		if (cpu_dev) {
			opp = dev_pm_opp_find_freq_exact(cpu_dev, MUNCH_PRIME_HZ,
							 true);
			if (!IS_ERR(opp)) {
				uv = dev_pm_opp_get_voltage(opp);
				dev_pm_opp_put(opp);
			}
		}
		lut_uv = readl_relaxed(base_volt + max_index * lut_row_size);
		lut_uv = (lut_uv & 0xfff) * 1000;
		if (c->table[max_index].frequency == MUNCH_PRIME_KHZ &&
		    (!uv || uv != lut_uv)) {
			dev_warn(dev, "E404_PRIME: missing or mismatched OPP\n");
			if (cpu_dev && cpumask_test_cpu(7, &c->opp_cpus[max_index])) {
				dev_pm_opp_remove(cpu_dev, MUNCH_PRIME_HZ);
				cpumask_clear_cpu(7, &c->opp_cpus[max_index]);
			}
			i = max_index;
			max_index = startup_index;
			startup_index = max_index - 1;
			c->skip_data.skip = false;
		}
		dev_info(dev, "E404_PRIME: profile=overclocked target_Hz=%lu dt=%d top_kHz=%u opp_uV=%lu skip=%d\n",
			 MUNCH_PRIME_HZ, listed, c->table[max_index].frequency,
			 uv, c->skip_data.skip);
	} else if (domain_index == 2) {
		dev_info(dev, "E404_PRIME: profile=effcpu top_kHz=%u\n",
			 c->table[max_index].frequency);
	}
#endif
	if (startup_index < 0)
		startup_index = max_index;

	c->lut_max_entries = i;
	c->table[i].frequency = CPUFREQ_TABLE_END;

	for_each_cpu(cpu, &c->related_cpus) {
		per_cpu(cpufreq_boost_pcpu, cpu).c = c;
		per_cpu(cpufreq_boost_pcpu, cpu).max_index = startup_index;
	}

	if (of_table)
			devm_kfree(dev, of_table);

	if (c->skip_data.skip) {
		pr_info("%s Skip: Index[%u], Frequency[%u], Core Count %u, Final Index %u Actual Index %u Prev_Freq[%u] Prev_Index[%u] Prev_CC[%u]\n",
				__func__, c->skip_data.high_temp_index,
				c->skip_data.freq, c->skip_data.cc,
				c->skip_data.final_index,
				c->skip_data.low_temp_index,
				c->skip_data.prev_freq,
				c->skip_data.prev_index,
				c->skip_data.prev_cc);
	}

	return 0;

err_of_table:
	devm_kfree(dev, of_table);
err_cpufreq_table:
	devm_kfree(dev, c->table);
	return ret;
}

static int qcom_get_related_cpus(int index, struct cpumask *m)
{
	struct device_node *cpu_np;
	struct of_phandle_args args;
	int cpu, ret;

	for_each_possible_cpu(cpu) {
		cpu_np = of_cpu_device_node_get(cpu);
		if (!cpu_np)
			continue;

		ret = of_parse_phandle_with_args(cpu_np, "qcom,freq-domain",
				"#freq-domain-cells", 0, &args);
		of_node_put(cpu_np);
		if (ret < 0)
			continue;

		of_node_put(args.np);
		if (index == args.args[0])
			cpumask_set_cpu(cpu, m);

		of_node_put(args.np);
	}

	return 0;
}

static void qcom_cpufreq_release_domain(void *arg)
{
	struct cpufreq_qcom *c = arg;
	unsigned int i;
	int cpu;

	if (c->irq_dev) {
		devm_free_irq(c->irq_dev, c->dcvsh_irq, c);
		if (c->freq_limit_attr.attr.name)
			device_remove_file(c->irq_dev, &c->freq_limit_attr);
		put_device(c->irq_dev);
	}

	for (i = 0; i < c->lut_max_entries; i++) {
		unsigned long hz = c->table[i].driver_data * HZ_PER_KHZ;

		for_each_cpu(cpu, &c->opp_cpus[i]) {
			struct device *dev = get_cpu_device(cpu);

			if (dev)
				dev_pm_opp_remove(dev, hz);
		}
	}
	for_each_cpu(cpu, &c->related_cpus) {
		qcom_freq_domain_map[cpu] = NULL;
		per_cpu(cpufreq_boost_pcpu, cpu).c = NULL;
	}
}

static int qcom_cpu_resources_init(struct platform_device *pdev,
				   unsigned int cpu, int index,
				   unsigned int max_cores,
				   unsigned long xo_rate,
				   unsigned long cpu_hw_rate)
{
	struct cpufreq_qcom *c;
	struct resource *res;
	struct device *dev = &pdev->dev;
	const u16 *offsets;
	int ret, i, cpu_r;
	void __iomem *base;

	if (qcom_freq_domain_map[cpu])
		return 0;

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;

	offsets = of_device_get_match_data(&pdev->dev);
	if (!offsets)
		return -EINVAL;

	res = platform_get_resource(pdev, IORESOURCE_MEM, index);
	base = devm_ioremap_resource(dev, res);
	if (IS_ERR(base))
		return PTR_ERR(base);

#ifdef CONFIG_BOARD_MUNCH
	c->prime_domain = !MUNCH_EFFCPU && index == 2 && res->start == 0x18593000 &&
		resource_size(res) == 0x1000 &&
		offsets == cpufreq_qcom_epss_std_offsets;
#endif

	for (i = REG_ENABLE; i < REG_ARRAY_SIZE; i++)
		c->reg_bases[i] = base + offsets[i];

	if (!of_property_read_bool(dev->of_node, "qcom,skip-enable-check")) {
		/* HW should be in enabled state to proceed */
		if (!(readl_relaxed(c->reg_bases[REG_ENABLE]) & 0x1)) {
			dev_err(dev, "Domain-%d cpufreq hardware not enabled\n",
				 index);
			return -ENODEV;
		}
	}

	accumulative_counter = !of_property_read_bool(dev->of_node,
					"qcom,no-accumulative-counter");

	ret = qcom_get_related_cpus(index, &c->related_cpus);
	if (ret) {
		dev_err(dev, "Domain-%d failed to get related CPUs\n", index);
		return ret;
	}

	c->max_cores = max_cores;
	if (!c->max_cores)
		return -ENOENT;

	c->xo_rate = xo_rate;
	c->cpu_hw_rate = cpu_hw_rate;

	/* Defer before installing OPPs or publishing per-CPU pointers. */
	if (of_find_property(dev->of_node, "interrupts", NULL)) {
		c->dcvsh_irq = of_irq_get(dev->of_node, index);
		if (c->dcvsh_irq == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		if (c->dcvsh_irq > 0) {
			mutex_init(&c->dcvsh_lock);
			INIT_DELAYED_WORK(&c->freq_poll_work,
					limits_dcvsh_poll);
		}
	}

	ret = qcom_cpufreq_hw_read_lut(pdev, c, index);
	if (ret) {
		dev_err(dev, "Domain-%d failed to read LUT\n", index);
		return ret;
	}

	for_each_cpu(cpu_r, &c->related_cpus)
		qcom_freq_domain_map[cpu_r] = c;

	/* CPU devices outlive the platform resources, even on probe failure. */
	ret = devm_add_action_or_reset(dev, qcom_cpufreq_release_domain, c);
	if (ret)
		return ret;

	return 0;
}

static int qcom_resources_init(struct platform_device *pdev)
{
	struct device_node *cpu_np;
	struct of_phandle_args args;
	struct clk *clk;
	unsigned int cpu;
	unsigned long xo_rate, cpu_hw_rate;
	int ret;

	clk = devm_clk_get(&pdev->dev, "xo");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	xo_rate = clk_get_rate(clk);

	devm_clk_put(&pdev->dev, clk);

	clk = devm_clk_get(&pdev->dev, "alternate");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	cpu_hw_rate = clk_get_rate(clk) / CLK_HW_DIV;

	devm_clk_put(&pdev->dev, clk);

	of_property_read_u32(pdev->dev.of_node, "qcom,lut-row-size",
			      &lut_row_size);

	of_property_read_u32(pdev->dev.of_node, "qcom,lut-max-entries",
			      &lut_max_entries);

	for_each_possible_cpu(cpu) {
		cpu_np = of_cpu_device_node_get(cpu);
		if (!cpu_np) {
			dev_dbg(&pdev->dev, "Failed to get cpu %d device\n",
				cpu);
			continue;
		}

		ret = of_parse_phandle_with_args(cpu_np, "qcom,freq-domain",
				"#freq-domain-cells", 0, &args);
		of_node_put(cpu_np);
		if (ret < 0)
			return ret;
		of_node_put(args.np);

		of_node_put(args.np);
		ret = qcom_cpu_resources_init(pdev, cpu, args.args[0],
					      args.args[1], xo_rate,
					      cpu_hw_rate);
		if (ret)
			return ret;
	}

	return 0;
}

static int cpufreq_hw_set_cur_state(struct thermal_cooling_device *cdev,
					unsigned long state)
{
	struct cpufreq_cooling_cdev *cpu_cdev = cdev->devdata;
	struct cpufreq_policy *policy;
	struct cpufreq_qcom *c;
	unsigned long flags;


	if (cpu_cdev->cpu_id == -1)
		return -ENODEV;

	if (state > CPUFREQ_HW_HIGH_TEMP_LEVEL)
		return -EINVAL;

	if (cpu_cdev->cpu_cooling_state == state)
		return 0;

	policy = cpufreq_cpu_get_raw(cpu_cdev->cpu_id);
	if (!policy)
		return 0;

	c = policy->driver_data;
	cpu_cdev->cpu_cooling_state = state;

	if (state == CPUFREQ_HW_HIGH_TEMP_LEVEL) {
		spin_lock_irqsave(&c->skip_data.lock, flags);
		c->skip_data.final_index = c->skip_data.high_temp_index;
		spin_unlock_irqrestore(&c->skip_data.lock, flags);
	} else {
		spin_lock_irqsave(&c->skip_data.lock, flags);
		c->skip_data.final_index = c->skip_data.low_temp_index;
		spin_unlock_irqrestore(&c->skip_data.lock, flags);
	}

	if (policy->cur != c->skip_data.freq)
		return 0;

	return qcom_cpufreq_hw_target_index(policy,
					c->skip_data.high_temp_index);
}

static int cpufreq_hw_get_cur_state(struct thermal_cooling_device *cdev,
					unsigned long *state)
{
	struct cpufreq_cooling_cdev *cpu_cdev = cdev->devdata;

	*state = (cpu_cdev->cpu_cooling_state) ?
			CPUFREQ_HW_HIGH_TEMP_LEVEL : CPUFREQ_HW_LOW_TEMP_LEVEL;

	return 0;
}

static int cpufreq_hw_get_max_state(struct thermal_cooling_device *cdev,
					unsigned long *state)
{
	*state = CPUFREQ_HW_HIGH_TEMP_LEVEL;
	return 0;
}

static struct thermal_cooling_device_ops cpufreq_hw_cooling_ops = {
	.get_max_state = cpufreq_hw_get_max_state,
	.get_cur_state = cpufreq_hw_get_cur_state,
	.set_cur_state = cpufreq_hw_set_cur_state,
};

static int cpufreq_hw_register_cooling_device(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node, *cpu_np, *phandle;
	struct cpufreq_cooling_cdev *cpu_cdev = NULL;
	struct device *cpu_dev;
	struct cpufreq_policy *policy;
	struct cpufreq_qcom *c;
	char cdev_name[MAX_FN_SIZE] = "";
	int cpu;

	for_each_available_child_of_node(np, cpu_np) {
		cpu_cdev = devm_kzalloc(&pdev->dev, sizeof(*cpu_cdev),
				GFP_KERNEL);
		if (!cpu_cdev) {
			of_node_put(cpu_np);
			return -ENOMEM;
		}
		cpu_cdev->cpu_id = -1;
		cpu_cdev->cpu_cooling_state = false;
		cpu_cdev->cdev = NULL;
		cpu_cdev->np = cpu_np;

		phandle = of_parse_phandle(cpu_np, "qcom,cooling-cpu", 0);
		if (!phandle)
			continue;

		for_each_possible_cpu(cpu) {
			policy = cpufreq_cpu_get_raw(cpu);
			if (!policy)
				continue;
			c = policy->driver_data;
			if (!c->skip_data.skip)
				continue;
			cpu_dev = get_cpu_device(cpu);
			if (cpu_dev && cpu_dev->of_node == phandle) {
				cpu_cdev->cpu_id = cpu;
				snprintf(cdev_name, sizeof(cdev_name),
						"cpufreq-hw-%d", cpu);
				cpu_cdev->cdev =
					thermal_of_cooling_device_register(
						cpu_cdev->np, cdev_name,
						cpu_cdev,
						&cpufreq_hw_cooling_ops);
				if (IS_ERR(cpu_cdev->cdev)) {
					pr_err("Cooling register failed for %s, ret: %d\n",
						cdev_name,
						PTR_ERR(cpu_cdev->cdev));
					c->skip_data.final_index =
						c->skip_data.high_temp_index;
					break;
				}
#ifdef CONFIG_BOARD_MUNCH
				if (cpu == 7 && c->prime_domain)
					WRITE_ONCE(c->prime_notify, true);
#endif
				cpu_cdev->next = platform_get_drvdata(pdev);
				platform_set_drvdata(pdev, cpu_cdev);
				pr_info("CPUFREQ-HW cooling device %d %s\n",
					cpu, cdev_name);
				break;
			}
		}
		of_node_put(phandle);
	}

	return 0;
}

static int qcom_cpufreq_hw_driver_probe(struct platform_device *pdev)
{
	int rc, cpu;

	/* Get the bases of cpufreq for domains */
	rc = qcom_resources_init(pdev);
	if (rc) {
		dev_err(&pdev->dev, "CPUFreq resource init failed\n");
		return rc;
	}

	for_each_possible_cpu(cpu)
		spin_lock_init(&qcom_cpufreq_counter[cpu].lock);

	rc = cpufreq_register_driver(&cpufreq_qcom_hw_driver);
	if (rc) {
		dev_err(&pdev->dev, "CPUFreq HW driver failed to register\n");
		return rc;
	}

	rc = cpuhp_setup_state_nocalls(CPUHP_AP_ONLINE, "qcom-cpufreq:online",
				       cpuhp_qcom_online, NULL);
	hp_registered = !rc;
	if (rc)
		dev_err(&pdev->dev, "CPUHP callback setup failed, rc=%d\n", rc);

	dev_dbg(&pdev->dev, "QCOM CPUFreq HW driver initialized\n");
	of_platform_populate(pdev->dev.of_node, NULL, NULL, &pdev->dev);

	cpufreq_hw_register_cooling_device(pdev);
	fie_cpufreq_ready(true);

	return 0;
}

static const struct of_device_id qcom_cpufreq_hw_match[] = {
	{ .compatible = "qcom,cpufreq-hw", .data = &cpufreq_qcom_std_offsets },
	{ .compatible = "qcom,cpufreq-hw-epss",
				   .data = &cpufreq_qcom_epss_std_offsets },
	{}
};

static int qcom_cpufreq_hw_driver_remove(struct platform_device *pdev)
{
	struct cpufreq_cooling_cdev *cooling = platform_get_drvdata(pdev);

	/* The thermal index callbacks need a live CPUFreq policy. */
	while (cooling) {
#ifdef CONFIG_BOARD_MUNCH
		if (cooling->cpu_id == 7) {
			struct cpufreq_qcom *c = qcom_freq_domain_map[7];
			unsigned long flags;

			if (c) {
				spin_lock_irqsave(&c->skip_data.lock, flags);
				WRITE_ONCE(c->prime_notify, false);
				spin_unlock_irqrestore(&c->skip_data.lock, flags);
			}
		}
#endif
		thermal_cooling_device_unregister(cooling->cdev);
		cooling = cooling->next;
	}
	platform_set_drvdata(pdev, NULL);

	if (hp_registered)
		cpuhp_remove_state_nocalls(CPUHP_AP_ONLINE);

	fie_cpufreq_ready(false);

	/* Let ->offline() stop polling before releasing domain resources. */
	return cpufreq_unregister_driver(&cpufreq_qcom_hw_driver);
}

static struct platform_driver qcom_cpufreq_hw_driver = {
	.probe = qcom_cpufreq_hw_driver_probe,
	.remove = qcom_cpufreq_hw_driver_remove,
	.driver = {
		.name = "qcom-cpufreq-hw",
		.of_match_table = qcom_cpufreq_hw_match,
	},
};

static int __init qcom_cpufreq_hw_init(void)
{
	return platform_driver_register(&qcom_cpufreq_hw_driver);
}
subsys_initcall(qcom_cpufreq_hw_init);

MODULE_DESCRIPTION("QCOM firmware-based CPU Frequency driver");
