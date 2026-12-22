#include <linux/types.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/io.h>
#include <linux/debugfs.h>
#include <linux/uaccess.h>
#include <linux/kobject.h>
#include <linux/workqueue.h>
#include <linux/thermal.h>
#include <linux/kernel_stat.h>
#include <linux/tick.h>
#include <linux/math64.h>
#include <linux/power_supply.h>
#include <soc/samsung/cal-if.h>

#include "fvmap.h"
#include "cmucal.h"
#include "vclk.h"
#include "ra.h"
#include "exynos9820-oc.h"

#define FVMAP_SIZE		(SZ_8K)
#define STEP_UV			(6250)

void __iomem *fvmap_base;
void __iomem *sram_fvmap_base;

static int init_margin_table[MAX_MARGIN_ID];
static int percent_margin_table[MAX_MARGIN_ID];

static int volt_offset_percent;

static int __init get_mif_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_MIF] = volt;

	return 0;
}
early_param("mif", get_mif_volt);

static int __init get_int_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_INT] = volt;

	return 0;
}
early_param("int", get_int_volt);

static int __init get_big_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_BIG] = volt;

	return 0;
}
early_param("big", get_big_volt);

static int __init get_mid_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_MID] = volt;

	return 0;
}
early_param("mid", get_mid_volt);

static int __init get_lit_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_LIT] = volt;

	return 0;
}
early_param("lit", get_lit_volt);

static int __init get_g3d_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_G3D] = volt;

	return 0;
}
early_param("g3d", get_g3d_volt);

static int __init get_intcam_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_INTCAM] = volt;

	return 0;
}
early_param("intcam", get_intcam_volt);

static int __init get_cam_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_CAM] = volt;

	return 0;
}
early_param("cam", get_cam_volt);

static int __init get_disp_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_DISP] = volt;

	return 0;
}
early_param("disp", get_disp_volt);

static int __init get_g3dm_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_G3DM] = volt;

	return 0;
}
early_param("g3dm", get_g3dm_volt);

static int __init get_cp_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_CP] = volt;

	return 0;
}
early_param("cp", get_cp_volt);

static int __init get_fsys0_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_FSYS0] = volt;

	return 0;
}
early_param("fsys0", get_fsys0_volt);

static int __init get_aud_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_AUD] = volt;

	return 0;
}
early_param("aud", get_aud_volt);

static int __init get_iva_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_IVA] = volt;

	return 0;
}
early_param("iva", get_iva_volt);

static int __init get_score_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_SCORE] = volt;

	return 0;
}
early_param("score", get_score_volt);

static int __init get_npu_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_NPU] = volt;

	return 0;
}
early_param("npu", get_npu_volt);

static int __init get_mfc_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_MFC] = volt;

	return 0;
}
early_param("mfc", get_mfc_volt);

static int __init get_percent_margin_volt(char *str)
{
	int percent;

	get_option(&str, &percent);
	volt_offset_percent = percent;

	return 0;
}
early_param("volt_offset_percent", get_percent_margin_volt);

int fvmap_set_raw_voltage_table(unsigned int id, int uV)
{
	struct fvmap_header *fvmap_header;
	struct rate_volt_header *fv_table;
	int num_of_lv;
	int idx, i;

	idx = GET_IDX(id);

	fvmap_header = sram_fvmap_base;
	fv_table = sram_fvmap_base + fvmap_header[idx].o_ratevolt;
	num_of_lv = fvmap_header[idx].num_of_lv;

	for (i = 0; i < num_of_lv; i++)
		fv_table->table[i].volt += uV;

	return 0;
}

int fvmap_get_voltage_table(unsigned int id, unsigned int *table)
{
	struct fvmap_header *fvmap_header = fvmap_base;
	struct rate_volt_header *fv_table;
	int idx, i;
	int num_of_lv;

	if (!IS_ACPM_VCLK(id))
		return 0;

	idx = GET_IDX(id);

	fvmap_header = fvmap_base;
	fv_table = fvmap_base + fvmap_header[idx].o_ratevolt;
	num_of_lv = fvmap_header[idx].num_of_lv;

	for (i = 0; i < num_of_lv; i++)
		table[i] = fv_table->table[i].volt;

	return num_of_lv;

}

int fvmap_get_raw_voltage_table(unsigned int id)
{
	struct fvmap_header *fvmap_header;
	struct rate_volt_header *fv_table;
	int idx, i;
	int num_of_lv;
	unsigned int table[20];

	idx = GET_IDX(id);

	fvmap_header = sram_fvmap_base;
	fv_table = sram_fvmap_base + fvmap_header[idx].o_ratevolt;
	num_of_lv = fvmap_header[idx].num_of_lv;

	for (i = 0; i < num_of_lv; i++)
		table[i] = fv_table->table[i].volt;

	for (i = 0; i < num_of_lv; i++)
		printk("dvfs id : %d  %d Khz : %d uv\n", ACPM_VCLK_TYPE | id, fv_table->table[i].rate, table[i]);

	return 0;
}

static void check_percent_margin(struct rate_volt_header *head, unsigned int num_of_lv)
{
	int org_volt;
	int percent_volt;
	int i;

	if (!volt_offset_percent)
		return;

	for (i = 0; i < num_of_lv; i++) {
		org_volt = head->table[i].volt;
		percent_volt = org_volt * volt_offset_percent / 100;
		head->table[i].volt = org_volt + rounddown(percent_volt, STEP_UV);
	}
}

static int get_vclk_id_from_margin_id(int margin_id)
{
	int size = cmucal_get_list_size(ACPM_VCLK_TYPE);
	int i;
	struct vclk *vclk;

	for (i = 0; i < size; i++) {
		vclk = cmucal_get_node(ACPM_VCLK_TYPE | i);

		if (vclk->margin_id == margin_id)
			return i;
	}

	return -EINVAL;
}

#define attr_percent(margin_id, type)								\
static ssize_t show_##type##_percent								\
(struct kobject *kobj, struct kobj_attribute *attr, char *buf)					\
{												\
	return snprintf(buf, PAGE_SIZE, "%d\n", percent_margin_table[margin_id]);		\
}												\
												\
static ssize_t store_##type##_percent								\
(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count)		\
{												\
	int input, vclk_id;									\
												\
	if (!sscanf(buf, "%d", &input))								\
		return -EINVAL;									\
												\
	if (input < -100 || input > 100)							\
		return -EINVAL;									\
												\
	vclk_id = get_vclk_id_from_margin_id(margin_id);					\
	if (vclk_id == -EINVAL)									\
		return vclk_id;									\
	percent_margin_table[margin_id] = input;						\
	cal_dfs_set_volt_margin(vclk_id | ACPM_VCLK_TYPE, input);				\
												\
	return count;										\
}												\
												\
static struct kobj_attribute type##_percent =							\
__ATTR(type##_percent, 0600,									\
	show_##type##_percent, store_##type##_percent)

attr_percent(MARGIN_MIF, mif_margin);
attr_percent(MARGIN_INT, int_margin);
attr_percent(MARGIN_BIG, big_margin);
attr_percent(MARGIN_MID, mid_margin);
attr_percent(MARGIN_LIT, lit_margin);
attr_percent(MARGIN_G3D, g3d_margin);
attr_percent(MARGIN_INTCAM, intcam_margin);
attr_percent(MARGIN_CAM, cam_margin);
attr_percent(MARGIN_DISP, disp_margin);
attr_percent(MARGIN_CP, cp_margin);
attr_percent(MARGIN_FSYS0, fsys0_margin);
attr_percent(MARGIN_AUD, aud_margin);
attr_percent(MARGIN_IVA, iva_margin);
attr_percent(MARGIN_SCORE, score_margin);
attr_percent(MARGIN_NPU, npu_margin);
attr_percent(MARGIN_MFC, mfc_margin);

static struct attribute *percent_margin_attrs[] = {
	&mif_margin_percent.attr,
	&int_margin_percent.attr,
	&big_margin_percent.attr,
	&mid_margin_percent.attr,
	&lit_margin_percent.attr,
	&g3d_margin_percent.attr,
	&intcam_margin_percent.attr,
	&cam_margin_percent.attr,
	&disp_margin_percent.attr,
	&cp_margin_percent.attr,
	&fsys0_margin_percent.attr,
	&aud_margin_percent.attr,
	&iva_margin_percent.attr,
	&score_margin_percent.attr,
	&npu_margin_percent.attr,
	&mfc_margin_percent.attr,
	NULL,
};

static const struct attribute_group percent_margin_group = {
	.attrs = percent_margin_attrs,
};

static void exynos9820_uv_set(int margin_id, int percent)
{
	int id;

	if (margin_id < 0 || margin_id >= MAX_MARGIN_ID)
		return;
	if (percent_margin_table[margin_id] == percent)
		return;
	id = get_vclk_id_from_margin_id(margin_id);
	if (id < 0)
		return;
	percent_margin_table[margin_id] = percent;
	cal_dfs_set_volt_margin(id | ACPM_VCLK_TYPE, percent);
}

static unsigned int margin_of_cal(unsigned int cal_id)
{
	struct vclk *vclk = cmucal_get_node(cal_id);

	return vclk ? vclk->margin_id : MAX_MARGIN_ID;
}

void exynos9820_uv_prepare_cpu(unsigned int cal_id, unsigned int old_khz,
		unsigned int new_khz)
{
	unsigned int margin_id = margin_of_cal(cal_id);
	int old_percent, new_percent;

	if (!exynos9820_cpu_margin_for_freq(margin_id, old_khz, &old_percent))
		return;
	if (!exynos9820_cpu_margin_for_freq(margin_id, new_khz, &new_percent))
		return;
	if (new_percent > old_percent)
		exynos9820_uv_set(margin_id, new_percent);
}

void exynos9820_uv_finish_cpu(unsigned int cal_id, unsigned int khz)
{
	unsigned int margin_id = margin_of_cal(cal_id);
	int percent;

	if (exynos9820_cpu_margin_for_freq(margin_id, khz, &percent))
		exynos9820_uv_set(margin_id, percent);
}

void exynos9820_uv_prepare_gpu(unsigned int old_khz, unsigned int new_khz)
{
	int old_percent, new_percent;

	if (!exynos9820_gpu_margin_for_freq(old_khz, &old_percent))
		return;
	if (!exynos9820_gpu_margin_for_freq(new_khz, &new_percent))
		return;
	if (new_percent > old_percent)
		exynos9820_uv_set(MARGIN_G3D, new_percent);
}

void exynos9820_uv_finish_gpu(unsigned int khz)
{
	int percent;

	if (exynos9820_gpu_margin_for_freq(khz, &percent))
		exynos9820_uv_set(MARGIN_G3D, percent);
}

/* Same percent on little, mid, big and G3D. -3 only while busy and cool:
 * load >= 65 (held down to 35), the hottest of BIG, MID and G3D below 65C,
 * and the power_supply battery below 37C. Otherwise 0.
 * A missing sensor forces 0. Load matches /proc/stat: idle and iowait of a
 * NO_HZ core include the time not flushed into kcpustat yet.
 */
static int smart_uv;
static bool smart_uv_sensors_warned;
static bool smart_uv_boost;
static bool smart_uv_have_load;
static u64 smart_uv_total_prev;
static u64 smart_uv_idle_prev;
static struct delayed_work smart_uv_work;

static int smart_uv_zone_mc(const char *name, int *temp)
{
	struct thermal_zone_device *tz;

	tz = thermal_zone_get_zone_by_name(name);
	if (IS_ERR(tz))
		return -ENODEV;
	return thermal_zone_get_temp(tz, temp);
}

static u64 smart_uv_idle_ns(int cpu)
{
	u64 us;

	if (cpu_online(cpu))
		us = get_cpu_idle_time_us(cpu, NULL);
	else
		us = -1ULL;
	if (us == -1ULL)
		return kcpustat_cpu(cpu).cpustat[CPUTIME_IDLE];
	return us * NSEC_PER_USEC;
}

static u64 smart_uv_iowait_ns(int cpu)
{
	u64 us;

	if (cpu_online(cpu))
		us = get_cpu_iowait_time_us(cpu, NULL);
	else
		us = -1ULL;
	if (us == -1ULL)
		return kcpustat_cpu(cpu).cpustat[CPUTIME_IOWAIT];
	return us * NSEC_PER_USEC;
}

static int smart_uv_load_percent(void)
{
	u64 user = 0, nice = 0, system = 0, idle = 0, iowait = 0;
	u64 irq = 0, softirq = 0, steal = 0, total, idle_all, delta, idle_delta;
	int cpu, load;
	struct kernel_cpustat *kcs;

	for_each_possible_cpu(cpu) {
		kcs = &kcpustat_cpu(cpu);
		user += kcs->cpustat[CPUTIME_USER];
		nice += kcs->cpustat[CPUTIME_NICE];
		system += kcs->cpustat[CPUTIME_SYSTEM];
		idle += smart_uv_idle_ns(cpu);
		iowait += smart_uv_iowait_ns(cpu);
		irq += kcs->cpustat[CPUTIME_IRQ];
		softirq += kcs->cpustat[CPUTIME_SOFTIRQ];
		steal += kcs->cpustat[CPUTIME_STEAL];
	}
	total = user + nice + system + idle + iowait + irq + softirq + steal;
	idle_all = idle + iowait;
	if (!smart_uv_have_load || total <= smart_uv_total_prev) {
		smart_uv_total_prev = total;
		smart_uv_idle_prev = idle_all;
		smart_uv_have_load = true;
		return 0;
	}
	delta = total - smart_uv_total_prev;
	idle_delta = idle_all > smart_uv_idle_prev ? idle_all - smart_uv_idle_prev : delta;
	if (idle_delta > delta)
		idle_delta = delta;
	smart_uv_total_prev = total;
	smart_uv_idle_prev = idle_all;
	load = div64_u64((delta - idle_delta) * 100, delta);
	return load > 100 ? 100 : load;
}

static int smart_uv_hottest(int *temp)
{
	static const char * const names[] = { "BIG", "MID", "G3D" };
	int i, cur, hottest = 0;

	for (i = 0; i < 3; i++) {
		if (smart_uv_zone_mc(names[i], &cur))
			return -ENODEV;
		if (!i || cur > hottest)
			hottest = cur;
	}
	*temp = hottest;
	return 0;
}

/* power_supply temperature is in tenths of a degree. */
static int smart_uv_battery(int *temp_mc, int *capacity, bool *charging)
{
	struct power_supply *psy;
	union power_supply_propval val;

	*capacity = 100;
	*charging = false;
	psy = power_supply_get_by_name("battery");
	if (!psy)
		return -ENODEV;
	if (power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP, &val)) {
		power_supply_put(psy);
		return -EIO;
	}
	*temp_mc = val.intval * 100;
	if (!power_supply_get_property(psy, POWER_SUPPLY_PROP_CAPACITY, &val))
		*capacity = val.intval;
	if (!power_supply_get_property(psy, POWER_SUPPLY_PROP_STATUS, &val))
		*charging = val.intval == POWER_SUPPLY_STATUS_CHARGING;
	power_supply_put(psy);
	return 0;
}

static void smart_uv_apply(int percent)
{
	exynos9820_uv_set(MARGIN_LIT, percent);
	exynos9820_uv_set(MARGIN_MID, percent);
	exynos9820_uv_set(MARGIN_BIG, percent);
	exynos9820_uv_set(MARGIN_G3D, percent);
}

static void smart_uv_fn(struct work_struct *work)
{
	int hot = 0, bat = 0, load, capacity, ceiling, next;
	bool charging, cool, hold, boost;

	(void)work;
	load = smart_uv_load_percent();
	if (smart_uv_hottest(&hot) || smart_uv_battery(&bat, &capacity, &charging)) {
		next = 0;
		smart_uv_boost = false;
		if (!smart_uv_sensors_warned) {
			pr_info("smart-uv: thermal or battery unreadable, margin 0\n");
			smart_uv_sensors_warned = true;
		}
	} else {
		ceiling = charging ? 37000 : 39000;
		cool = hot < 70000 && bat < ceiling;
		hold = smart_uv_boost && hot < 72000 && bat < ceiling + 1000 &&
			load >= 35;
		boost = (cool && load >= 65) || hold;
		if (capacity <= 15 && !charging)
			boost = false;
		smart_uv_boost = boost;
		next = (boost && hot < 65000 && bat < 37000) ? -3 : 0;
	}

	if (next != smart_uv) {
		smart_uv = next;
		smart_uv_apply(next);
		pr_info("smart-uv: %d%% load=%d hot=%d bat=%d\n",
			next, load, hot, bat);
	}
	schedule_delayed_work(&smart_uv_work, 5 * HZ);
}

static void fvmap_copy_from_sram(void __iomem *map_base, void __iomem *sram_base)
{
	volatile struct fvmap_header *fvmap_header, *header;
	struct rate_volt_header *old, *new;
	struct dvfs_table *old_param, *new_param;
	struct clocks *clks;
	struct pll_header *plls;
	struct vclk *vclk;
	unsigned int member_addr;
	unsigned int blk_idx, param_idx;
	int size, margin;
	int i, j, k;

	fvmap_header = map_base;
	header = sram_base;

	size = cmucal_get_list_size(ACPM_VCLK_TYPE);

	for (i = 0; i < size; i++) {
		/* load fvmap info */
		fvmap_header[i].dvfs_type = header[i].dvfs_type;
		fvmap_header[i].num_of_lv = header[i].num_of_lv;
		fvmap_header[i].num_of_members = header[i].num_of_members;
		fvmap_header[i].num_of_pll = header[i].num_of_pll;
		fvmap_header[i].num_of_mux = header[i].num_of_mux;
		fvmap_header[i].num_of_div = header[i].num_of_div;
		fvmap_header[i].gearratio = header[i].gearratio;
		fvmap_header[i].init_lv = header[i].init_lv;
		fvmap_header[i].num_of_gate = header[i].num_of_gate;
		fvmap_header[i].reserved[0] = header[i].reserved[0];
		fvmap_header[i].reserved[1] = header[i].reserved[1];
		fvmap_header[i].block_addr[0] = header[i].block_addr[0];
		fvmap_header[i].block_addr[1] = header[i].block_addr[1];
		fvmap_header[i].block_addr[2] = header[i].block_addr[2];
		fvmap_header[i].o_members = header[i].o_members;
		fvmap_header[i].o_ratevolt = header[i].o_ratevolt;
		fvmap_header[i].o_tables = header[i].o_tables;

		vclk = cmucal_get_node(ACPM_VCLK_TYPE | i);
		if (vclk == NULL)
			continue;
		pr_info("dvfs_type : %s - id : %x\n",
			vclk->name, fvmap_header[i].dvfs_type);
		pr_info("  num_of_lv      : %d\n", fvmap_header[i].num_of_lv);
		pr_info("  num_of_members : %d\n", fvmap_header[i].num_of_members);

		old = sram_base + fvmap_header[i].o_ratevolt;
		new = map_base + fvmap_header[i].o_ratevolt;

		check_percent_margin(old, fvmap_header[i].num_of_lv);

		margin = init_margin_table[vclk->margin_id];
		if (margin && vclk->margin_id == MARGIN_BIG && exynos9820_oc_defer_big())
			margin = 0;
		if (margin && vclk->margin_id == MARGIN_G3D && exynos9820_oc_defer_g3d())
			margin = 0;
		if (margin)
			cal_dfs_set_volt_margin(i | ACPM_VCLK_TYPE, margin);

		for (j = 0; j < fvmap_header[i].num_of_members; j++) {
			clks = sram_base + fvmap_header[i].o_members;

			if (j < fvmap_header[i].num_of_pll) {
				plls = sram_base + clks->addr[j];
				member_addr = plls->addr - 0x90000000;
			} else {

				member_addr = (clks->addr[j] & ~0x3) & 0xffff;
				blk_idx = clks->addr[j] & 0x3;

				if (blk_idx < BLOCK_ADDR_SIZE)
					member_addr |= ((fvmap_header[i].block_addr[blk_idx]) << 16) - 0x90000000;
				else
					pr_err("[%s] blk_idx %u is out of range for block_addr\n", __func__, blk_idx);
			}


			vclk->list[j] = cmucal_get_id_by_addr(member_addr);

			if (vclk->list[j] == INVALID_CLK_ID)
				pr_info("  Invalid addr :0x%x\n", member_addr);
			else
				pr_info("  DVFS CMU addr:0x%x\n", member_addr);
		}

		for (j = 0; j < fvmap_header[i].num_of_lv; j++) {
			new->table[j].rate = old->table[j].rate;
			new->table[j].volt = old->table[j].volt;
			pr_info("  lv : [%7d], volt = %d uV (%d %%) \n",
				new->table[j].rate, new->table[j].volt,
				volt_offset_percent);
		}

		old_param = sram_base + fvmap_header[i].o_tables;
		new_param = map_base + fvmap_header[i].o_tables;
		for (j = 0; j < fvmap_header[i].num_of_lv; j++) {
			for (k = 0; k < fvmap_header[i].num_of_members; k++) {
				param_idx = fvmap_header[i].num_of_members * j + k;
				new_param->val[param_idx] = old_param->val[param_idx];
				if (vclk->lut[j].params[k] != new_param->val[param_idx]) {
					vclk->lut[j].params[k] = new_param->val[param_idx];
					pr_info("Mis-match %s[%d][%d] : %d %d\n",
						vclk->name, j, k,
						vclk->lut[j].params[k],
						new_param->val[param_idx]);
				}
			}
		}
	}
}

int fvmap_init(void __iomem *sram_base)
{
	void __iomem *map_base;
	struct kobject *kobj;

	map_base = kzalloc(FVMAP_SIZE, GFP_KERNEL);

	fvmap_base = map_base;
	sram_fvmap_base = sram_base;
	pr_info("%s:fvmap initialize %p\n", __func__, sram_base);
	fvmap_copy_from_sram(map_base, sram_base);
	exynos9820_oc_init(map_base, sram_base);
	if (exynos9820_oc_defer_big() &&
	    (!exynos9820_oc_big_enabled() || exynos9820_oc_big_keep_uv())) {
		int id = get_vclk_id_from_margin_id(MARGIN_BIG);

		if (id >= 0 && init_margin_table[MARGIN_BIG])
			cal_dfs_set_volt_margin(id | ACPM_VCLK_TYPE,
						init_margin_table[MARGIN_BIG]);
	} else if (exynos9820_oc_big_enabled()) {
		percent_margin_table[MARGIN_BIG] = 0;
	}
	if (exynos9820_oc_defer_g3d() && init_margin_table[MARGIN_G3D]) {
		int id = get_vclk_id_from_margin_id(MARGIN_G3D);

		if (id >= 0)
			cal_dfs_set_volt_margin(id | ACPM_VCLK_TYPE,
						init_margin_table[MARGIN_G3D]);
	}

	/* percent margin for each doamin at runtime */
	kobj = kobject_create_and_add("percent_margin", power_kobj);
	if (!kobj)
		pr_err("Fail to create percent_margin kboject\n");

	if (sysfs_create_group(kobj, &percent_margin_group))
		pr_err("Fail to create percent_margin group\n");

	INIT_DELAYED_WORK(&smart_uv_work, smart_uv_fn);
	schedule_delayed_work(&smart_uv_work, 10 * HZ);

	return 0;
}
