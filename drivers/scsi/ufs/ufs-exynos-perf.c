/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Queue-depth UFS boost for Exynos 9820/9825.
 *
 * The policy (queue thresholds, dwell times, sequential run detection)
 * comes from the Exynos UFS perf framework. Two of its actuators do not
 * belong on this SoC and are not here:
 *
 * WriteBooster is a UFS 2.2 / 3.1 feature. S10 is UFS 2.1 and Note 10+
 * is UFS 3.0, and this 4.14 host has no WriteBooster query path.
 *
 * Gear scaling drops the link to PWM-G1. The phone already trains at
 * max HS gear, and the 2100 PMC register sequence is not this host's.
 *
 * CPU floors are not applied either. The 2100 DTS never sets
 * cpufreq-qos-levels, so that code pins table index 0. On an ascending
 * table that is the minimum frequency, which a min-QoS does not raise.
 *
 * What remains is the part that DTS actually programs there: a bus
 * floor while the queue is deep. INT is already held at the board
 * ufs-pm-qos-int value for the whole time the UFS clock is on, so a
 * second INT request would not move it. MIF is not. 2093000 kHz is the
 * top step in both exynos9820.dts and exynos9825.dts (devfreq_mif
 * target_load and the CPU-to-MIF constraint table).
 */

#include <linux/bitops.h>
#include <linux/ktime.h>
#include <linux/pm_qos.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <scsi/scsi.h>
#include <scsi/scsi_cmnd.h>

#include "ufshcd.h"
#include "ufs-exynos.h"

/* Top MIF operating point, kHz. See devfreq_mif in the 9820/9825 dts. */
#define EXYNOS982X_UFS_MIF_KHZ		2093000

#define UFS_PERF_QD_HIGH		6
#define UFS_PERF_QD_LOW			2
#define UFS_PERF_HAT_DWELL_MS		0
#define UFS_PERF_HAT_RELEASE_MS		30
#define UFS_PERF_COUNT_WINDOW_MS	1
#define UFS_PERF_COUNT_HIGH		16
#define UFS_PERF_FREQ_DWELL_MS		3
#define UFS_PERF_FREQ_RELEASE_MS	12
#define UFS_PERF_RESET_MS		100
#define UFS_PERF_SEQ_FORCE		32

enum ufs_perf_traffic {
	UFS_TRAFFIC_NONE = 0,
	UFS_TRAFFIC_HIGH,
	UFS_TRAFFIC_LOW,
};

enum ufs_perf_hat {
	HAT_RARE = 0,
	HAT_PRE_DWELL,
	HAT_REACH,
	HAT_DWELL,
	HAT_PRE_RARE,
	HAT_DROP,
};

enum ufs_perf_freqst {
	FREQ_RARE = 0,
	FREQ_PRE_DWELL,
	FREQ_REACH,
	FREQ_DWELL,
	FREQ_PRE_RARE,
	FREQ_DROP,
};

struct exynos_ufs_perf {
	struct exynos_ufs *ufs;
	struct pm_qos_request mif_qos;
	struct timer_list timer;
	struct work_struct work;
	spinlock_t lock;
	bool boost;
	bool armed;
	u32 seq_continue;
	u32 last_lba;
	u32 last_blocks;
	s64 start_count_time;
	u32 count;
	s64 last_hat_time;
	s64 last_freq_time;
	enum ufs_perf_hat hat;
	enum ufs_perf_freqst freq;
};

static void ufs_perf_apply(struct exynos_ufs_perf *perf, bool on)
{
	if (perf->boost == on)
		return;
	perf->boost = on;
	schedule_work(&perf->work);
}

static void ufs_perf_transit_hat(struct exynos_ufs_perf *perf,
				 enum ufs_perf_traffic traffic, s64 now)
{
	s64 diff;
	bool moved = false;

	if (perf->hat == HAT_REACH) {
		perf->hat = HAT_DWELL;
		moved = true;
	} else if (perf->hat == HAT_DROP) {
		perf->hat = HAT_RARE;
		moved = true;
	}

	if (traffic == UFS_TRAFFIC_HIGH) {
		if (perf->hat == HAT_RARE) {
			perf->hat = HAT_PRE_DWELL;
			moved = true;
		} else if (perf->hat == HAT_PRE_DWELL) {
			diff = ktime_to_ms(ktime_sub(now, perf->last_hat_time));
			if (diff >= UFS_PERF_HAT_DWELL_MS ||
			    perf->seq_continue > UFS_PERF_SEQ_FORCE) {
				perf->hat = HAT_REACH;
				moved = true;
			}
		} else if (perf->hat == HAT_PRE_RARE) {
			perf->hat = HAT_DWELL;
			moved = true;
		}
	} else if (traffic == UFS_TRAFFIC_LOW) {
		if (perf->hat == HAT_PRE_DWELL) {
			perf->hat = HAT_RARE;
			moved = true;
		} else if (perf->hat == HAT_DWELL) {
			perf->hat = HAT_PRE_RARE;
			moved = true;
		} else if (perf->hat == HAT_PRE_RARE) {
			diff = ktime_to_ms(ktime_sub(now, perf->last_hat_time));
			if (diff >= UFS_PERF_HAT_RELEASE_MS) {
				perf->hat = HAT_DROP;
				moved = true;
			}
		}
	}

	if (moved)
		perf->last_hat_time = now;
}

static void ufs_perf_transit_freq(struct exynos_ufs_perf *perf,
				  enum ufs_perf_traffic traffic, s64 now)
{
	s64 diff;
	bool moved = false;

	if (perf->freq == FREQ_REACH) {
		perf->freq = FREQ_DWELL;
		moved = true;
	} else if (perf->freq == FREQ_DROP) {
		perf->freq = FREQ_RARE;
		moved = true;
	}

	if (traffic == UFS_TRAFFIC_HIGH) {
		if (perf->freq == FREQ_RARE) {
			perf->freq = FREQ_PRE_DWELL;
			moved = true;
		} else if (perf->freq == FREQ_PRE_DWELL) {
			diff = ktime_to_ms(ktime_sub(now, perf->last_freq_time));
			if (diff >= UFS_PERF_FREQ_DWELL_MS) {
				perf->freq = FREQ_REACH;
				moved = true;
			}
		} else if (perf->freq == FREQ_PRE_RARE) {
			perf->freq = FREQ_DWELL;
			moved = true;
		}
	} else if (traffic == UFS_TRAFFIC_LOW) {
		if (perf->freq == FREQ_PRE_DWELL) {
			perf->freq = FREQ_RARE;
			moved = true;
		} else if (perf->freq == FREQ_DWELL) {
			perf->freq = FREQ_PRE_RARE;
			moved = true;
		} else if (perf->freq == FREQ_PRE_RARE) {
			diff = ktime_to_ms(ktime_sub(now, perf->last_freq_time));
			if (diff >= UFS_PERF_FREQ_RELEASE_MS) {
				perf->freq = FREQ_DROP;
				moved = true;
			}
		}
	}

	if (moved)
		perf->last_freq_time = now;
}

static void ufs_perf_decide(struct exynos_ufs_perf *perf)
{
	bool up, down;

	up = perf->hat == HAT_REACH || perf->freq == FREQ_REACH;
	down = (perf->hat == HAT_DROP || perf->hat == HAT_RARE) &&
	       (perf->freq == FREQ_DROP || perf->freq == FREQ_RARE) &&
	       (perf->hat == HAT_DROP || perf->freq == FREQ_DROP);
	if (up)
		ufs_perf_apply(perf, true);
	else if (down)
		ufs_perf_apply(perf, false);
}

static void ufs_perf_note_seq(struct exynos_ufs_perf *perf,
			      struct scsi_cmnd *cmd)
{
	u8 opcode = cmd->cmnd[0];
	u32 lba, blocks;

	if (opcode != READ_10 && opcode != WRITE_10) {
		perf->seq_continue = 0;
		return;
	}

	lba = (cmd->cmnd[2] << 24) | (cmd->cmnd[3] << 16) |
	      (cmd->cmnd[4] << 8) | cmd->cmnd[5];
	blocks = scsi_bufflen(cmd) >> 9;
	if (blocks && lba == perf->last_lba + perf->last_blocks)
		perf->seq_continue++;
	else
		perf->seq_continue = 0;
	perf->last_lba = lba;
	perf->last_blocks = blocks;
}

/* Caller holds perf->lock. */
static void ufs_perf_sample(struct exynos_ufs_perf *perf, u32 qd, s64 now)
{
	enum ufs_perf_traffic hat_traffic = UFS_TRAFFIC_NONE;
	enum ufs_perf_traffic freq_traffic;
	s64 diff;

	if (qd >= UFS_PERF_QD_HIGH)
		hat_traffic = UFS_TRAFFIC_HIGH;
	else if (qd <= UFS_PERF_QD_LOW)
		hat_traffic = UFS_TRAFFIC_LOW;
	ufs_perf_transit_hat(perf, hat_traffic, now);

	if (perf->start_count_time < 0) {
		perf->start_count_time = now;
		freq_traffic = UFS_TRAFFIC_NONE;
	} else {
		diff = ktime_to_ms(ktime_sub(now, perf->start_count_time));
		perf->count++;
		if (diff >= UFS_PERF_COUNT_WINDOW_MS) {
			freq_traffic = perf->count >= UFS_PERF_COUNT_HIGH ?
				UFS_TRAFFIC_HIGH : UFS_TRAFFIC_LOW;
			perf->start_count_time = -1;
			perf->count = 0;
		} else {
			freq_traffic = UFS_TRAFFIC_NONE;
		}
	}
	ufs_perf_transit_freq(perf, freq_traffic, now);
	ufs_perf_decide(perf);
}

static void ufs_perf_work(struct work_struct *work)
{
	struct exynos_ufs_perf *perf =
		container_of(work, struct exynos_ufs_perf, work);
	bool on, again;

	do {
		spin_lock_irq(&perf->lock);
		on = perf->boost;
		spin_unlock_irq(&perf->lock);
		pm_qos_update_request(&perf->mif_qos,
				      on ? EXYNOS982X_UFS_MIF_KHZ : 0);
		spin_lock_irq(&perf->lock);
		again = perf->boost != on;
		spin_unlock_irq(&perf->lock);
	} while (again);
}

static void ufs_perf_timer(struct timer_list *t)
{
	struct exynos_ufs_perf *perf = from_timer(perf, t, timer);
	unsigned long flags;
	u32 qd = 0;
	bool keep;

	if (perf->ufs->hba)
		qd = hweight_long(perf->ufs->hba->outstanding_reqs);

	spin_lock_irqsave(&perf->lock, flags);
	ufs_perf_sample(perf, qd, ktime_get());
	keep = perf->boost || perf->hat != HAT_RARE || perf->freq != FREQ_RARE;
	if (keep)
		mod_timer(&perf->timer,
			  jiffies + msecs_to_jiffies(UFS_PERF_RESET_MS));
	else
		perf->armed = false;
	spin_unlock_irqrestore(&perf->lock, flags);
}

void exynos_ufs_perf_issue(struct exynos_ufs *ufs, struct ufs_hba *hba,
			   struct scsi_cmnd *cmd)
{
	struct exynos_ufs_perf *perf = ufs->perf;
	unsigned long flags;
	u32 qd;

	if (!perf || !cmd)
		return;

	qd = hweight_long(hba->outstanding_reqs) + 1;
	spin_lock_irqsave(&perf->lock, flags);
	ufs_perf_note_seq(perf, cmd);
	ufs_perf_sample(perf, qd, ktime_get());
	if (!perf->armed) {
		perf->armed = true;
		mod_timer(&perf->timer,
			  jiffies + msecs_to_jiffies(UFS_PERF_RESET_MS));
	}
	spin_unlock_irqrestore(&perf->lock, flags);
}

void exynos_ufs_perf_reset(struct exynos_ufs *ufs)
{
	struct exynos_ufs_perf *perf = ufs->perf;
	unsigned long flags;

	if (!perf)
		return;

	spin_lock_irqsave(&perf->lock, flags);
	perf->hat = HAT_DROP;
	perf->freq = FREQ_DROP;
	perf->seq_continue = 0;
	perf->count = 0;
	perf->start_count_time = -1;
	ufs_perf_decide(perf);
	perf->hat = HAT_RARE;
	perf->freq = FREQ_RARE;
	perf->armed = false;
	spin_unlock_irqrestore(&perf->lock, flags);
	del_timer(&perf->timer);
}

int exynos_ufs_perf_init(struct exynos_ufs *ufs, struct ufs_hba *hba)
{
	struct exynos_ufs_perf *perf;

	perf = devm_kzalloc(ufs->dev, sizeof(*perf), GFP_KERNEL);
	if (!perf)
		return -ENOMEM;

	perf->ufs = ufs;
	perf->hat = HAT_RARE;
	perf->freq = FREQ_RARE;
	perf->start_count_time = -1;
	spin_lock_init(&perf->lock);
	timer_setup(&perf->timer, ufs_perf_timer, 0);
	INIT_WORK(&perf->work, ufs_perf_work);
	pm_qos_add_request(&perf->mif_qos, PM_QOS_BUS_THROUGHPUT, 0);
	ufs->hba = hba;
	ufs->perf = perf;
	return 0;
}

void exynos_ufs_perf_exit(struct exynos_ufs *ufs)
{
	struct exynos_ufs_perf *perf = ufs->perf;

	if (!perf)
		return;

	ufs->perf = NULL;
	del_timer_sync(&perf->timer);
	cancel_work_sync(&perf->work);
	pm_qos_update_request(&perf->mif_qos, 0);
	pm_qos_remove_request(&perf->mif_qos);
}
