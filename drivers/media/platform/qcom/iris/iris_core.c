// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/pm_runtime.h>
#include <linux/sysfs.h>

#include "iris_core.h"
#include "iris_firmware.h"
#include "iris_state.h"
#include "iris_vpu_common.h"

static int iris_busy_index(enum domain_type domain)
{
	return domain == DECODER ? 0 : 1;
}

void iris_busy_update(struct iris_core *core, enum domain_type domain,
		      bool streaming)
{
	unsigned long flags;
	int idx = iris_busy_index(domain);

	spin_lock_irqsave(&core->busy_lock, flags);
	if (streaming) {
		if (!core->busy_streams[idx]++)
			core->busy_start_ns[idx] = ktime_get_ns();
	} else if (core->busy_streams[idx]) {
		if (!--core->busy_streams[idx])
			core->busy_total_ns[idx] +=
				ktime_get_ns() - core->busy_start_ns[idx];
	}
	spin_unlock_irqrestore(&core->busy_lock, flags);
}

static u64 iris_busy_total_ns(struct iris_core *core, int idx, u64 now)
{
	u64 total = core->busy_total_ns[idx];

	if (core->busy_streams[idx])
		total += now - core->busy_start_ns[idx];

	return total;
}

static int iris_busy_percent(struct iris_core *core, enum domain_type domain)
{
	unsigned long flags;
	u64 now, total, busy_delta, wall_delta;
	int idx = iris_busy_index(domain);
	int percent = 0;

	spin_lock_irqsave(&core->busy_lock, flags);
	now = ktime_get_ns();
	total = iris_busy_total_ns(core, idx, now);
	if (!core->busy_sample_ns[idx]) {
		core->busy_sample_ns[idx] = now;
		core->busy_sample_busy_ns[idx] = total;
	} else {
		busy_delta = total - core->busy_sample_busy_ns[idx];
		wall_delta = now - core->busy_sample_ns[idx];
		/* Multiple readers should not produce tiny, misleading windows.
		 * This measures time with a streaming session, not VPU cycles.
		 */
		if (wall_delta >= 100 * NSEC_PER_MSEC) {
			core->busy_cached_percent[idx] =
				mul_u64_u64_div_u64(min(busy_delta, wall_delta),
						   100, wall_delta);
			core->busy_sample_ns[idx] = now;
			core->busy_sample_busy_ns[idx] = total;
		}
		percent = core->busy_cached_percent[idx];
	}
	spin_unlock_irqrestore(&core->busy_lock, flags);

	return percent;
}

static ssize_t decoder_busy_percent_show(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	struct iris_core *core = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", iris_busy_percent(core, DECODER));
}
static DEVICE_ATTR_RO(decoder_busy_percent);

static ssize_t encoder_busy_percent_show(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	struct iris_core *core = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", iris_busy_percent(core, ENCODER));
}
static DEVICE_ATTR_RO(encoder_busy_percent);

static struct attribute *iris_busy_attrs[] = {
	&dev_attr_decoder_busy_percent.attr,
	&dev_attr_encoder_busy_percent.attr,
	NULL
};

const struct attribute_group iris_busy_group = {
	.attrs = iris_busy_attrs,
};

void iris_core_deinit(struct iris_core *core)
{
	int ret;

	ret = pm_runtime_resume_and_get(core->dev);


	iris_acquire_core_lock(core);
	if (core->state != IRIS_CORE_DEINIT) {
		iris_fw_unload(core);

		if (!ret)
			iris_vpu_power_off(core);

		iris_hfi_queues_deinit(core);
		core->state = IRIS_CORE_DEINIT;
	}
	iris_release_core_lock(core);

	if (!ret)
		pm_runtime_put_sync(core->dev);
}

static int iris_wait_for_system_response(struct iris_core *core)
{
	int ret;

	if (core->state == IRIS_CORE_ERROR)
		return -EIO;

	ret = wait_for_completion_timeout(&core->core_init_done,
					  msecs_to_jiffies(HW_RESPONSE_TIMEOUT_VALUE));
	if (!ret) {
		core->state = IRIS_CORE_ERROR;
		return -ETIMEDOUT;
	}

	return 0;
}

int iris_core_init(struct iris_core *core)
{
	int ret;

	iris_acquire_core_lock(core);
	if (core->state == IRIS_CORE_INIT) {
		ret = 0;
		goto exit;
	} else if (core->state == IRIS_CORE_ERROR) {
		/* An asynchronous init timeout or firmware error can leave
		 * power, IRQ, and queues owned by the failed core. Do not
		 * advertise DEINIT without actual teardown. The recovery
		 * worker or removal path must release those resources. */
		ret = -EIO;
		goto exit;
	}

	core->state = IRIS_CORE_INIT;

	ret = iris_hfi_queues_init(core);
	if (ret)
		goto error;

	ret = iris_vpu_power_on(core);
	if (ret)
		goto error_queue_deinit;

	ret = iris_fw_load(core);
	if (ret)
		goto error_power_off;

	ret = iris_vpu_boot_firmware(core);
	if (ret)
		goto error_unload_fw;

	ret = iris_vpu_switch_to_hwmode(core);
	if (ret)
		goto error_unload_fw;

	core->iris_firmware_data->init_hfi_ops(core);

	ret = iris_hfi_core_init(core);
	if (ret)
		goto error_unload_fw;

	iris_release_core_lock(core);

	return iris_wait_for_system_response(core);

error_unload_fw:
	iris_fw_unload(core);
error_power_off:
	iris_vpu_power_off(core);
error_queue_deinit:
	iris_hfi_queues_deinit(core);
error:
	core->state = IRIS_CORE_DEINIT;
exit:
	iris_release_core_lock(core);

	return ret;
}
