// SPDX-License-Identifier: MIT
/*
 * Copyright © 2025 Intel Corporation
 */

#include <linux/kobject.h>
#include <linux/slab.h>
#include <linux/sysfs.h>

#include "xe_assert.h"
#include "xe_device.h"
#include "xe_gt.h"
#include "xe_gt_sriov_pf_config.h"
#include "xe_pm.h"
#include "xe_sriov.h"
#include "xe_sriov_pf.h"
#include "xe_sriov_pf_helpers.h"

/*
 *      /sys/bus/pci/devices/<BDF>/
 *      ├── iov
 *      │   ├── pf
 *      │   │   ├── gt0
 *      │   │   │   ├── ggtt_spare
 *      │   │   │   ├── lmem_spare
 *      │   │   │   ├── doorbells_spare
 *      │   │   │   ├── contexts_spare
 *      │   │   │   ├── exec_quantum_ms
 *      │   │   │   ├── preempt_timeout_us
 *      │   │   │   ├── sched_priority
 *      │   ├── vf1
 *      │   │   ├── gt0
 *      │   │   │   ├── ggtt_quota
 *      │   │   │   ├── lmem_quota
 *      │   │   │   ├── doorbells_quota
 *      │   │   │   ├── contexts_quota
 *      │   │   │   ├── exec_quantum_ms
 *      │   │   │   ├── preempt_timeout_us
 *      │   │   │   ├── sched_priority
 */

struct xe_sriov_gt_kobj {
	struct kobject base;
	struct xe_gt *gt;
	unsigned int vfid;
};

#define to_sriov_gt_kobj(kobj) container_of(kobj, struct xe_sriov_gt_kobj, base)

#define DEFINE_SRIOV_GT_CONFIG_SYSFS_OPS(CONFIG, TYPE)				\
										\
static ssize_t CONFIG##_show(struct kobject *kobj,				\
			     struct kobj_attribute *attr, char *buf)		\
{										\
	struct xe_sriov_gt_kobj *sk = to_sriov_gt_kobj(kobj);			\
										\
	return sysfs_emit(buf, "%llu\n",					\
			  (u64)xe_gt_sriov_pf_config_get_##CONFIG(sk->gt, sk->vfid)); \
}										\
										\
static ssize_t CONFIG##_store(struct kobject *kobj,				\
			      struct kobj_attribute *attr,			\
			      const char *buf, size_t count)			\
{										\
	struct xe_sriov_gt_kobj *sk = to_sriov_gt_kobj(kobj);			\
	struct xe_device *xe = gt_to_xe(sk->gt);				\
	u64 val;								\
	int err;								\
										\
	err = kstrtou64(buf, 0, &val);						\
	if (err)								\
		return err;							\
										\
	if (val > (TYPE)~0ull)							\
		return -EOVERFLOW;						\
										\
	xe_pm_runtime_get(xe);							\
	err = xe_sriov_pf_wait_ready(xe) ?:					\
	      xe_gt_sriov_pf_config_set_##CONFIG(sk->gt, sk->vfid, val);	\
	xe_pm_runtime_put(xe);							\
										\
	return err ?: count;							\
}

DEFINE_SRIOV_GT_CONFIG_SYSFS_OPS(ggtt, u64);
DEFINE_SRIOV_GT_CONFIG_SYSFS_OPS(lmem, u64);
DEFINE_SRIOV_GT_CONFIG_SYSFS_OPS(ctxs, u32);
DEFINE_SRIOV_GT_CONFIG_SYSFS_OPS(dbs, u32);
DEFINE_SRIOV_GT_CONFIG_SYSFS_OPS(exec_quantum, u32);
DEFINE_SRIOV_GT_CONFIG_SYSFS_OPS(preempt_timeout, u32);
DEFINE_SRIOV_GT_CONFIG_SYSFS_OPS(sched_priority, u32);

#define SRIOV_GT_ATTR(NAME, CONFIG) \
	static struct kobj_attribute NAME = __ATTR(NAME, 0644, CONFIG##_show, CONFIG##_store)

SRIOV_GT_ATTR(ggtt_spare, ggtt);
SRIOV_GT_ATTR(ggtt_quota, ggtt);
SRIOV_GT_ATTR(lmem_spare, lmem);
SRIOV_GT_ATTR(lmem_quota, lmem);
SRIOV_GT_ATTR(doorbells_spare, dbs);
SRIOV_GT_ATTR(doorbells_quota, dbs);
SRIOV_GT_ATTR(contexts_spare, ctxs);
SRIOV_GT_ATTR(contexts_quota, ctxs);
SRIOV_GT_ATTR(exec_quantum_ms, exec_quantum);
SRIOV_GT_ATTR(preempt_timeout_us, preempt_timeout);
SRIOV_GT_ATTR(sched_priority, sched_priority);

static struct attribute *sriov_gt_attrs[] = {
	&ggtt_spare.attr,
	&ggtt_quota.attr,
	&lmem_spare.attr,
	&lmem_quota.attr,
	&doorbells_spare.attr,
	&doorbells_quota.attr,
	&contexts_spare.attr,
	&contexts_quota.attr,
	&exec_quantum_ms.attr,
	&preempt_timeout_us.attr,
	&sched_priority.attr,
	NULL
};

static umode_t sriov_gt_attr_is_visible(struct kobject *kobj,
					struct attribute *attr, int index)
{
	struct xe_sriov_gt_kobj *sk = to_sriov_gt_kobj(kobj);
	struct xe_gt *gt = sk->gt;
	bool is_pf = sk->vfid == PFID;

	if (attr == &ggtt_spare.attr || attr == &ggtt_quota.attr) {
		if (!xe_gt_is_main_type(gt))
			return 0;
	}

	if (attr == &lmem_spare.attr || attr == &lmem_quota.attr) {
		if (!xe_gt_is_main_type(gt) || !xe_device_has_lmtt(gt_to_xe(gt)))
			return 0;
	}

	if (attr == &ggtt_spare.attr || attr == &lmem_spare.attr ||
	    attr == &doorbells_spare.attr || attr == &contexts_spare.attr)
		return is_pf ? attr->mode : 0;

	if (attr == &ggtt_quota.attr || attr == &lmem_quota.attr ||
	    attr == &doorbells_quota.attr || attr == &contexts_quota.attr)
		return is_pf ? 0 : attr->mode;

	return attr->mode;
}

static const struct attribute_group sriov_gt_group = {
	.attrs = sriov_gt_attrs,
	.is_visible = sriov_gt_attr_is_visible,
};
__ATTRIBUTE_GROUPS(sriov_gt);

static void sriov_gt_kobj_release(struct kobject *kobj)
{
	kfree(to_sriov_gt_kobj(kobj));
}

static const struct kobj_type sriov_gt_kobj_type = {
	.release = sriov_gt_kobj_release,
	.sysfs_ops = &kobj_sysfs_ops,
	.default_groups = sriov_gt_groups,
};

static void action_put_kobject(void *arg)
{
	kobject_put(arg);
}

static struct kobject *create_dir(struct xe_device *xe, const char *name,
				  struct kobject *parent)
{
	struct kobject *kobj;
	int err;

	kobj = kobject_create_and_add(name, parent);
	if (!kobj)
		return ERR_PTR(-ENOMEM);

	err = devm_add_action_or_reset(xe->drm.dev, action_put_kobject, kobj);
	return err ? ERR_PTR(err) : kobj;
}

static int create_gt_dir(struct xe_gt *gt, unsigned int vfid, struct kobject *parent)
{
	struct xe_device *xe = gt_to_xe(gt);
	struct xe_sriov_gt_kobj *sk;
	int err;

	sk = kzalloc(sizeof(*sk), GFP_KERNEL);
	if (!sk)
		return -ENOMEM;

	sk->gt = gt;
	sk->vfid = vfid;
	kobject_init(&sk->base, &sriov_gt_kobj_type);

	err = kobject_add(&sk->base, parent, "gt%u", gt->info.id);
	if (err) {
		kobject_put(&sk->base);
		return err;
	}

	return devm_add_action_or_reset(xe->drm.dev, action_put_kobject, &sk->base);
}

/**
 * xe_sriov_pf_sysfs_init() - Register SR-IOV PF provisioning attributes in sysfs.
 * @xe: the &xe_device
 *
 * This function can only be called on PF.
 *
 * Return: 0 on success or a negative error code on failure.
 */
int xe_sriov_pf_sysfs_init(struct xe_device *xe)
{
	int n, totalvfs = xe_sriov_pf_get_totalvfs(xe);
	struct kobject *root, *fn;
	struct xe_gt *gt;
	char name[14]; /* enough for "vf%u\0" up to 2^32 - 1 */
	unsigned int id;
	int err;

	xe_assert(xe, IS_SRIOV_PF(xe));

	root = create_dir(xe, "iov", &xe->drm.dev->kobj);
	if (IS_ERR(root))
		return PTR_ERR(root);

	for (n = 0; n <= totalvfs; n++) {
		if (n)
			snprintf(name, sizeof(name), "vf%u", n);
		else
			strscpy(name, "pf", sizeof(name));

		fn = create_dir(xe, name, root);
		if (IS_ERR(fn))
			return PTR_ERR(fn);

		for_each_gt(gt, xe, id) {
			err = create_gt_dir(gt, n ? VFID(n) : PFID, fn);
			if (err)
				return err;
		}
	}

	return 0;
}
