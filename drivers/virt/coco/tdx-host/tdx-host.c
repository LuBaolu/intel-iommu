// SPDX-License-Identifier: GPL-2.0
/*
 * TDX host user interface driver
 *
 * Copyright (C) 2025 Intel Corporation
 */
#define pr_fmt(fmt) "tdx-host: " fmt

#include <linux/device/faux.h>
#include <linux/dmar.h>
#include <linux/firmware.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pci.h>
#include <linux/pci-tsm.h>
#include <linux/sizes.h>
#include <linux/sysfs.h>
#include <linux/tsm.h>

#include <asm/cpu_device_id.h>
#include <asm/seamldr.h>
#include <asm/tdx.h>
#include <asm/tdx_global_metadata.h>

static const struct x86_cpu_id tdx_host_ids[] = {
	X86_MATCH_FEATURE(X86_FEATURE_TDX_HOST_PLATFORM, NULL),
	{}
};
MODULE_DEVICE_TABLE(x86cpu, tdx_host_ids);

struct tdx_tsm_link {
	struct pci_tsm_pf0 pci;
};

static struct tdx_tsm_link *to_tdx_tsm_link(struct pci_tsm *tsm)
{
	return container_of(tsm, struct tdx_tsm_link, pci.base_tsm);
}

/* These describe the trusted invalidation queue buffers. */
#define IQ_BUFFER_ORDER		1
#define IQ_BUFFER_SIZE		(SZ_4K << IQ_BUFFER_ORDER)

/*
 * struct tdx_iommu - Host state of an IOMMU in TDX mode
 * @node: Link in tdx_iommu_list
 * @params: IOMMU information from the intel-iommu driver
 * @tdx_iommu_id: Identifier returned by TDH.IOMMU.SETUP
 * @mt_pages: Pages handed to the TDX module by TDH.IOMMU.SETUP
 * @mt_order: Allocation order of @mt_pages
 */
struct tdx_iommu {
	struct list_head node;
	struct intel_iommu_tdx_params params;
	u64 tdx_iommu_id;
	void *mt_pages;
	unsigned int mt_order;
};

/* Protects tdx_iommu_list and the per-IOMMU setup state. */
static DEFINE_MUTEX(tdx_iommu_lock);
static LIST_HEAD(tdx_iommu_list);

/* @pages holds the IQ buffers first, followed by the metadata pages. */
static void populate_hpa_list(struct tdx_hpa_list *hpa_list, void *pages,
			      unsigned int nr_mt_pages)
{
	phys_addr_t pa = __pa(pages);
	unsigned int i, n = 0;

	for (i = 0; i < TDX_IOMMU_SETUP_IQ_NR; i++, pa += IQ_BUFFER_SIZE)
		hpa_list->phys[n++] = tdx_hpa_list_entry(pa, IQ_BUFFER_ORDER);

	for (i = 0; i < nr_mt_pages; i++, pa += SZ_4K)
		hpa_list->phys[n++] = tdx_hpa_list_entry(pa, 0);
}

static struct tdx_iommu *tdx_iommu_find(u64 reg_base_addr)
{
	struct tdx_iommu *tiommu;

	lockdep_assert_held(&tdx_iommu_lock);

	list_for_each_entry(tiommu, &tdx_iommu_list, node)
		if (tiommu->params.reg_base_addr == reg_base_addr)
			return tiommu;

	return NULL;
}

/* Allocate the IOMMU_MT pages and issue TDH.IOMMU.SETUP. */
static int tdx_iommu_setup(struct tdx_iommu *tiommu)
{
	const struct tdx_sys_info *sysinfo = tdx_get_sysinfo();
	struct intel_iommu_tdx_params *params = &tiommu->params;
	struct tdx_hpa_list *hpa_list;
	unsigned int nr_mt_pages;
	unsigned int mt_order;
	struct page *page;
	void *mt_pages;
	int ret;
	u64 r;

	if (!sysinfo)
		return -ENXIO;

	nr_mt_pages = sysinfo->tdx_connect.iommu_mt_page_count;
	if (!nr_mt_pages ||
	    nr_mt_pages > TDX_HPA_LIST_MAX_NR_PAGES - TDX_IOMMU_SETUP_IQ_NR)
		return -EINVAL;

	/* Input to TDH.IOMMU.SETUP only; freed after the call. */
	hpa_list = kzalloc_obj(*hpa_list);
	if (!hpa_list)
		return -ENOMEM;

	/* Typically 4 IQ + 4 metadata pages (order 3); one block is enough. */
	mt_order = get_order(TDX_IOMMU_SETUP_IQ_NR * IQ_BUFFER_SIZE +
			     nr_mt_pages * SZ_4K);
	page = alloc_pages_node(params->node, GFP_KERNEL | __GFP_ZERO, mt_order);
	if (!page) {
		ret = -ENOMEM;
		goto free_hpa_list;
	}
	mt_pages = page_address(page);

	populate_hpa_list(hpa_list, mt_pages, nr_mt_pages);

	ret = intel_iommu_tdx_acquire(params);
	if (ret)
		goto free_pages;

	r = tdh_iommu_setup(params->reg_base_addr, hpa_list,
			    TDX_IOMMU_SETUP_IQ_NR + nr_mt_pages,
			    &tiommu->tdx_iommu_id);
	if (r) {
		intel_iommu_tdx_release(params);
		pr_err("TDH.IOMMU.SETUP failed, regbase 0x%llx status 0x%llx\n",
		       params->reg_base_addr, r);
		ret = -EIO;
		goto free_pages;
	}

	tiommu->mt_pages = mt_pages;
	tiommu->mt_order = mt_order;
	kfree(hpa_list);

	pr_info("TDH.IOMMU.SETUP succeeded, regbase 0x%llx\n", params->reg_base_addr);

	return 0;

free_pages:
	free_pages((unsigned long)mt_pages, mt_order);
free_hpa_list:
	kfree(hpa_list);
	return ret;
}

/* Issue TDH.IOMMU.CLEAR and release what TDH.IOMMU.SETUP took. */
static void tdx_iommu_clear(struct tdx_iommu *tiommu)
{
	u64 r;

	r = tdh_iommu_clear(tiommu->tdx_iommu_id);
	if (r) {
		pr_err("TDH.IOMMU.CLEAR failed, regbase 0x%llx tdx_iommu_id 0x%llx status 0x%llx\n",
		       tiommu->params.reg_base_addr, tiommu->tdx_iommu_id, r);
		/* The pages stay with the TDX module. */
		return;
	}

	intel_iommu_tdx_release(&tiommu->params);
	free_pages((unsigned long)tiommu->mt_pages, tiommu->mt_order);
	tiommu->mt_pages = NULL;
}

/*
 * tdx_iommu_enable() - Set up the TDX I/O stack for a device
 * @pdev: PCI device connecting through the TSM
 *
 * The first device behind an IOMMU puts that IOMMU's I/O stack into TDX
 * mode. The I/O stack then stays in TDX mode until tdx_iommu_disable_all(),
 * so that reconnecting devices don't repeat the setup.
 *
 * Return: 0 on success and error number on failure.
 */
static int tdx_iommu_enable(struct pci_dev *pdev)
{
	struct intel_iommu_tdx_params params;
	struct tdx_iommu *tiommu;
	int ret;

	ret = intel_iommu_tdx_get_params(pdev, &params);
	if (ret)
		return ret;

	guard(mutex)(&tdx_iommu_lock);

	if (tdx_iommu_find(params.reg_base_addr))
		return 0;

	tiommu = kzalloc_obj(*tiommu);
	if (!tiommu)
		return -ENOMEM;

	tiommu->params = params;
	ret = tdx_iommu_setup(tiommu);
	if (ret) {
		kfree(tiommu);
		return ret;
	}

	list_add(&tiommu->node, &tdx_iommu_list);

	return 0;
}

/*
 * tdx_iommu_disable_all() - Take all IOMMUs out of TDX mode
 *
 * Call this only after the TSM is unregistered, so no device can still
 * be using trusted DMA. If TDH.IOMMU.CLEAR fails for an IOMMU, the TDX
 * module may still own its IOMMU_MT pages, so they are leaked. The
 * intel-iommu driver then keeps the IOMMU acquired and rejects later
 * setup attempts.
 */
static void tdx_iommu_disable_all(void)
{
	struct tdx_iommu *tiommu, *tmp;

	guard(mutex)(&tdx_iommu_lock);

	list_for_each_entry_safe(tiommu, tmp, &tdx_iommu_list, node) {
		tdx_iommu_clear(tiommu);
		list_del(&tiommu->node);
		kfree(tiommu);
	}
}

static int tdx_tsm_link_connect(struct pci_dev *pdev)
{
	int ret;

	ret = tdx_iommu_enable(pdev);
	if (ret)
		return ret;

	/* TDISP connect flow isn't complete yet. Leave the IOMMU in TDX mode. */
	return -ENXIO;
}

static void tdx_tsm_link_disconnect(struct pci_dev *pdev)
{
}

static struct pci_tsm *tdx_tsm_link_pf0_probe(struct tsm_dev *tsm_dev,
					      struct pci_dev *pdev)
{
	struct tdx_tsm_link *tlink;
	int rc;

	tlink = kzalloc_obj(*tlink);
	if (!tlink)
		return NULL;

	rc = pci_tsm_pf0_constructor(pdev, &tlink->pci, tsm_dev);
	if (rc)
		goto err_free;

	return &tlink->pci.base_tsm;

err_free:
	kfree(tlink);
	return NULL;
}

static void tdx_tsm_link_pf0_remove(struct pci_tsm *tsm)
{
	struct tdx_tsm_link *tlink = to_tdx_tsm_link(tsm);

	pci_tsm_pf0_destructor(&tlink->pci);
	kfree(tlink);
}

static struct pci_tsm *tdx_tsm_link_fn_probe(struct tsm_dev *tsm_dev,
					     struct pci_dev *pdev)
{
	struct pci_tsm *pci_tsm;
	int rc;

	pci_tsm = kzalloc_obj(*pci_tsm);
	if (!pci_tsm)
		return NULL;

	rc = pci_tsm_link_constructor(pdev, pci_tsm, tsm_dev);
	if (rc)
		goto err_free;

	return pci_tsm;

err_free:
	kfree(pci_tsm);
	return NULL;
}

static struct pci_tsm *tdx_tsm_link_probe(struct tsm_dev *tsm_dev,
					  struct pci_dev *pdev)
{
	if (is_pci_tsm_pf0(pdev))
		return tdx_tsm_link_pf0_probe(tsm_dev, pdev);

	return tdx_tsm_link_fn_probe(tsm_dev, pdev);
}

static void tdx_tsm_link_remove(struct pci_tsm *tsm)
{
	if (is_pci_tsm_pf0(tsm->pdev)) {
		tdx_tsm_link_pf0_remove(tsm);
		return;
	}

	/* for sub-functions */
	kfree(tsm);
}

static struct pci_tsm_ops tdx_tsm_link_ops = {
	.probe = tdx_tsm_link_probe,
	.remove = tdx_tsm_link_remove,
	.connect = tdx_tsm_link_connect,
	.disconnect = tdx_tsm_link_disconnect,
};

static void unregister_link_tsm(void *link)
{
	tsm_unregister(link);
	tdx_iommu_disable_all();
}

static bool tdx_supports_link_tsm(const struct tdx_sys_info *sysinfo)
{
	if (!IS_ENABLED(CONFIG_INTEL_IOMMU))
		return false;

	if (!(sysinfo->features.tdx_features0 & TDX_FEATURES0_TDXCONNECT))
		return false;

	/* Dynamic PAMT isn't supported with TDX Connect yet. */
	if (tdx_supports_dynamic_pamt(sysinfo))
		return false;

	/* TDISP operations aren't implemented yet. */
	return false;
}

static void tdx_link_tsm_init(struct device *dev)
{
	const struct tdx_sys_info *sysinfo = tdx_get_sysinfo();
	struct tsm_dev *link;

	if (!sysinfo || !tdx_supports_link_tsm(sysinfo))
		return;

	link = tsm_register(dev, &tdx_tsm_link_ops);
	if (IS_ERR(link)) {
		dev_warn(dev, "failed to register TSM: %pe\n", link);
		return;
	}

	if (devm_add_action_or_reset(dev, unregister_link_tsm, link))
		dev_warn(dev, "failed to register TSM cleanup\n");
}

static ssize_t version_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	const struct tdx_sys_info *tdx_sysinfo = tdx_get_sysinfo();
	const struct tdx_sys_info_version *ver;
	int ret;

	if (!tdx_sysinfo)
		return -ENXIO;

	/*
	 * The version number can change during an update.
	 * Lock out updates while printing the version.
	 */
	seamldr_lock_module_update();

	ver = &tdx_sysinfo->version;
	ret = sysfs_emit(buf, TDX_VERSION_FMT "\n", ver->major_version,
						    ver->minor_version,
						    ver->update_version);
	seamldr_unlock_module_update();

	return ret;
}
static DEVICE_ATTR_RO(version);

static struct attribute *tdx_host_attrs[] = {
	&dev_attr_version.attr,
	NULL,
};

static const struct attribute_group tdx_host_group = {
	.attrs = tdx_host_attrs,
};

static ssize_t seamldr_version_show(struct device *dev, struct device_attribute *attr,
				    char *buf)
{
	struct seamldr_info info;
	int ret;

	ret = seamldr_get_info(&info);
	if (ret)
		return ret;

	return sysfs_emit(buf, TDX_VERSION_FMT "\n", info.major_version,
						     info.minor_version,
						     info.update_version);
}

static ssize_t num_remaining_updates_show(struct device *dev,
					  struct device_attribute *attr,
					  char *buf)
{
	struct seamldr_info info;
	int ret;

	ret = seamldr_get_info(&info);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%u\n", info.num_remaining_updates);
}

/*
 * These attributes are intended for managing TDX module updates. Reading
 * them issues a slow, serialized P-SEAMLDR query, so keep them admin-only.
 */
static DEVICE_ATTR_ADMIN_RO(seamldr_version);
static DEVICE_ATTR_ADMIN_RO(num_remaining_updates);

static struct attribute *seamldr_attrs[] = {
	&dev_attr_seamldr_version.attr,
	&dev_attr_num_remaining_updates.attr,
	NULL,
};

static bool supports_runtime_update(void)
{
	const struct tdx_sys_info *sysinfo = tdx_get_sysinfo();

	if (!sysinfo)
		return false;

	if (!tdx_supports_runtime_update(sysinfo))
		return false;

	/*
	 * This bug makes P-SEAMLDR calls clobber the current VMCS
	 * which breaks KVM. Avoid P-SEAMLDR calls by hiding all
	 * attributes if the CPU has this bug.
	 */
	if (boot_cpu_has_bug(X86_BUG_SEAMRET_INVD_VMCS))
		return false;

	return true;
}

static umode_t seamldr_group_visible(struct kobject *kobj, struct attribute *attr, int idx)
{
	if (!supports_runtime_update())
		return 0;

	return attr->mode;
}

static const struct attribute_group seamldr_group = {
	.attrs = seamldr_attrs,
	.is_visible = seamldr_group_visible,
};

static const struct attribute_group *tdx_host_groups[] = {
	&tdx_host_group,
	&seamldr_group,
	NULL,
};

static enum fw_upload_err tdx_fw_prepare(struct fw_upload *fwl,
					 const u8 *data, u32 data_len)
{
	return FW_UPLOAD_ERR_NONE;
}

static enum fw_upload_err tdx_fw_write(struct fw_upload *fwl, const u8 *data,
				       u32 offset, u32 data_len, u32 *written)
{
	int ret;

	ret = seamldr_install_module(data, data_len);
	switch (ret) {
	case 0:
		*written = data_len;
		return FW_UPLOAD_ERR_NONE;
	default:
		return FW_UPLOAD_ERR_FW_INVALID;
	}
}

static enum fw_upload_err tdx_fw_poll_complete(struct fw_upload *fwl)
{
	/*
	 * The upload completed during tdx_fw_write().
	 * Never poll for completion.
	 */
	return FW_UPLOAD_ERR_NONE;
}

static void tdx_fw_cancel(struct fw_upload *fwl)
{
	/*
	 * TDX module updates are not cancellable.
	 * Provide a no-op callback to satisfy fw_upload_ops.
	 */
}

static const struct fw_upload_ops tdx_fw_ops = {
	.prepare	= tdx_fw_prepare,
	.write		= tdx_fw_write,
	.poll_complete	= tdx_fw_poll_complete,
	.cancel		= tdx_fw_cancel,
};

static void seamldr_deinit(void *tdx_fwl)
{
	firmware_upload_unregister(tdx_fwl);
}

static int seamldr_init(struct device *dev)
{
	struct fw_upload *tdx_fwl;

	if (!supports_runtime_update())
		return 0;

	tdx_fwl = firmware_upload_register(THIS_MODULE, dev, "tdx_module",
					   &tdx_fw_ops, NULL);
	if (IS_ERR(tdx_fwl))
		return PTR_ERR(tdx_fwl);

	return devm_add_action_or_reset(dev, seamldr_deinit, tdx_fwl);
}

static int tdx_host_probe(struct faux_device *fdev)
{
	int ret;

	ret = seamldr_init(&fdev->dev);
	if (ret)
		return ret;

	tdx_link_tsm_init(&fdev->dev);

	return 0;
}

static const struct faux_device_ops tdx_host_ops = {
	.probe		= tdx_host_probe,
};

static struct faux_device *fdev;

static int __init tdx_host_init(void)
{
	if (!x86_match_cpu(tdx_host_ids) || !tdx_get_sysinfo())
		return -ENODEV;

	fdev = faux_device_create_with_groups(KBUILD_MODNAME, NULL,
					      &tdx_host_ops,
					      tdx_host_groups);
	if (!fdev)
		return -ENODEV;

	return 0;
}
module_init(tdx_host_init);

static void __exit tdx_host_exit(void)
{
	faux_device_destroy(fdev);
}
module_exit(tdx_host_exit);

MODULE_DESCRIPTION("TDX Host Services");
MODULE_LICENSE("GPL");
