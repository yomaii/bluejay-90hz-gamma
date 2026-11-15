// SPDX-License-Identifier: GPL-2.0
/*
 * Per-brightness regamma correction for the Pixel 6a panel at 90Hz.
 *
 * Uses the exynos-drm DQE debug interface (debugfs dri/0/crtc-0/dqe/regamma), backed by
 *   struct exynos_debug_info { bool force_en; bool verbose; bool dirty; };
 *   struct drm_color_lut force_lut[65];
 * While force_en is set, every commit uses force_lut instead of the system regamma table;
 * dirty makes the next frame reprogram the hardware.
 *
 * Screen on at 90Hz: load the table for the current backlight band and set force_en.
 * Otherwise: clear force_en and leave the system table in place.
 *
 * The layout is verified before anything is written (lut node names, 16-bit elements,
 * count 65, all three pointing at force_lut == force_en + 4, dirty == force_en + 2);
 * on mismatch the module only logs.
 */
#define pr_fmt(fmt) "port_gamma: " fmt

#include <linux/backlight.h>
#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/kernfs.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>
#include <drm/drm_mode.h>

#include "port_gamma_tables.h"

#define PANEL_COMPAT	"samsung,s6e3fc3_6a"
#define POLL_MS		200
#define RETRY_MS	1000
#define RETRY_MAX	600
/* gs101 regamma has 65 nodes; the tables carry 66 (last one duplicated). */
#define HW_NODES	65
static_assert(PG_NODES >= HW_NODES);

static bool enable = true;
module_param(enable, bool, 0644);
MODULE_PARM_DESC(enable, "apply the 90Hz regamma tables (0 = hand back to the system)");

/* struct debugfs_lut from exynos_drm_dqe.h */
struct pg_debugfs_lut {
	void *lut_ptr;
	struct drm_color_lut *dlut_ptr;
	char name[32];
	u32 elem_size;
	size_t count;
	size_t pcount;
	bool *dirty;
};

static bool *force_en, *dirty;
static struct drm_color_lut *force_lut;
static u16 *shadow[3];			/* what reading lut/<channel> in debugfs shows */
static struct backlight_device *bd;
static struct device *panel;
static struct device_attribute *rr_attr;
static char *rr_buf;

static int cur_band = -1;
static bool on;
static int tries;
static bool attached;

static void pg_work_fn(struct work_struct *w);
static DECLARE_DELAYED_WORK(pg_work, pg_work_fn);

/*
 * Find a child dentry by walking d_subdirs. debugfs_lookup() goes through inode_permission(),
 * and SELinux denies the kernel domain searching crtc-0 (vendor_dri_debugfs). debugfs dentries
 * stay in the dcache and exynos-drm never removes these.
 */
static struct dentry *pg_child(struct dentry *parent, const char *name)
{
	struct dentry *c, *found = NULL;

	spin_lock(&parent->d_lock);
	list_for_each_entry(c, &parent->d_subdirs, d_child) {
		if (d_really_is_positive(c) && !strcmp(c->d_name.name, name)) {
			found = c;
			break;
		}
	}
	spin_unlock(&parent->d_lock);
	return found;
}

static void *pg_private(const char *const *parts, int n)
{
	struct dentry *root, *d;
	void *priv = NULL;
	int i;

	root = debugfs_lookup(parts[0], NULL);
	if (IS_ERR_OR_NULL(root))
		return NULL;
	d = root;
	for (i = 1; i < n && d; i++)
		d = pg_child(d, parts[i]);
	if (d && d_inode(d))
		priv = d_inode(d)->i_private;
	dput(root);
	return priv;
}

static int pg_attach_dqe(void)
{
	static const char *const fe[] = { "dri", "0", "crtc-0", "dqe", "regamma", "force_enable" };
	static const char *const chn[] = { "red", "green", "blue" };
	const char *lp[] = { "dri", "0", "crtc-0", "dqe", "regamma", "lut", NULL };
	struct pg_debugfs_lut *l;
	bool *f;
	int c;

	f = pg_private(fe, ARRAY_SIZE(fe));
	if (!f)
		return -EAGAIN;

	for (c = 0; c < 3; c++) {
		lp[6] = chn[c];
		l = pg_private(lp, ARRAY_SIZE(lp));
		if (!l) {
			pr_err("regamma/lut/%s not found\n", chn[c]);
			return -ENODEV;
		}
		if (strncmp(l->name, chn[c], sizeof(l->name)) || l->elem_size != 16 ||
		    l->count != HW_NODES || !l->lut_ptr ||
		    (void *)l->dlut_ptr != (void *)((u8 *)f + 4) ||
		    (void *)l->dirty != (void *)((u8 *)f + 2)) {
			pr_err("layout check failed on %s (name '%.8s' elem %u count %zu dlut %+td dirty %+td)\n",
			       chn[c], l->name, l->elem_size, l->count,
			       (u8 *)l->dlut_ptr - (u8 *)f, (u8 *)l->dirty - (u8 *)f);
			return -ENODEV;
		}
		shadow[c] = l->lut_ptr;
	}
	force_en = f;
	dirty = (bool *)((u8 *)f + 2);
	force_lut = (struct drm_color_lut *)((u8 *)f + 4);
	return 0;
}

static int pg_attach_panel(void)
{
	struct device_node *np = NULL;
	struct kernfs_node *kn;

	while (!bd && (np = of_find_compatible_node(np, NULL, PANEL_COMPAT)))
		bd = of_find_backlight_by_node(np);
	if (!bd)
		return -EAGAIN;
	panel = bd->dev.parent;
	if (!panel)
		return -ENODEV;

	kn = kernfs_find_and_get_ns(panel->kobj.sd, "refresh_rate", NULL);
	if (!kn)
		return -EAGAIN;
	rr_attr = container_of((struct attribute *)kn->priv, struct device_attribute, attr);
	kernfs_put(kn);
	if (!rr_attr->show || strcmp(rr_attr->attr.name, "refresh_rate")) {
		pr_err("refresh_rate attribute looks wrong\n");
		rr_attr = NULL;
		return -ENODEV;
	}
	return 0;
}

static int pg_read_rr(void)
{
	int v = 0;
	const char *s = rr_buf;

	if (rr_attr->show(panel, rr_attr, rr_buf) <= 0)
		return -1;
	while (*s >= '0' && *s <= '9')
		v = v * 10 + (*s++ - '0');
	return v;
}

static void pg_load_band(int band)
{
	int i, c;

	for (i = 0; i < HW_NODES; i++) {
		force_lut[i].red   = pg_lut[band][0][i];
		force_lut[i].green = pg_lut[band][1][i];
		force_lut[i].blue  = pg_lut[band][2][i];
		for (c = 0; c < 3; c++)
			shadow[c][i] = pg_lut[band][c][i];
	}
	smp_wmb();
	WRITE_ONCE(*dirty, true);
}

static void pg_work_fn(struct work_struct *w)
{
	int b, rr, band;

	if (!attached) {
		int ret = pg_attach_panel();
		int step = 1;

		if (!ret) {
			step = 2;
			ret = pg_attach_dqe();
		}
		if (ret && tries % 10 == 0)
			pr_info("waiting: step %d ret %d (backlight %s, refresh_rate %s)\n",
				step, ret, bd ? "found" : "-", rr_attr ? "found" : "-");
		if (ret == -EAGAIN && ++tries < RETRY_MAX) {
			schedule_delayed_work(&pg_work, msecs_to_jiffies(RETRY_MS));
			return;
		}
		if (ret) {
			pr_err("not attached (%d), giving up\n", ret);
			return;
		}
		attached = true;
		pr_info("attached: %d bands, backlight %d, refresh_rate %d\n",
			PG_BANDS, bd->props.brightness, pg_read_rr());
	}

	b = bd->props.brightness;
	rr = pg_read_rr();

	if (READ_ONCE(enable) && rr == 90 && b > 0) {
		for (band = 0; band < PG_BANDS - 1 && b > pg_edges[band]; band++)
			;
		if (band != cur_band) {
			pg_load_band(band);
			cur_band = band;
		}
		if (!on) {
			WRITE_ONCE(*force_en, true);
			WRITE_ONCE(*dirty, true);
			on = true;
		}
	} else {
		if (on) {
			WRITE_ONCE(*force_en, false);
			on = false;
		}
		cur_band = -1;
	}
	schedule_delayed_work(&pg_work, msecs_to_jiffies(POLL_MS));
}

static int __init pg_init(void)
{
	rr_buf = kzalloc(PAGE_SIZE, GFP_KERNEL);
	if (!rr_buf)
		return -ENOMEM;
	schedule_delayed_work(&pg_work, msecs_to_jiffies(RETRY_MS));
	return 0;
}

static void __exit pg_exit(void)
{
	cancel_delayed_work_sync(&pg_work);
	if (on)
		WRITE_ONCE(*force_en, false);
	if (bd)
		put_device(&bd->dev);
	kfree(rr_buf);
}

module_init(pg_init);
module_exit(pg_exit);
MODULE_DESCRIPTION("Pixel 6a 90Hz regamma calibration");
MODULE_LICENSE("GPL");
