// SPDX-License-Identifier: GPL-2.0
/*
 * Per-brightness regamma correction for the Pixel 6a panel at 90Hz, applied in the same atomic
 * commit as the refresh rate switch.
 *
 * Uses the exynos-drm DQE debug interface (debugfs dri/0/crtc-0/dqe/regamma), backed by
 *   struct exynos_debug_info { bool force_en; bool verbose; bool dirty; };
 *   struct drm_color_lut force_lut[65];
 * On a DQE update, force_en selects force_lut instead of the system regamma table; dirty makes it
 * reprogram the hardware and is then cleared. The DQE is only updated by commits that have
 * crtc_state->color_mgmt_changed set, and before the panel gets its 60/90Hz switch command, so
 * polling the refresh rate leaves the panel green until some later color update.
 *
 * The crtc's helper vtable is replaced with a copy that wraps two callbacks:
 *   atomic_check: set color_mgmt_changed when the table has to change. This also makes the driver
 *                 refill the system table in the new state (while force_en is set it stores the
 *                 force_lut pointer there, which would otherwise stick after going back to 60Hz).
 *   atomic_begin: runs before the DQE update; loads the table for the new state's refresh rate and
 *                 the current backlight, and sets or clears force_en.
 *
 * The layout is verified before anything is written (lut node names, 16-bit elements,
 * count 65, all three pointing at force_lut == force_en + 4, dirty == force_en + 2);
 * on mismatch the module only logs.
 *
 * parameters/enable: 0 hands back to the system table, from the next frame on.
 * The module can't be unloaded: a commit may be inside the wrappers at any time.
 */
#define pr_fmt(fmt) "port_gamma: " fmt

#include <linux/backlight.h>
#include <linux/debugfs.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/string.h>
#include <linux/workqueue.h>
#include <drm/drm_atomic.h>
#include <drm/drm_crtc.h>
#include <drm/drm_debugfs.h>
#include <drm/drm_device.h>
#include <drm/drm_file.h>
#include <drm/drm_modes.h>
#include <drm/drm_modeset_helper_vtables.h>

#include "port_gamma_tables.h"

#define PANEL_COMPAT	"samsung,s6e3fc3_6a"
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
static struct drm_crtc *crtc0;
static const struct drm_crtc_helper_funcs *orig_funcs;
static struct drm_crtc_helper_funcs pg_funcs;

/* band loaded in force_lut, -1 = system table. Only written by commits, which are serialized per crtc */
static int cur_band = -1;
static int tries;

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

	while (!bd && (np = of_find_compatible_node(np, NULL, PANEL_COMPAT)))
		bd = of_find_backlight_by_node(np);
	if (!bd)
		return -EAGAIN;
	return 0;
}

/* dri/0/name carries a drm_info_node, which leads to the drm_device; match crtc-0 by its debugfs dir */
static int pg_attach_crtc(void)
{
	static const char *const np[] = { "dri", "0", "name" };
	struct drm_info_node *node = pg_private(np, ARRAY_SIZE(np));
	struct drm_crtc *crtc;

	if (!node)
		return -EAGAIN;
	if (!node->minor || !node->minor->dev || !node->dent ||
	    node->dent->d_parent != node->minor->debugfs_root) {
		pr_err("dri/0/name is not a drm_info_node\n");
		return -ENODEV;
	}
	drm_for_each_crtc(crtc, node->minor->dev) {
		if (crtc->debugfs_entry && !strcmp(crtc->debugfs_entry->d_name.name, "crtc-0")) {
			crtc0 = crtc;
			break;
		}
	}
	if (!crtc0)
		return -EAGAIN;
	if (!crtc0->helper_private || !crtc0->helper_private->atomic_check ||
	    !crtc0->helper_private->atomic_begin) {
		pr_err("crtc-0 has no atomic_check/atomic_begin\n");
		return -ENODEV;
	}
	return 0;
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

/* band this crtc state needs, -1 = system table */
static int pg_want(const struct drm_crtc_state *state)
{
	int b = bd->props.brightness;
	int band;

	if (!READ_ONCE(enable) || drm_mode_vrefresh(&state->mode) != 90)
		return -1;
	for (band = 0; band < PG_BANDS - 1 && b > pg_edges[band]; band++)
		;
	return band;
}

static int pg_atomic_check(struct drm_crtc *crtc, struct drm_atomic_state *state)
{
	struct drm_crtc_state *new_state = drm_atomic_get_new_crtc_state(state, crtc);
	const struct drm_crtc_state *old_state = drm_atomic_get_old_crtc_state(state, crtc);

	/*
	 * The driver skips commits during self refresh that update no planes; setting the flag would
	 * force a frame out. Leave it to the next commit that has planes.
	 */
	if (new_state->enable && (!old_state->self_refresh_active || new_state->planes_changed) &&
	    (pg_want(new_state) != READ_ONCE(cur_band) || READ_ONCE(*dirty) ||
	     drm_mode_vrefresh(&new_state->mode) != drm_mode_vrefresh(&old_state->mode)))
		new_state->color_mgmt_changed = true;

	return orig_funcs->atomic_check(crtc, state);
}

static void pg_atomic_begin(struct drm_crtc *crtc, struct drm_atomic_state *state)
{
	struct drm_crtc_state *new_state = drm_atomic_get_new_crtc_state(state, crtc);
	int want = pg_want(new_state);

	if (want >= 0) {
		if (want != cur_band) {
			pg_load_band(want);
			WRITE_ONCE(*force_en, true);
			WRITE_ONCE(cur_band, want);
		}
	} else if (cur_band >= 0 && new_state->color_mgmt_changed) {
		/* without the flag the state may still point at force_lut; wait for the next commit then */
		WRITE_ONCE(*force_en, false);
		WRITE_ONCE(*dirty, true);
		WRITE_ONCE(cur_band, -1);
	}
	/* dirty also survives a commit the driver skipped */
	if (cur_band >= 0 && READ_ONCE(*dirty))
		new_state->color_mgmt_changed = true;

	orig_funcs->atomic_begin(crtc, state);
}

static void pg_work_fn(struct work_struct *w)
{
	int step = 1, ret = pg_attach_panel();

	if (!ret) {
		step = 2;
		ret = pg_attach_dqe();
	}
	if (!ret) {
		step = 3;
		ret = pg_attach_crtc();
	}
	if (ret == -EAGAIN && ++tries < RETRY_MAX) {
		if (tries % 10 == 1)
			pr_info("waiting: step %d\n", step);
		schedule_delayed_work(&pg_work, msecs_to_jiffies(RETRY_MS));
		return;
	}
	if (ret) {
		pr_err("not attached (step %d, %d), giving up\n", step, ret);
		return;
	}

	/* reprogram once on the first frame, in case an earlier table is still in place */
	WRITE_ONCE(*dirty, true);
	orig_funcs = crtc0->helper_private;
	pg_funcs = *orig_funcs;
	pg_funcs.atomic_check = pg_atomic_check;
	pg_funcs.atomic_begin = pg_atomic_begin;
	smp_store_release(&crtc0->helper_private, &pg_funcs);
	pr_info("attached: %d bands, backlight %d\n", PG_BANDS, bd->props.brightness);
}

static int __init pg_init(void)
{
	schedule_delayed_work(&pg_work, msecs_to_jiffies(RETRY_MS));
	return 0;
}

module_init(pg_init);
MODULE_DESCRIPTION("Pixel 6a 90Hz regamma calibration");
MODULE_LICENSE("GPL");
