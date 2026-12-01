/**************************************************************************************************
 *
 * Copyright (c) 2019-2024 Axera Semiconductor Co., Ltd. All Rights Reserved.
 *
 * This source file is the property of Axera Semiconductor Co., Ltd. and
 * may not be copied or distributed in any isomorphic form without the prior
 * written consent of Axera Semiconductor Co., Ltd.
 *
 **************************************************************************************************/

#include <linux/module.h>
#include <linux/init.h>
#include <linux/fs.h>
#include <linux/sched.h>
#include <linux/interrupt.h>
#include <linux/device.h>
#include <linux/string.h>
#include <linux/errno.h>
#include <linux/types.h>
#include <linux/slab.h>
#include <linux/ktime.h>
#include <asm/uaccess.h>
#include <linux/of_platform.h>
#include <linux/miscdevice.h>
#include <linux/ioctl.h>
#include <linux/list.h>
#include <linux/rbtree.h>
#include <linux/miscdevice.h>
#include <linux/timer.h>
#include <linux/freezer.h>
#include <linux/delay.h>
#include <linux/math64.h>
//#include <vdso/time64.h>
//#include <linux/timer64.h>
#include <linux/time64.h>
#include <uapi/linux/time.h>
#include <linux/ax_hrtimer.h>
#include <linux/clk.h>
#include <linux/reset.h>

#include <linux/delay.h>
#include <linux/math64.h>
//#include <vdso/time64.h>
#include <uapi/linux/time.h>
#include <linux/io.h>
#include <linux/uaccess.h>
#include <linux/sched/signal.h>
#include <asm-generic/div64.h>

#define TIME64_MIN			(-TIME64_MAX - 1)
#define KTIME_MAX			((s64)~((u64)1 << 63))
#define KTIME_MIN			(-KTIME_MAX - 1)
#define KTIME_SEC_MAX			(KTIME_MAX / NSEC_PER_SEC)
#define KTIME_SEC_MIN			(KTIME_MIN / NSEC_PER_SEC)

#define APBT_MIN_PERIOD         4
#define APBT_MIN_DELTA_USEC     200
#define APBTMR_N_LOAD_COUNT     0x00
#define APBTMR_N_CURRENT_VALUE      0x04
#define APBTMR_N_CONTROL        0x08
#define APBTMR_N_EOI            0x0c
#define APBTMR_N_INT_STATUS     0x10

#define APBTMRS_INT_STATUS      0xa0
#define APBTMRS_EOI         0xa4
#define APBTMRS_RAW_INT_STATUS      0xa8
#define APBTMRS_COMP_VERSION        0xac

#define APBTMR_CONTROL_ENABLE       (1 << 0)
/* 1: periodic, 0:free running. */
#define APBTMR_CONTROL_MODE_PERIODIC    (1 << 1)
#define APBTMR_CONTROL_INT      (1 << 2)

#define AX_HRTIMER_IOC_MAGIC  'u'
#define AX_HRTIMER_USLEEP    _IOWR(AX_HRTIMER_IOC_MAGIC, 1, unsigned long*)
#define HZ_PER_USEC     24
#define RETRY -1
#define MIN_TIME_DELAY 10
#define TASK_AWAKENED  1
#define TASK_SLEEP  0


#define  AX_HRTIMER_NORESTART  0      /* Timer is not restarted */
#define  AX_HRTIMER_RESTART  1        /* Timer must be restarted */

struct axera_dw_apb_timer {
	void __iomem *base;
	int irq;
	void (*eoi) (void);
	void *arg;
	int timer_status;
	spinlock_t info_lock;
	raw_spinlock_t ax_hrtimer_lock;
	atomic_t spinlock_count;
	struct reset_control *preset;
	struct reset_control *reset;
	struct clk *pclk;
	struct clk *clk;
};

static struct axera_dw_apb_timer *dw_timer;
static struct rb_root ax_hrtimer_rbroot = RB_ROOT;

void ax_raw_spin_lock_irqsave(raw_spinlock_t *lock, unsigned long *flags)
{
	unsigned long tmp;
	raw_spin_lock_irqsave(lock,tmp);
	*flags = tmp;
	atomic_inc(&dw_timer->spinlock_count);
	if (atomic_read(&dw_timer->spinlock_count) > 1) {
	//	printk("error ax apb timer spinlock nesting\n");
	}
}
void ax_raw_spin_unlock_irqrestore(raw_spinlock_t *lock, unsigned long *flags)
{
	unsigned long tmp;
	tmp = *flags;
	raw_spin_unlock_irqrestore(lock, tmp);
	atomic_dec(&dw_timer->spinlock_count);
}

static inline s64 ax_ktime_us(void)
{
	return ktime_to_us(ktime_get());
}

struct ax_hrtimer *ax_hrtimer_rb_search(struct rb_root *root, int new)
{
	struct rb_node *node = root->rb_node;

	while (node) {
		struct ax_hrtimer *timer = container_of(node, struct ax_hrtimer, node);
		if (timer->delay > new)
			node = node->rb_left;
		else if (timer->delay < new)
			node = node->rb_right;
		else
			return timer;
	}
	return NULL;
}


static int ax_hrtimer_rb_insert(struct rb_root *root, struct ax_hrtimer *timer)
{

	struct rb_node **new = &(root->rb_node), *parent = NULL;

	/* Figure out where to put new node */
	while (*new) {
		struct ax_hrtimer *this = container_of(*new, struct ax_hrtimer, node);
		parent = *new;
		if (this->delay > timer->delay)
			new = &((*new)->rb_left);
		else if (this->delay < timer->delay)
			new = &((*new)->rb_right);
		else
			return -1;
	}

	/* Add new node and rebalance tree. */
	rb_link_node(&timer->node, parent, new);
	rb_insert_color(&timer->node, root);

	return 0;
}

static int ax_hrtimer_rb_erase(struct ax_hrtimer *timer)
{
	rb_erase(&timer->node, &ax_hrtimer_rbroot);
	return 0;
}

static void dw_apb_timer_disable(void)
{
	u32 ctrl = readl(dw_timer->base + APBTMR_N_CONTROL);
	ctrl |= APBTMR_CONTROL_INT;
	writel(ctrl, dw_timer->base + APBTMR_N_CONTROL);
}

void dw_apb_timer_timerpause(void)
{
	disable_irq(dw_timer->irq);
	dw_apb_timer_disable();
}

static void dw_apb_timer_eoi(void)
{
	readl_relaxed(dw_timer->base + APBTMR_N_EOI);
}

static int dw_apb_timer_start(unsigned long delta)
{
	u32 ctrl;
	/* Disable timer */
	ctrl = readl_relaxed(dw_timer->base + APBTMR_N_CONTROL);
	ctrl &= ~APBTMR_CONTROL_ENABLE;
	writel_relaxed(ctrl, dw_timer->base + APBTMR_N_CONTROL);
	/* write new count */
	writel_relaxed(delta, dw_timer->base + APBTMR_N_LOAD_COUNT);
	ctrl |= APBTMR_CONTROL_ENABLE;
	writel_relaxed(ctrl, dw_timer->base + APBTMR_N_CONTROL);
	/* enable, mask interrupt */
	ctrl &= ~APBTMR_CONTROL_MODE_PERIODIC;
	ctrl &= ~APBTMR_CONTROL_INT;
	ctrl |= APBTMR_CONTROL_ENABLE;
	writel(ctrl, dw_timer->base + APBTMR_N_CONTROL);
	smp_mb();
	return 0;
}

static void dw_apb_timer_end(void)
{
	/*
	 * start count down from 0xffff_ffff. this is done by toggling the
	 * enable bit then load initial load count to ~0.
	 */
	u32 ctrl = readl(dw_timer->base + APBTMR_N_CONTROL);
	ctrl &= ~APBTMR_CONTROL_ENABLE;
	writel(ctrl, dw_timer->base + APBTMR_N_CONTROL);
	smp_mb();
}

struct ax_hrtimer *ax_hrtimer_alloc(void)
{
	struct ax_hrtimer *timer;
	timer = kmalloc(sizeof(struct ax_hrtimer), GFP_ATOMIC);
	if (timer == NULL)
		return NULL;
	memset(timer, 0, sizeof(struct ax_hrtimer));
	return timer;
}
EXPORT_SYMBOL(ax_hrtimer_alloc);

static int ax_hrtimer_init(struct ax_hrtimer *timer)
{
	return ax_hrtimer_rb_insert(&ax_hrtimer_rbroot, timer);
}

static void ax_dw_apb_timer_start(struct ax_hrtimer *timer)
{
	unsigned long delay_us = timer->delay ? timer->delay : 1;

	dw_timer->arg = timer;
	dw_apb_timer_start(HZ_PER_USEC * delay_us);
}

static void ax_hrtimer_rearm_next_locked(s64 now)
{
	struct rb_node *node = rb_first(&ax_hrtimer_rbroot);
	struct ax_hrtimer *next_timer;
	unsigned long elapsed;

	if (!node) {
		dw_timer->arg = NULL;
		return;
	}

	next_timer = rb_entry(node, struct ax_hrtimer, node);
	elapsed = (now > next_timer->start_time) ?
		  (unsigned long)(now - next_timer->start_time) : 0;
	if (next_timer->expires > elapsed) {
		next_timer->delay = next_timer->expires - elapsed;
	} else {
		next_timer->start_time = now;
		next_timer->expires = 50;
		next_timer->delay = 50;
	}
	ax_dw_apb_timer_start(next_timer);
}

static void ax_hrtimer_enqueue_locked(struct ax_hrtimer *timer, s64 now)
{
	struct rb_node *node = rb_first(&ax_hrtimer_rbroot);
	struct ax_hrtimer *last_timer;
	unsigned long elapsed, remaining;

	timer->start_time = now;
	if (!node) {
		while (ax_hrtimer_init(timer) == RETRY)
			timer->delay += 1;
		ax_dw_apb_timer_start(timer);
		return;
	}

	last_timer = rb_entry(node, struct ax_hrtimer, node);
	elapsed = (now > last_timer->start_time) ?
		  (unsigned long)(now - last_timer->start_time) : 0;
	if (elapsed >= last_timer->expires) {
		while (ax_hrtimer_init(timer) == RETRY)
			timer->delay += 1;
		return;
	}

	remaining = last_timer->expires - elapsed;
	if (timer->expires >= remaining) {
		if (timer->expires == remaining)
			timer->delay += 1;
		while (ax_hrtimer_init(timer) == RETRY)
			timer->delay += 1;
		return;
	}

	dw_apb_timer_end();
	while (timer->delay > 1 && ax_hrtimer_init(timer) == RETRY)
		timer->delay -= 1;
	while (ax_hrtimer_init(timer) == RETRY)
		timer->delay += 1;
	ax_dw_apb_timer_start(timer);
}

static void ax_hrtimer_cancel_sleep(struct ax_hrtimer *timer)
{
	unsigned long flags;

	ax_raw_spin_lock_irqsave(&dw_timer->ax_hrtimer_lock, &flags);
	if (!atomic_read(&timer->timer_wake)) {
		bool was_active = (dw_timer->arg == timer);

		rb_erase(&timer->node, &ax_hrtimer_rbroot);
		timer->task = NULL;
		atomic_set(&timer->timer_wake, TASK_AWAKENED);
		if (was_active) {
			dw_apb_timer_end();
			ax_hrtimer_rearm_next_locked(ax_ktime_us());
		}
	}
	ax_raw_spin_unlock_irqrestore(&dw_timer->ax_hrtimer_lock, &flags);
}

void ax_hrtimer_destroy(struct ax_hrtimer *timer)
{
	if(IS_ERR_OR_NULL(timer)) {
		return;
	}
	kfree(timer);
}

EXPORT_SYMBOL(ax_hrtimer_destroy);


static long ax_hrtimer_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	unsigned long time_udelay = 0;
	void __user *argp = (void __user *)arg;

	if (copy_from_user(&time_udelay, argp, sizeof(time_udelay)))
		return -EFAULT;

	switch (cmd) {
	case AX_HRTIMER_USLEEP:
		return ax_usleep(time_udelay);
	default:
		return -EINVAL;
	}
}

long ax_usleep(unsigned long use)
{
	struct ax_hrtimer timer;
	unsigned long flags;

	if (!use)
		return 0;

	BUG_ON(in_interrupt());

	memset(&timer, 0, sizeof(timer));
	timer.task = current;
	timer.delay = use;
	timer.expires = use;
	atomic_set(&timer.timer_wake, TASK_SLEEP);

	ax_raw_spin_lock_irqsave(&dw_timer->ax_hrtimer_lock, &flags);
	ax_hrtimer_enqueue_locked(&timer, ax_ktime_us());
	ax_raw_spin_unlock_irqrestore(&dw_timer->ax_hrtimer_lock, &flags);

	for (;;) {
		set_current_state(TASK_INTERRUPTIBLE);
		if (atomic_read_acquire(&timer.timer_wake))
			break;
		if (signal_pending(current)) {
			ax_hrtimer_cancel_sleep(&timer);
			break;
		}
		freezable_schedule();
	}
	__set_current_state(TASK_RUNNING);

	return 0;
}

EXPORT_SYMBOL(ax_usleep);

int ax_hrtimer_start(struct ax_hrtimer *timer)
{
	unsigned long flags;

	if (IS_ERR_OR_NULL(timer))
		return -1;

	if (timer->expires != 0)
		timer->delay = timer->expires;
	else
		timer->expires = timer->delay;

	timer->task = NULL;
	if (timer->function != NULL && timer->task != NULL)
		return -1;

	ax_raw_spin_lock_irqsave(&dw_timer->ax_hrtimer_lock, &flags);
	ax_hrtimer_enqueue_locked(timer, ax_ktime_us());
	ax_raw_spin_unlock_irqrestore(&dw_timer->ax_hrtimer_lock, &flags);

	return 0;
}

EXPORT_SYMBOL(ax_hrtimer_start);

int ax_hrtimer_stop(struct ax_hrtimer *timer)
{
	unsigned long flags;
	struct ax_hrtimer *this_timer = NULL;
	struct rb_node *node;

	ax_raw_spin_lock_irqsave(&dw_timer->ax_hrtimer_lock, &flags);

	node = rb_first(&ax_hrtimer_rbroot);
	for (; node != NULL; ) {
		this_timer = rb_entry(node, struct ax_hrtimer, node);
		node = rb_next(node);
		if (this_timer == timer) {
			break;
		} else {
			this_timer = NULL;
		}
	}

	if (this_timer == NULL) {
		printk(KERN_ERR "ax_hrtimer_stop not found timer %d\n", __LINE__);
		ax_raw_spin_unlock_irqrestore(&dw_timer->ax_hrtimer_lock, &flags);
		return -1;
	}

	if (dw_timer->arg != timer) {
		rb_erase(&timer->node, &ax_hrtimer_rbroot);
	} else {
		dw_apb_timer_end();
		rb_erase(&timer->node, &ax_hrtimer_rbroot);
		ax_hrtimer_rearm_next_locked(ax_ktime_us());
	}
	ax_raw_spin_unlock_irqrestore(&dw_timer->ax_hrtimer_lock, &flags);
	return 0;
}

EXPORT_SYMBOL(ax_hrtimer_stop);



static const struct file_operations ax_hrtimer_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = ax_hrtimer_ioctl,
};

static struct miscdevice ax_hrtimer_miscdev = {
	.name = "ax_hrtimer",
	.minor = MISC_DYNAMIC_MINOR,
	.fops = &ax_hrtimer_fops,
};

static irqreturn_t dw_apb_timer_irq(int irq, void *data)
{
	struct rb_node *node;
	unsigned long flags;
	s64 now;
	struct ax_hrtimer *timer, *next_timer;
	unsigned long current_delay_us;
	struct task_struct *task = NULL;

	ax_raw_spin_lock_irqsave(&dw_timer->ax_hrtimer_lock, &flags);
	dw_apb_timer_end();
	if (dw_timer->eoi)
		dw_timer->eoi();

	timer = (struct ax_hrtimer *)dw_timer->arg;
	dw_timer->arg = NULL;
	if (!timer) {
		ax_raw_spin_unlock_irqrestore(&dw_timer->ax_hrtimer_lock, &flags);
		return IRQ_HANDLED;
	}

	now = ax_ktime_us();
	task = timer->task;
	if (task) {
		ax_hrtimer_rb_erase(timer);
		timer->task = NULL;
		/* Release guarantees timer fields are no longer touched once waiter observes timer_wake. */
		atomic_set_release(&timer->timer_wake, TASK_AWAKENED);
		wake_up_process(task);
	} else if (timer->function) {
		if (AX_HRTIMER_NORESTART == timer->function(timer->private)) {
			rb_erase(&timer->node, &ax_hrtimer_rbroot);
		} else {
			timer->delay = timer->expires;
			timer->task = NULL;
			timer->start_time = now;
		}
	}

	node = rb_first(&ax_hrtimer_rbroot);
	for (; node; ) {
		timer = rb_entry(node, struct ax_hrtimer, node);
		node = rb_next(node);
		current_delay_us = (now > timer->start_time) ?
				   (unsigned long)(now - timer->start_time) : 0;
		if (timer->expires > current_delay_us) {
			timer->delay = timer->expires - current_delay_us;
		} else {
			task = timer->task;
			if (task) {
				rb_erase(&timer->node, &ax_hrtimer_rbroot);
				timer->task = NULL;
				atomic_set_release(&timer->timer_wake, TASK_AWAKENED);
				wake_up_process(task);
			} else if (timer->function) {
				if (AX_HRTIMER_NORESTART == timer->function(timer->private)) {
					rb_erase(&timer->node, &ax_hrtimer_rbroot);
				} else {
					timer->delay = timer->expires;
					timer->task = NULL;
					timer->start_time = now;
				}
			}
		}
	}

	node = rb_first(&ax_hrtimer_rbroot);
	if (node != NULL) {
		next_timer = rb_entry(node, struct ax_hrtimer, node);
		ax_dw_apb_timer_start(next_timer);
	}
	ax_raw_spin_unlock_irqrestore(&dw_timer->ax_hrtimer_lock, &flags);
	return IRQ_HANDLED;
}

static int axera_dw_timer_probe(struct platform_device *pdev)
{
	int err;
	int ret;
	dw_timer = devm_kzalloc(&pdev->dev, sizeof(*dw_timer), GFP_KERNEL);
	if (!dw_timer)
		return -ENOMEM;

	dw_timer->base = devm_ioremap_resource(&pdev->dev, platform_get_resource(pdev, IORESOURCE_MEM, 0));
	if (IS_ERR(dw_timer->base))
		return PTR_ERR(dw_timer->base);

	dw_timer->irq = platform_get_irq(pdev, 0);
	if (dw_timer->irq < 0) {
		pr_err("failed to request timer irq\n");
		return dw_timer->irq;
	}
	dw_timer->eoi = dw_apb_timer_eoi;
	err = devm_request_irq(&pdev->dev, dw_timer->irq, dw_apb_timer_irq, IRQF_SHARED, KBUILD_MODNAME, dw_timer);
	if (err) {
		return -ENOMEM;
	}

	dw_timer->preset = devm_reset_control_get_optional(&pdev->dev, "preset");
	if (IS_ERR_OR_NULL(dw_timer->preset)) {
		pr_err("ax get global reset failed\n");
		return PTR_ERR(dw_timer->preset);
	}

	reset_control_deassert(dw_timer->preset);

	dw_timer->reset = devm_reset_control_get_optional(&pdev->dev, "reset");
	if (IS_ERR_OR_NULL(dw_timer->reset)) {
		pr_err("ax get reset failed\n");
		return PTR_ERR(dw_timer->reset);
	}

	reset_control_deassert(dw_timer->reset);

	dw_timer->pclk = devm_clk_get(&pdev->dev, "pclk");

	if (IS_ERR_OR_NULL(dw_timer->pclk)) {
		pr_err("ax get pclk fail\n");
		return PTR_ERR(dw_timer->pclk);
	}

	dw_timer->clk = devm_clk_get(&pdev->dev, "clk");

	if (IS_ERR_OR_NULL(dw_timer->clk)) {
		pr_err("ax get clk fail\n");
		return PTR_ERR(dw_timer->clk);
	}

	clk_prepare_enable(dw_timer->pclk);
	clk_prepare_enable(dw_timer->clk);
	clk_set_rate(dw_timer->clk, 24*SZ_1M);

	raw_spin_lock_init(&dw_timer->ax_hrtimer_lock);
	atomic_set(&dw_timer->spinlock_count,0);
	ret = misc_register(&ax_hrtimer_miscdev);
	if (ret) {
		printk(KERN_ERR "ax hrtimer cannot register misc device.\n");
		return ret;
	}

	return 0;
}

static int axera_dw_timer_remove(struct platform_device *pdev)
{
	misc_deregister(&ax_hrtimer_miscdev);
	return 0;
}

static int __maybe_unused axera_dw_timer_suspend(struct device *dev)
{
	struct ax_hrtimer *timer, *curr_timer;
	unsigned long flags;

	struct rb_node *node;
	ax_raw_spin_lock_irqsave(&dw_timer->ax_hrtimer_lock, &flags);
	timer = (struct ax_hrtimer *)dw_timer->arg;
	node = rb_first(&ax_hrtimer_rbroot);
	if (node != NULL) {
		curr_timer = rb_entry(node, struct ax_hrtimer, node);
		if (curr_timer == timer) {
			dw_apb_timer_end();
		}
	} else {

	}
	ax_raw_spin_unlock_irqrestore(&dw_timer->ax_hrtimer_lock, &flags);
	return 0;
}

static int __maybe_unused axera_dw_timer_resume(struct device *dev)
{
	struct ax_hrtimer *timer, *curr_timer;
	unsigned long flags;

	struct rb_node *node;
	ax_raw_spin_lock_irqsave(&dw_timer->ax_hrtimer_lock, &flags);

	timer = (struct ax_hrtimer *)dw_timer->arg;
	node = rb_first(&ax_hrtimer_rbroot);
	if (node != NULL) {
		curr_timer = rb_entry(node, struct ax_hrtimer, node);
		if (curr_timer == timer) {
			ax_dw_apb_timer_start(curr_timer);
		}
	} else {

	}

	ax_raw_spin_unlock_irqrestore(&dw_timer->ax_hrtimer_lock, &flags);
	return 0;
}

static SIMPLE_DEV_PM_OPS(axera_dw_timer_pm_ops, axera_dw_timer_suspend, axera_dw_timer_resume);

static const struct of_device_id ax_dw_timer_of_id_table[] = {
	{.compatible = "ax,hrtimer"},
	{}
};

MODULE_DEVICE_TABLE(of, axera_dw_timer_of_id_table);

static struct platform_driver ax_dw_timer_driver = {
	.probe = axera_dw_timer_probe,
	.remove = axera_dw_timer_remove,
	.driver = {
		   .name = KBUILD_MODNAME,
		   .of_match_table = ax_dw_timer_of_id_table,
		   .pm     = &axera_dw_timer_pm_ops,
		   },
};

module_platform_driver(ax_dw_timer_driver);
MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("ax hrtimer platform driver");
