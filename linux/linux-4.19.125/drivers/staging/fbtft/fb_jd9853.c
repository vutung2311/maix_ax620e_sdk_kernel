// SPDX-License-Identifier: GPL-2.0+
/*
 * FB driver for the JD9853 LCD Controller
 */
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/irq.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <video/mipi_display.h>
#include <linux/of_gpio.h>
#include <linux/platform_device.h>
#include <linux/interrupt.h>
#include <linux/wait.h>
#include <linux/sched.h>
#include <linux/gpio.h>
#include <linux/workqueue.h>
#include <linux/timer.h>
#include <linux/mm.h>
#include <asm/unaligned.h>

#include "fbtft.h"

#define DRVNAME "fb_jd9853"
#define JD9853_IPS_GAMMA ""
#define TIMER_INV_MS 5000
#define JD9853_MAX_DMA_CHUNK ((size_t)61440)

static int debug_on = 0;
module_param(debug_on, int, 0644);
MODULE_PARM_DESC(debug_on, "Debug mode 0=off other=on (default=off)");

static inline bool dbgon(void)
{
	return !(debug_on == 0);
}

struct jd9853_priv_data {
	struct device *dev;
	struct fbtft_par *par;
	struct mutex io_lock;
	struct mutex buf_lock;

	int gpio_te;
	int irq_te;
	bool te_enabled;
	bool te_irq_active;
	spinlock_t te_lock;
	atomic_t _pending_frame;

	struct workqueue_struct *te_wq;
	struct work_struct te_work;
	struct work_struct rst_work;
	struct timer_list te_timer;

	u8 *frame_buf;
	u8 *tx_buf;
	size_t frame_buf_size;

	atomic_t te_irq_count;
};

static void te_work_handler(struct work_struct *work);
static irqreturn_t jd9853_te_irq_handler(int irq, void *dev_id);
static void lcd_reset_handler(struct work_struct *work);
static void te_timer_handler(struct timer_list *t);
static int set_var(struct fbtft_par *par);
static void set_addr_win(struct fbtft_par *par, int xs, int ys, int xe, int ye);
static int jd9853_write_frame(struct fbtft_par *par, const u8 *src, size_t len);
static void jd9853_copy_swap_u16_pairs(u8 *dst, const u8 *src, size_t len);
static int write_vmem_te(struct fbtft_par *par, size_t offset, size_t len);
static void init_lcd(struct jd9853_priv_data *panel);

static void jd9853_te_irq_arm(struct jd9853_priv_data *panel)
{
	unsigned long flags;

	spin_lock_irqsave(&panel->te_lock, flags);
	if (panel->te_enabled && !panel->te_irq_active) {
		panel->te_irq_active = true;
		enable_irq(panel->irq_te);
	}
	spin_unlock_irqrestore(&panel->te_lock, flags);
}

static void jd9853_te_irq_disarm_in_isr(struct jd9853_priv_data *panel)
{
	unsigned long flags;

	spin_lock_irqsave(&panel->te_lock, flags);
	if (panel->te_irq_active) {
		panel->te_irq_active = false;
		disable_irq_nosync(panel->irq_te);
	}
	spin_unlock_irqrestore(&panel->te_lock, flags);
}

static inline bool panel_pending_frame(struct jd9853_priv_data *panel)
{
    return atomic_read(&panel->_pending_frame) == 1;
}

static int init_display(struct fbtft_par *par)
{
	struct device *spidev = &par->spi->dev;
    struct device_node *np = spidev->of_node;
	struct jd9853_priv_data* panel;
	int ret = -1;

	dev_info(spidev, "debug mode: %s", dbgon() ? "on" : "off");

	panel = kzalloc(sizeof(*panel), GFP_KERNEL);
	if (!panel) {
		dev_err(spidev, "Failed to kzalloc(struct jd9853_priv_data)");
		return -ENOMEM;
	}

	panel->dev = &par->spi->dev;
	panel->par = par;
	panel->gpio_te = -1;
	panel->irq_te = -1;
	panel->te_enabled = false;
	atomic_set(&panel->_pending_frame, 0);
	atomic_set(&panel->te_irq_count, 0);

	mutex_init(&panel->io_lock);
	mutex_init(&panel->buf_lock);
	spin_lock_init(&panel->te_lock);
	panel->te_irq_active = false;

	init_lcd(panel);
	
	if (np) {
        panel->gpio_te = of_get_named_gpio(np, "te-gpios", 0);
        if (panel->gpio_te < 0) {
            dev_warn(spidev, "No te-gpios defined in DT, skipping TE setup\n");
            panel->gpio_te = -1;
        } else {
			if (dbgon()) {
				dev_info(spidev, "Found TE gpio: %d\n", panel->gpio_te);
			}
        }
    }

	if (gpio_is_valid(panel->gpio_te)) {
		panel->irq_te = gpio_to_irq(panel->gpio_te);
		if (panel->irq_te < 0) {
			dev_err(spidev, "Failed to get IRQ from GPIO %d\n", panel->gpio_te);
			ret = panel->irq_te;
            goto err_free_panel;
		}

		panel->te_wq = alloc_workqueue("jd9853_te_wq", WQ_HIGHPRI | WQ_UNBOUND, 1);
        if (!panel->te_wq) {
            dev_err(spidev, "Failed to create workqueue\n");
            ret = -ENOMEM;
            goto err_free_panel;
        }

        INIT_WORK(&panel->te_work, te_work_handler);
		INIT_WORK(&panel->rst_work, lcd_reset_handler);
		timer_setup(&panel->te_timer, te_timer_handler, 0);

		panel->frame_buf_size = par->info->fix.smem_len;
		panel->frame_buf = kzalloc(panel->frame_buf_size, GFP_KERNEL);
		if (!panel->frame_buf) {
			dev_err(spidev, "Failed to allocate frame buffer\n");
			ret = -ENOMEM;
            goto err_destroy_wq;
		}
		if (dbgon()) {
			dev_info(spidev, "1: Alloc %ld bytes mem\n", panel->frame_buf_size);
		}
		panel->tx_buf = kzalloc(panel->frame_buf_size, GFP_KERNEL);
		if (!panel->tx_buf) {
			dev_err(spidev, "Failed to allocate frame buffer\n");
			ret = -ENOMEM;
            goto err_free_frame_buf;
		}
		if (dbgon()) {
			dev_info(spidev, "2: Alloc %ld bytes mem\n", panel->frame_buf_size);
		}

		/* Keep TE IRQ disabled at rest; write_vmem_te() enables it only when a frame is queued. */
		irq_set_status_flags(panel->irq_te, IRQ_NOAUTOEN);
		ret = request_irq(panel->irq_te, jd9853_te_irq_handler,
				  IRQF_TRIGGER_FALLING, "jd9853_te", par);
		
		if (ret) {
			dev_err(spidev, "Failed to request TE IRQ: %d\n", ret);
			goto err_free_tx_buf;
		}
	
		panel->te_enabled = true;
		if (dbgon()) {
			dev_info(spidev, "TE IRQ registered on GPIO %d (IRQ %d)\n",
						panel->gpio_te, panel->irq_te);
		}
	}
	dev_set_drvdata(spidev, panel);

	return 0;

err_free_tx_buf:
    kfree(panel->tx_buf);
err_free_frame_buf:	
    kfree(panel->frame_buf);
err_destroy_wq:
    destroy_workqueue(panel->te_wq);
err_free_panel:
    dev_set_drvdata(spidev, NULL);
    kfree(panel);
    return ret;
}

static void jd9853_unregister(struct fbtft_par *par)
{
	struct jd9853_priv_data *panel = dev_get_drvdata(&par->spi->dev);
	unsigned long flags;

	if (!panel)
		return;

	if (panel->te_enabled) {
		spin_lock_irqsave(&panel->te_lock, flags);
		panel->te_enabled = false;
		panel->te_irq_active = false;
		spin_unlock_irqrestore(&panel->te_lock, flags);

		del_timer_sync(&panel->te_timer);
		free_irq(panel->irq_te, par);
	}

	cancel_work_sync(&panel->te_work);
	cancel_work_sync(&panel->rst_work);

	if (panel->te_wq) {
		flush_workqueue(panel->te_wq);
		destroy_workqueue(panel->te_wq);
	}

	dev_set_drvdata(&par->spi->dev, NULL);
	kfree(panel->frame_buf);
	kfree(panel->tx_buf);
	kfree(panel);
}

static int set_var(struct fbtft_par *par)
{
#define MADCTL_MH	BIT(2)
#define MADCTL_BGR	BIT(3)
#define MADCTL_ML	BIT(4)
#define MADCTL_MV	BIT(5)
#define MADCTL_MX	BIT(6)
#define MADCTL_MY	BIT(7)

	struct device *dev = par->info->device;
	struct jd9853_priv_data *panel = dev_get_drvdata(&par->spi->dev);
	u8 madctl_par = 0;

	if (!panel) {
		dev_err(&par->spi->dev, "set_var(): panel is NULL\n");
		return -EINVAL;
	}

	if (par->bgr) {
		if (dbgon()) {
			dev_info(dev, "use BGR");
		}
		madctl_par |= MADCTL_BGR;
	} else {
		if (dbgon()) {
			dev_info(dev, "use RGB");
		}
	}
		
	switch (par->info->var.rotate) {
	case 0:
		break;
	case 90:
		madctl_par |= (MADCTL_MV | MADCTL_MY);
		break;
	case 180:
		madctl_par |= (MADCTL_MX | MADCTL_MY);
		break;
	case 270:
		madctl_par |= (MADCTL_MV | MADCTL_MX);
		break;
	default:
		return -EINVAL;
	}
	mutex_lock(&panel->io_lock);
	write_reg(par, 0x36, madctl_par);
	mutex_unlock(&panel->io_lock);

	if (dbgon()) {
		dev_dbg(dev, "madctl: 0x%02x", madctl_par);
	}
	return 0;
}

static int set_gamma(struct fbtft_par *par, u32 *curves)
{
	(void)par;
	(void)curves;
	return 0;
}

static int blank(struct fbtft_par *par, bool on)
{
	struct jd9853_priv_data *panel = dev_get_drvdata(&par->spi->dev);
	if (!panel) {
		dev_err(&par->spi->dev, "blank(): panel is NULL\n");
		return -EINVAL;
	}
	
	mutex_lock(&panel->io_lock);
	write_reg(par, MIPI_DCS_SET_DISPLAY_ON);
	mutex_unlock(&panel->io_lock);
	return 0;
}

static void set_addr_win(struct fbtft_par *par, int xs, int ys, int xe, int ye)
{
	struct jd9853_priv_data *panel = dev_get_drvdata(&par->spi->dev);
	if (!panel) {
		dev_err(&par->spi->dev, "set_addr_win(): panel is NULL\n");
		return;
	}

	mutex_lock(&panel->io_lock);
    switch (par->info->var.rotate) {
	case 0:
        write_reg(par, 0x2a, 0x00, 0x22, 0x00, 0xcd);
        write_reg(par, 0x2b, 0x00, 0x00, 0x01, 0x3f);
		break;
	case 90:
		write_reg(par, 0x2b, 0x00, 0x22, 0x00, 0xcd);
        write_reg(par, 0x2a, 0x00, 0x00, 0x01, 0x3f);
		break;
	case 180:
		write_reg(par, 0x2a, 0x00, 0x22, 0x00, 0xcd);
        write_reg(par, 0x2b, 0x00, 0x00, 0x01, 0x3f);
		break;
	case 270:
		write_reg(par, 0x2b, 0x00, 0x22, 0x00, 0xcd);
        write_reg(par, 0x2a, 0x00, 0x00, 0x01, 0x3f);
		break;
	default:
		return;
	}

    write_reg(par, 0x35, 0x00);
    write_reg(par, 0x2c);
	mutex_unlock(&panel->io_lock);
}

static int jd9853_write_frame(struct fbtft_par *par, const u8 *src, size_t len)
{
	size_t remain = len;
	size_t chunk;
	int ret = 0;

	if (par->gpio.dc != -1)
		gpio_set_value(par->gpio.dc, 1);

	if (!par->txbuf.buf || !par->txbuf.len)
		return par->fbtftops.write(par, (void *)src, len);

	if (par->startbyte) {
		size_t max_payload = par->txbuf.len - 1;
		u8 *tx = par->txbuf.buf;

		tx[0] = par->startbyte | 0x2;
		while (remain) {
			chunk = min(max_payload, remain);
			memcpy(tx + 1, src, chunk);
			ret = par->fbtftops.write(par, tx, 1 + chunk);
			if (ret < 0)
				return ret;
			src += chunk;
			remain -= chunk;
		}
		return ret;
	}

	/*
	 * Stream linear-mapped frame buffers in 60 KiB (< 64 KiB max_seg_size)
	 * single-SG chunks to cut SPI DMA IRQs per frame from 27 down to 2.
	 */
	chunk = virt_addr_valid(src) ? JD9853_MAX_DMA_CHUNK : par->txbuf.len;
	while (remain) {
		size_t to_send = min(chunk, remain);

		ret = par->fbtftops.write(par, (void *)src, to_send);
		if (ret < 0)
			return ret;
		src += to_send;
		remain -= to_send;
	}

	return ret;
}

/*
 * Fold 32-bit word byte reversal [b0,b1,b2,b3]->[b3,b2,b1,b0] and big-endian
 * RGB565 conversion [b3,b2]->[b2,b3], [b1,b0]->[b0,b1] into a single ror32(16).
 */
static void jd9853_copy_swap_u16_pairs(u8 *dst, const u8 *src, size_t len)
{
	size_t i;

	for (i = 0; i + 3 < len; i += 4) {
		u32 w = get_unaligned((const u32 *)(src + i));

		put_unaligned(ror32(w, 16), (u32 *)(dst + i));
	}
	if (i + 1 < len) {
		u16 h = get_unaligned((const u16 *)(src + i));

		dst[i] = h >> 8;
		dst[i + 1] = h & 0xff;
	}
}

static int write_vmem_te(struct fbtft_par *par, size_t offset, size_t len)
{
	struct jd9853_priv_data *panel = dev_get_drvdata(&par->spi->dev);

	if (!panel || !panel->te_enabled)
		return fbtft_write_vmem16_bus8(par, offset, len);

	if (dbgon())
		dev_info(&par->spi->dev, "TE IRQ count = %d\n",
			 atomic_read(&panel->te_irq_count));

	mutex_lock(&panel->buf_lock);
	jd9853_copy_swap_u16_pairs(panel->frame_buf, par->info->screen_base,
				   panel->frame_buf_size);
	atomic_set(&panel->_pending_frame, 1);
	mod_timer(&panel->te_timer, jiffies + msecs_to_jiffies(TIMER_INV_MS));
	mutex_unlock(&panel->buf_lock);

	jd9853_te_irq_arm(panel);

	return 0;
}

static void init_lcd(struct jd9853_priv_data* panel)
{
	struct fbtft_par *par;
	int i = 0;

	if (panel == NULL) {
		return;
	}
	par = panel->par;

	mutex_lock(&panel->io_lock);
	for (i = 0; i < 2; ++i) {
		msleep(100);

		par->fbtftops.reset(par);
		msleep(50);

		write_reg(par, 0xDF, 0x98, 0x53);
		write_reg(par, 0xB2, 0x23);
		write_reg(par, 0xB7, 0x00, 0x47, 0x00, 0x6F);
		write_reg(par, 0xBB, 0x1C, 0x1A, 0x55, 0x73, 0x63, 0xF0);
		write_reg(par, 0xC0, 0x44, 0xA4);

		write_reg(par, 0xC1, 0x12);
		write_reg(par, 0xC3, 0x7D, 0x07, 0x14, 0x06, 0xCF, 0x71, 0x72, 0x77);
		write_reg(par, 0xC4, 0x00, 0x00, 0xA0, 0x79, 0x0B, 0x0A, 0x16, 0x79, 0x0B, 0x0A, 0x16, 0x82);
		write_reg(par, 0xC8, 0x3F, 0x32, 0x29, 0x29, 0x27, 0x2B, 0x27, 0x28, 0x28, 0x26, 0x25, 0x17, 0x12, 0x0D, 0x04, 0x00, 0x3F, 0x32, 0x29, 0x29, 0x27, 0x2B, 0x27, 0x28, 0x28, 0x26, 0x25, 0x17, 0x12, 0x0D, 0x04, 0x00);
		write_reg(par, 0xD0, 0x04, 0x06, 0x6B, 0x0F, 0x00);

		write_reg(par, 0xD7, 0x00, 0x30);
		write_reg(par, 0xE6, 0x14);
		write_reg(par, 0xDE, 0x01);
		write_reg(par, 0xB7, 0x03, 0x13, 0xEF, 0x35, 0x35);
		write_reg(par, 0xC1, 0x14, 0x15, 0xC0);

		write_reg(par, 0xC2, 0x06, 0x3A);
		write_reg(par, 0xC4, 0x72, 0x12);
		write_reg(par, 0xBE, 0x00);
		write_reg(par, 0xDE, 0x02);
		write_reg(par, 0xE5, 0x00, 0x02, 0x00);

		write_reg(par, 0xE5, 0x01, 0x02, 0x00);
		write_reg(par, 0xDE, 0x00);
		write_reg(par, 0x34);
		write_reg(par, 0x44, 0x00, 0x00);
		write_reg(par, 0x35, 0x00);

		write_reg(par, 0x44, 0x00, 0x00);
		
		write_reg(par, 0x3A, 0x55);	// 16bit 565

		mutex_unlock(&panel->io_lock);
		set_var(par);
		set_addr_win(par,0,0,0,0);
		mutex_lock(&panel->io_lock);
		write_reg(par, 0x11);

		msleep(120);

		write_reg(par, 0xDE, 0x02);
		write_reg(par, 0xE5, 0x00, 0x02, 0x00);
		write_reg(par, 0xDE, 0x00);
		write_reg(par, 0x29);

		msleep(10);
	}
	mutex_unlock(&panel->io_lock);
}

static irqreturn_t jd9853_te_irq_handler(int irq, void *dev_id)
{
	struct fbtft_par *par = dev_id;
	struct jd9853_priv_data *panel;

	if (!par)
		return IRQ_NONE;

	panel = dev_get_drvdata(&par->spi->dev);
	if (!panel || !panel->te_enabled)
		return IRQ_NONE;

	atomic_inc(&panel->te_irq_count);
	jd9853_te_irq_disarm_in_isr(panel);

	if (panel_pending_frame(panel) && !work_pending(&panel->te_work))
		queue_work(panel->te_wq, &panel->te_work);

	return IRQ_HANDLED;
}

static void te_work_handler(struct work_struct *work)
{
	struct jd9853_priv_data *panel = container_of(work, struct jd9853_priv_data, te_work);
	struct fbtft_par *par = panel ? panel->par : NULL;

	if (!panel || !par)
		return;

	mutex_lock(&panel->buf_lock);
	if (!atomic_xchg(&panel->_pending_frame, 0)) {
		mutex_unlock(&panel->buf_lock);
		if (dbgon())
			dev_warn(panel->dev, "(!panel->_pending_frame) == true\n");
		return;
	}
	swap(panel->frame_buf, panel->tx_buf);
	del_timer(&panel->te_timer);
	mutex_unlock(&panel->buf_lock);

	mutex_lock(&panel->io_lock);
	jd9853_write_frame(par, panel->tx_buf, panel->frame_buf_size);
	mutex_unlock(&panel->io_lock);

	if (dbgon())
		dev_info(panel->dev, "TE triggered frame write done\n");
}

static void lcd_reset_handler(struct work_struct *work)
{
	struct jd9853_priv_data *panel = container_of(work, struct jd9853_priv_data, rst_work);
	struct fbtft_par *par = panel ? panel->par : NULL;

	if (!panel || !par)
		return;

	init_lcd(panel);

	if (panel->te_enabled && panel_pending_frame(panel)) {
		jd9853_te_irq_arm(panel);
		mod_timer(&panel->te_timer, jiffies + msecs_to_jiffies(TIMER_INV_MS));
	}

	if (dbgon())
		dev_info(panel->dev, "LCD reset finish\n");
}

static void te_timer_handler(struct timer_list *t)
{
	struct jd9853_priv_data *panel = container_of(t, struct jd9853_priv_data, te_timer);

	if (!panel || !panel->te_enabled)
		return;

	if (panel_pending_frame(panel) && !work_pending(&panel->rst_work))
		queue_work(panel->te_wq, &panel->rst_work);
}

static struct fbtft_display display = {
	.regwidth = 8,
	.width = 172,
	.height = 320,
	.gamma_num = 0,
	.gamma_len = 0,
	.gamma = JD9853_IPS_GAMMA,
	.fbtftops = {
		.init_display = init_display,
		.set_var = set_var,
		.set_gamma = set_gamma,
		.blank = blank,
        .set_addr_win = set_addr_win,
		.write_vmem = write_vmem_te,
		.unregister_backlight = jd9853_unregister,
	},
};

FBTFT_REGISTER_DRIVER(DRVNAME, "jadard,jd9853", &display);

MODULE_ALIAS("spi:" DRVNAME);
MODULE_ALIAS("platform:" DRVNAME);
MODULE_ALIAS("spi:jd9853");
MODULE_ALIAS("platform:jd9853");

MODULE_DESCRIPTION("FB driver for the JD9853 LCD Controller");
MODULE_AUTHOR("iawak9lkm");
MODULE_VERSION("0.0.3");
MODULE_LICENSE("GPL");
