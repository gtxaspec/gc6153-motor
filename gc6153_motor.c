// SPDX-License-Identifier: GPL-2.0
/*
 * GC6153 pan/tilt stepper + IR-cut driver (I2C), as used on Veepai/okam
 * T23N cameras. Exposes the /dev/motor ioctl ABI of the SDK motor modules so
 * thingino-motors needs no changes, and /dev/gc6153_ir_cut for the ircut
 * script. Register map recovered from the vendor motor_iic.ko; see REGMAP.md.
 *
 * Does not bind through the I2C client model: like the vendor module it talks
 * to the adapter directly, which works unchanged on 3.10 and 7.x.
 */
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/fs.h>
#include <linux/i2c.h>
#include <linux/delay.h>
#include <linux/mutex.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/slab.h>

static int i2c_bus = 2;
module_param(i2c_bus, int, 0444);
MODULE_PARM_DESC(i2c_bus, "SoC I2C adapter number (T23 board: I2C2, PB20/PB21)");

static int i2c_addr = 0x10;
module_param(i2c_addr, int, 0444);
MODULE_PARM_DESC(i2c_addr, "7-bit chip address");

static int hmaxstep = 7700;
module_param(hmaxstep, int, 0644);
MODULE_PARM_DESC(hmaxstep, "Pan travel in steps");

static int vmaxstep = 1200;
module_param(vmaxstep, int, 0644);
MODULE_PARM_DESC(vmaxstep, "Tilt travel in steps");

/* names match the SPI motor driver, which thingino's S59motor feeds them to */
static int invert_x;
module_param(invert_x, int, 0644);
MODULE_PARM_DESC(invert_x, "1 = invert pan direction");

static int invert_y;
module_param(invert_y, int, 0644);
MODULE_PARM_DESC(invert_y, "1 = invert tilt direction");

static int torque;
module_param(torque, int, 0644);
MODULE_PARM_DESC(torque, "Drive current: 0 high (0x7f), 1 medium (0x60), 2 low (0x40)");

static int poll_ms = 100;
module_param(poll_ms, int, 0644);
MODULE_PARM_DESC(poll_ms, "Position poll period used to detect the end of a move");

/* Accepted for motors-daemon compatibility; moves are never pre-clamped
 * because the daemon homes by driving into the end stops. */
static int nolimits;
module_param(nolimits, int, 0644);
static int debug;
module_param(debug, int, 0644);

static int ircut_day = 1;
module_param(ircut_day, int, 0644);
MODULE_PARM_DESC(ircut_day, "0x16 value that drives the IR-cut to day (UNVERIFIED on silicon)");

static int ircut_night = 2;
module_param(ircut_night, int, 0644);
MODULE_PARM_DESC(ircut_night, "0x16 value that drives the IR-cut to night (UNVERIFIED on silicon)");

static int ircut_pulse_ms = 200;
module_param(ircut_pulse_ms, int, 0644);

static int ircut_release = 1;
module_param(ircut_release, int, 0644);
MODULE_PARM_DESC(ircut_release, "Send the vendor's trailing 0x16=3 pulse after the main pulse");

/* ioctl ABI shared with the SDK motor modules */
#define MOTOR_STOP		0x1
#define MOTOR_RESET		0x2
#define MOTOR_MOVE		0x3
#define MOTOR_GET_STATUS	0x4
#define MOTOR_SPEED		0x5
#define MOTOR_GOBACK		0x6
#define MOTOR_CRUISE		0x7
#define MOTOR_SPEED_AXIS	0x8

#define MOTOR_MAX_SPEED		2000
#define MOTOR_DEF_SPEED		900
#define MOTOR_MIN_SPEED		1

struct motor_message {
	int x;
	int y;
	int status;		/* 0 stopped, 1 running */
	int speed;
	unsigned int x_max_steps;
	unsigned int y_max_steps;
};

struct motors_steps {
	int x;
	int y;
};

struct motor_reset_data {
	unsigned int x_max_steps;
	unsigned int y_max_steps;
	unsigned int x_cur_step;
	unsigned int y_cur_step;
};

struct motor_axis_speed {
	int x_speed;
	int y_speed;
};

/* chip registers */
#define REG_BANK_Y		0x00
#define REG_BANK_X		0x09
#define BANK_CURRENT		1
#define BANK_MODE		6
#define BANK_PORT_HI		7
#define BANK_PORT_LO		8
#define MODE_RUN		2
#define MODE_STOP		7
#define PORT_FIRST		0x08
#define PORT_CCW		0x04

#define REG_IRCUT_CUR		0x15
#define REG_IRCUT_STATE		0x16
#define REG_POS_Y_HI		0x18
#define REG_POS_X_HI		0x1a

#define MIN_MOVE		10	/* the chip table rejects shorter runs */

enum { AX_PAN, AX_TILT, NAXES };

struct axis {
	u8 bank;
	u8 pos_reg;
	int pos;		/* thingino frame, 0..max */
	int maxpos;
	bool busy;
	int sign;		/* +1 / -1 of the running move */
	int steps;
	int speed;
	u16 last_raw;
	int stable;
	int chip_dir;		/* last direction code sent (1 or 2) */
	u16 prev_cnt;		/* vendor phase_clear state */
	int cnt_dir;
};

struct gc6153 {
	struct i2c_adapter *adap;
	struct mutex lock;		/* axes + chip table writes */
	struct mutex i2c_lock;
	struct delayed_work poll;
	wait_queue_head_t idle_wq;
	struct axis ax[NAXES];
	int speed;
	bool opened;
	struct miscdevice motor_misc;
	struct miscdevice ir_misc;
	int ir_state;
	struct mutex ir_lock;
};

static struct gc6153 *g;

static int gc_write(u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	struct i2c_msg m = { .addr = i2c_addr, .flags = 0, .len = 2, .buf = buf };
	int ret;

	mutex_lock(&g->i2c_lock);
	ret = i2c_transfer(g->adap, &m, 1);
	mutex_unlock(&g->i2c_lock);
	return ret == 1 ? 0 : (ret < 0 ? ret : -EIO);
}

static int gc_read(u8 reg, u8 *val)
{
	struct i2c_msg m[2] = {
		{ .addr = i2c_addr, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = i2c_addr, .flags = I2C_M_RD, .len = 1, .buf = val },
	};
	int ret;

	mutex_lock(&g->i2c_lock);
	ret = i2c_transfer(g->adap, m, 2);
	mutex_unlock(&g->i2c_lock);
	return ret == 2 ? 0 : (ret < 0 ? ret : -EIO);
}

/* 16-bit counter, high byte first; the vendor shifts it left by one */
static int axis_read_count(struct axis *a, u16 *out)
{
	u8 hi, lo;
	int ret = gc_read(a->pos_reg, &hi);

	if (ret)
		return ret;
	udelay(10);
	ret = gc_read(a->pos_reg + 1, &lo);
	if (ret)
		return ret;
	*out = (((u16)hi << 8) | lo) << 1;
	return 0;
}

/* Rise of the counter since the last read in the same direction. */
static u16 axis_count_delta(struct axis *a, u16 raw)
{
	u16 d;

	if (a->cnt_dir != a->chip_dir) {
		a->cnt_dir = a->chip_dir;
		a->prev_cnt = raw;
		return raw;
	}
	d = raw > a->prev_cnt ? raw - a->prev_cnt : 0;
	if (raw > a->prev_cnt)
		a->prev_cnt = raw;
	return d;
}

static int gc_word(struct axis *a, u8 hi, u8 lo)
{
	int ret = gc_write(a->bank + BANK_PORT_HI, hi);

	if (ret)
		return ret;
	return gc_write(a->bank + BANK_PORT_LO, lo);
}

static u8 torque_current(void)
{
	return torque == 2 ? 0x40 : torque == 1 ? 0x60 : 0x7f;
}

static int axis_halt(struct axis *a)
{
	static const u8 ramp[] = { 0x44, 0xd8, 0x90, 0x60, 0x40, 0, 0, 0 };
	u8 dir = a->chip_dir == 2 ? PORT_CCW : 0;
	int i, ret;

	ret = gc_write(a->bank + BANK_MODE, MODE_STOP);
	if (!ret)
		ret = gc_write(a->bank + BANK_CURRENT, 0);
	for (i = 0; !ret && i < ARRAY_SIZE(ramp); i++)
		ret = gc_word(a, dir | (i == 0 ? 0x09 : 0), ramp[i]);
	return ret;
}

/* Program one run: 5 ramp periods, a group count and a remainder. */
static int axis_start(struct axis *a, int code, int n, int speed)
{
	int mult = 1 + (MOTOR_MAX_SPEED - speed) * 9 / (MOTOR_MAX_SPEED - 1);
	int s4, s2, s1, i, ret;
	u8 dir = code == 2 ? PORT_CCW : 0;
	u16 w[6];

	if (n <= 256) {
		s4 = n >> 3;
		s2 = 0;
	} else {
		s4 = 32;
		s2 = n - 256;
	}
	/* as coded by the vendor: a remainder above 4 adds 8 groups */
	if ((n & 7) > 4)
		s4 += 8;

	s1 = 30 * mult + 220;
	w[0] = s1;
	w[1] = s1 * 9 / 10;
	w[2] = s1 * 8 / 10;
	w[3] = s1 * 6 / 10;
	w[4] = s1 * 5 / 10;
	w[5] = s4;

	a->chip_dir = code;
	ret = gc_write(a->bank + BANK_MODE, MODE_RUN);
	if (!ret)
		ret = gc_write(a->bank + BANK_CURRENT, torque_current());
	for (i = 0; !ret && i < 6; i++) {
		u8 hi = dir | ((w[i] >> 8) & 3);
		u8 lo = w[i] & 0xff;

		if (i == 0) {
			hi |= PORT_FIRST;
			lo &= 0xfe;
		}
		ret = gc_word(a, hi, lo);
		udelay(10);
	}
	if (!ret)
		ret = gc_word(a, (s2 >> 8) & 3, s2 & 0xff);
	udelay(10);
	if (!ret)
		ret = gc_word(a, dir, (s2 >> 10) & 0xff);
	udelay(10);
	return ret;
}

static int axis_dir_code(int axis, int sign)
{
	int invert = axis == AX_PAN ? invert_x : invert_y;

	/* increasing position is code 2 (counter-clockwise bit) by default */
	return ((sign > 0) ^ !!invert) ? 2 : 1;
}

static int clamp_pos(struct axis *a, int v)
{
	if (v < 0)
		return 0;
	if (v > a->maxpos)
		return a->maxpos;
	return v;
}

static bool any_busy(void)
{
	return g->ax[AX_PAN].busy || g->ax[AX_TILT].busy;
}

static void sync_limits(void)
{
	g->ax[AX_PAN].maxpos = hmaxstep;
	g->ax[AX_TILT].maxpos = vmaxstep;
}

/* lock held. @natural: the run ended by itself, trust the commanded count. */
static void axis_finish(struct axis *a, bool natural)
{
	int moved = a->steps;

	if (!natural) {
		u16 raw;

		if (!axis_read_count(a, &raw))
			moved = min_t(int, axis_count_delta(a, raw), a->steps);
		else
			moved = 0;
	}
	axis_halt(a);
	a->pos = clamp_pos(a, a->pos + a->sign * moved);
	a->busy = false;
	a->last_raw = 0xffff;
	a->stable = 0;
}

static void poll_fn(struct work_struct *w)
{
	int i;

	mutex_lock(&g->lock);
	for (i = 0; i < NAXES; i++) {
		struct axis *a = &g->ax[i];
		u16 raw;

		if (!a->busy)
			continue;
		if (axis_read_count(a, &raw)) {
			axis_finish(a, false);
			continue;
		}
		if (raw != a->last_raw) {
			a->last_raw = raw;
			a->stable = 0;
		} else if (++a->stable >= 2) {
			axis_finish(a, true);
		}
	}
	if (any_busy())
		schedule_delayed_work(&g->poll, msecs_to_jiffies(poll_ms));
	else
		wake_up_all(&g->idle_wq);
	mutex_unlock(&g->lock);
}

/* lock held */
static int axis_move(int idx, int delta)
{
	struct axis *a = &g->ax[idx];
	int n = abs(delta), ret;

	if (n < MIN_MOVE)
		return 0;
	if (n > a->maxpos)
		n = a->maxpos;
	if (a->busy)
		axis_finish(a, false);

	a->sign = delta > 0 ? 1 : -1;
	a->steps = n;
	a->last_raw = 0xffff;
	a->stable = 0;
	ret = axis_start(a, axis_dir_code(idx, a->sign), n,
			 a->speed ? a->speed : g->speed);
	if (ret) {
		axis_halt(a);
		return ret;
	}
	a->busy = true;
	return 0;
}

static long do_move(int dx, int dy)
{
	long ret = 0;

	mutex_lock(&g->lock);
	sync_limits();
	if (dx)
		ret = axis_move(AX_PAN, dx);
	if (!ret && dy)
		ret = axis_move(AX_TILT, dy);
	if (any_busy())
		mod_delayed_work(system_wq, &g->poll,
				 msecs_to_jiffies(poll_ms));
	mutex_unlock(&g->lock);
	return ret;
}

static void do_stop(void)
{
	int i;

	mutex_lock(&g->lock);
	for (i = 0; i < NAXES; i++)
		if (g->ax[i].busy)
			axis_finish(&g->ax[i], false);
	wake_up_all(&g->idle_wq);
	mutex_unlock(&g->lock);
}

static long wait_idle(unsigned int timeout_ms)
{
	long r = wait_event_interruptible_timeout(g->idle_wq, !any_busy(),
						  msecs_to_jiffies(timeout_ms));

	if (r == 0)
		return -ETIMEDOUT;
	return r < 0 ? r : 0;
}

static long do_goback(void)
{
	return do_move(g->ax[AX_PAN].maxpos / 2 - g->ax[AX_PAN].pos,
		       g->ax[AX_TILT].maxpos / 2 - g->ax[AX_TILT].pos);
}

static long do_reset(struct motor_reset_data *r)
{
	long ret;

	if (r->x_max_steps && r->y_max_steps &&
	    r->x_cur_step <= r->x_max_steps && r->y_cur_step <= r->y_max_steps) {
		mutex_lock(&g->lock);
		hmaxstep = r->x_max_steps;
		vmaxstep = r->y_max_steps;
		sync_limits();
		g->ax[AX_PAN].pos = r->x_cur_step;
		g->ax[AX_TILT].pos = r->y_cur_step;
		mutex_unlock(&g->lock);
	} else {
		/* drive both axes into the low end stop, then call it zero */
		mutex_lock(&g->lock);
		sync_limits();
		mutex_unlock(&g->lock);
		ret = do_move(-g->ax[AX_PAN].maxpos, -g->ax[AX_TILT].maxpos);
		if (!ret)
			ret = wait_idle(60000);
		if (ret)
			return ret;
		mutex_lock(&g->lock);
		g->ax[AX_PAN].pos = 0;
		g->ax[AX_TILT].pos = 0;
		mutex_unlock(&g->lock);
	}
	ret = do_goback();
	if (!ret)
		ret = wait_idle(60000);
	if (ret)
		return ret;
	r->x_max_steps = g->ax[AX_PAN].maxpos;
	r->y_max_steps = g->ax[AX_TILT].maxpos;
	r->x_cur_step = g->ax[AX_PAN].pos;
	r->y_cur_step = g->ax[AX_TILT].pos;
	return 0;
}

static int clamp_speed(int s)
{
	return clamp(s, MOTOR_MIN_SPEED, MOTOR_MAX_SPEED);
}

static long motor_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	void __user *u = (void __user *)arg;
	long ret = 0;

	switch (cmd) {
	case MOTOR_STOP:
		do_stop();
		break;
	case MOTOR_RESET: {
		struct motor_reset_data r;

		if (!arg)
			return -EPERM;
		if (copy_from_user(&r, u, sizeof(r)))
			return -EFAULT;
		ret = do_reset(&r);
		if (!ret && copy_to_user(u, &r, sizeof(r)))
			return -EFAULT;
		break;
	}
	case MOTOR_MOVE: {
		struct motors_steps s;

		if (copy_from_user(&s, u, sizeof(s)))
			return -EFAULT;
		ret = do_move(s.x, s.y);
		break;
	}
	case MOTOR_GET_STATUS: {
		struct motor_message m;

		mutex_lock(&g->lock);
		sync_limits();
		m.x = g->ax[AX_PAN].pos;
		m.y = g->ax[AX_TILT].pos;
		m.status = any_busy();
		m.speed = g->speed;
		m.x_max_steps = g->ax[AX_PAN].maxpos;
		m.y_max_steps = g->ax[AX_TILT].maxpos;
		mutex_unlock(&g->lock);
		if (copy_to_user(u, &m, sizeof(m)))
			return -EFAULT;
		break;
	}
	case MOTOR_SPEED: {
		int s;

		if (get_user(s, (int __user *)u))
			return -EFAULT;
		mutex_lock(&g->lock);
		g->speed = clamp_speed(s);
		g->ax[AX_PAN].speed = g->ax[AX_TILT].speed = 0;
		mutex_unlock(&g->lock);
		break;
	}
	case MOTOR_SPEED_AXIS: {
		struct motor_axis_speed s;

		if (copy_from_user(&s, u, sizeof(s)))
			return -EFAULT;
		mutex_lock(&g->lock);
		g->ax[AX_PAN].speed = clamp_speed(s.x_speed);
		g->ax[AX_TILT].speed = clamp_speed(s.y_speed);
		mutex_unlock(&g->lock);
		break;
	}
	case MOTOR_GOBACK:
		ret = do_goback();
		break;
	default:
		return -EINVAL;
	}
	return ret;
}

static int motor_open(struct inode *i, struct file *f)
{
	int ret = 0;

	mutex_lock(&g->lock);
	if (g->opened)
		ret = -EBUSY;
	else
		g->opened = true;
	mutex_unlock(&g->lock);
	return ret;
}

static int motor_release(struct inode *i, struct file *f)
{
	do_stop();
	mutex_lock(&g->lock);
	g->opened = false;
	mutex_unlock(&g->lock);
	return 0;
}

static const struct file_operations motor_fops = {
	.owner = THIS_MODULE,
	.open = motor_open,
	.release = motor_release,
	.unlocked_ioctl = motor_ioctl,
};

/* IR-cut: "1" = day (filter in), "0" = night (filter out), as ircut script */
static int ircut_pulse(int val)
{
	int ret = gc_write(REG_IRCUT_CUR, 0x7f);

	if (!ret)
		ret = gc_write(REG_IRCUT_STATE, val);
	if (!ret) {
		msleep(ircut_pulse_ms);
		ret = gc_write(REG_IRCUT_STATE, 0);
	}
	return ret;
}

static int ircut_set(int day)
{
	int ret;

	mutex_lock(&g->ir_lock);
	ret = ircut_pulse(day ? ircut_day : ircut_night);
	if (!ret && ircut_release) {
		msleep(500);
		ret = ircut_pulse(3);
	}
	if (!ret)
		g->ir_state = day;
	mutex_unlock(&g->ir_lock);
	return ret;
}

static ssize_t ir_write(struct file *f, const char __user *ubuf, size_t len,
			loff_t *off)
{
	char c;
	int ret;

	if (!len)
		return 0;
	if (get_user(c, ubuf))
		return -EFAULT;
	if (c != '0' && c != '1')
		return -EINVAL;
	ret = ircut_set(c == '1');
	return ret ? ret : len;
}

static ssize_t ir_read(struct file *f, char __user *ubuf, size_t len,
		       loff_t *off)
{
	char c[2] = { g->ir_state < 0 ? '?' : '0' + g->ir_state, '\n' };

	if (*off >= 2)
		return 0;
	if (copy_to_user(ubuf, c, 2))
		return -EFAULT;
	*off = 2;
	return 2;
}

static const struct file_operations ir_fops = {
	.owner = THIS_MODULE,
	.write = ir_write,
	.read = ir_read,
};

static int chip_init(void)
{
	static const u8 seq[][2] = {
		{ 0x17, 0x00 }, { 0x17, 0x13 }, { 0x12, 0xc0 }, { 0x13, 0x03 },
		{ 0x14, 0x08 }, { 0x00, 0x10 }, { 0x01, 0x7f }, { 0x09, 0x10 },
		{ 0x0a, 0x3f }, { 0x03, 0x00 }, { 0x0c, 0x00 }, { 0x02, 0x04 },
		{ 0x0b, 0x04 }, { 0x05, 0x11 }, { 0x0e, 0x11 }, { 0x06, 0x22 },
		{ 0x0f, 0x22 },
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(seq); i++) {
		ret = gc_write(seq[i][0], seq[i][1]);
		if (ret)
			return ret;
		udelay(50);
	}
	return 0;
}

static int __init gc6153_init(void)
{
	int ret, i;

	g = kzalloc(sizeof(*g), GFP_KERNEL);
	if (!g)
		return -ENOMEM;
	mutex_init(&g->lock);
	mutex_init(&g->i2c_lock);
	mutex_init(&g->ir_lock);
	init_waitqueue_head(&g->idle_wq);
	INIT_DELAYED_WORK(&g->poll, poll_fn);
	g->speed = MOTOR_DEF_SPEED;
	g->ir_state = -1;
	g->ax[AX_PAN].bank = REG_BANK_X;
	g->ax[AX_PAN].pos_reg = REG_POS_X_HI;
	g->ax[AX_TILT].bank = REG_BANK_Y;
	g->ax[AX_TILT].pos_reg = REG_POS_Y_HI;
	for (i = 0; i < NAXES; i++) {
		g->ax[i].last_raw = 0xffff;
		g->ax[i].chip_dir = 1;
	}
	g->ax[AX_PAN].pos = hmaxstep / 2;
	g->ax[AX_TILT].pos = vmaxstep / 2;
	sync_limits();

	g->adap = i2c_get_adapter(i2c_bus);
	if (!g->adap) {
		pr_err("gc6153: no I2C adapter %d\n", i2c_bus);
		ret = -ENODEV;
		goto err_free;
	}
	ret = chip_init();
	if (ret) {
		pr_err("gc6153: no answer at %d-%04x (%d)\n", i2c_bus, i2c_addr, ret);
		ret = -ENODEV;
		goto err_adap;
	}

	g->motor_misc.minor = MISC_DYNAMIC_MINOR;
	g->motor_misc.name = "motor";
	g->motor_misc.fops = &motor_fops;
	ret = misc_register(&g->motor_misc);
	if (ret)
		goto err_adap;
	g->ir_misc.minor = MISC_DYNAMIC_MINOR;
	g->ir_misc.name = "gc6153_ir_cut";
	g->ir_misc.fops = &ir_fops;
	ret = misc_register(&g->ir_misc);
	if (ret)
		goto err_motor;
	pr_info("gc6153: %d-%04x, pan %d tilt %d steps\n", i2c_bus, i2c_addr,
		hmaxstep, vmaxstep);
	return 0;

err_motor:
	misc_deregister(&g->motor_misc);
err_adap:
	i2c_put_adapter(g->adap);
err_free:
	kfree(g);
	return ret;
}

static void __exit gc6153_exit(void)
{
	misc_deregister(&g->ir_misc);
	misc_deregister(&g->motor_misc);
	do_stop();
	cancel_delayed_work_sync(&g->poll);
	i2c_put_adapter(g->adap);
	kfree(g);
}

module_init(gc6153_init);
module_exit(gc6153_exit);
MODULE_DESCRIPTION("GC6153 pan/tilt stepper and IR-cut driver");
MODULE_LICENSE("GPL");
