// SPDX-License-Identifier: GPL-2.0-only
/*
 * Touchkey driver for Freescale MPR121 Controllor
 *
 * Copyright (C) 2011 Freescale Semiconductor, Inc.
 * Author: Zhang Jiejing <jiejing.zhang@freescale.com>
 *
 * Based on mcs_touchkey.c
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/cdev.h>
#include <linux/device.h>

/* Register definitions */
#define ELE_TOUCH_STATUS_0_ADDR	0x0
#define ELE_TOUCH_STATUS_1_ADDR	0X1
#define MHD_RISING_ADDR		0x2b
#define NHD_RISING_ADDR		0x2c
#define NCL_RISING_ADDR		0x2d
#define FDL_RISING_ADDR		0x2e
#define MHD_FALLING_ADDR	0x2f
#define NHD_FALLING_ADDR	0x30
#define NCL_FALLING_ADDR	0x31
#define FDL_FALLING_ADDR	0x32
#define ELE0_TOUCH_THRESHOLD_ADDR	0x41
#define ELE0_RELEASE_THRESHOLD_ADDR	0x42
#define AFE_CONF_ADDR			0x5c
#define FILTER_CONF_ADDR		0x5d

/*
 * ELECTRODE_CONF_ADDR: This register configures the number of
 * enabled capacitance sensing inputs and its run/suspend mode.
 */
#define ELECTRODE_CONF_ADDR		0x5e
#define ELECTRODE_CONF_QUICK_CHARGE	0x80
#define AUTO_CONFIG_CTRL_ADDR		0x7b
#define AUTO_CONFIG_USL_ADDR		0x7d
#define AUTO_CONFIG_LSL_ADDR		0x7e
#define AUTO_CONFIG_TL_ADDR		0x7f

/* Threshold of touch/release trigger */
#define TOUCH_THRESHOLD			0x08
#define RELEASE_THRESHOLD		0x04
/* Masks for touch and release triggers */
#define TOUCH_STATUS_MASK		0xfff
/* MPR121 has 12 keys */
#define MPR121_MAX_KEY_COUNT		12

#define MPR121_MIN_POLL_INTERVAL	10
#define MPR121_MAX_POLL_INTERVAL	200

/* 新增：字符设备相关定义 */
#define MPR121_DEV_NAME		"mpr121_touch"
#define MPR121_CLASS_NAME	"mpr121"

/* 新增：应用层交互的命令定义 */
#define MPR121_CMD_READ_CAP		0x01  // 读取电极电容值
#define MPR121_CMD_READ_BASELINE	0x02  // 读取电极基线值
#define MPR121_CMD_READ_REG		0x03  // 读取任意寄存器
#define MPR121_CMD_WRITE_REG		0x04  // 写入任意寄存器
#define MPR121_CMD_SET_ELE_ENABLE	0x05  // 配置电极使能/失能

/* 新增：ELE0~ELE5 独立CDC寄存器地址（手册5.9小节，0x5F~0x64） */
#define ELE0_CDC_ADDR		0x5F  // ELE0独立CDC配置（低6位有效）
#define ELE1_CDC_ADDR		0x60  // ELE1独立CDC配置
#define ELE2_CDC_ADDR		0x61  // ELE2独立CDC配置
#define ELE3_CDC_ADDR		0x62  // ELE3独立CDC配置
#define ELE4_CDC_ADDR		0x63  // ELE4独立CDC配置
#define ELE5_CDC_ADDR		0x64  // ELE5独立CDC配置

/* 新增：ELE0~ELE5 独立CDT寄存器地址（手册5.10小节，0x6C~0x6D）
 * 注：每个CDT寄存器的 bit2~bit0 对应第N个电极，bit6~bit4 对应第N+1个电极
 * 0x6C：bit2~bit0=ELE0_CDT，bit6~bit4=ELE1_CDT
 * 0x6D：bit2~bit0=ELE2_CDT，bit6~bit4=ELE3_CDT
 * 0x6E：bit2~bit0=ELE4_CDT，bit6~bit4=ELE5_CDT
 */
#define ELE0_ELE1_CDT_ADDR	0x6C  // ELE0/ELE1的CDT配置
#define ELE2_ELE3_CDT_ADDR	0x6D  // ELE2/ELE3的CDT配置
#define ELE4_ELE5_CDT_ADDR	0x6E  // ELE4/ELE5的CDT配置

/* 新增：CDC/CDT配置值宏定义（根据电极大小调整，示例值需按实际场景微调）
 * CDC范围：0x00~0x3F（1μA~63μA，步长1μA），小电极用小CDC，大电极用大CDC
 * CDT范围：0x00~0x07（编码对应0.5μs~32μs，001=0.5μs，111=32μs）
 */
#define ELE0_CDC_VAL		0x12  // 18μA
#define ELE1_CDC_VAL		0x12  // 18μA
#define ELE2_CDC_VAL		0x0A  // 10μA
#define ELE3_CDC_VAL		0x12  // 18μA
#define ELE4_CDC_VAL		0x08  // 8μA
#define ELE5_CDC_VAL		0x08  // 8μA

#define ELE0_CDT_VAL		0x03  // 2μs
#define ELE1_CDT_VAL		0x03  // 2μs
#define ELE2_CDT_VAL		0x03  // 2μs
#define ELE3_CDT_VAL		0x03  // 2μs
#define ELE4_CDT_VAL		0x03  // 2μs
#define ELE5_CDT_VAL		0x03  // 2μs

/* 新增：应用层传递参数的结构体 */
struct mpr121_ioctl_data {
    int ele_num;          // 电极编号（0~11）
    int reg_addr;         // 寄存器地址
    unsigned int value;   // 读取/写入的值
    unsigned int mask;    // 电极使能掩码（bit0~11对应ELE0~11）
};

struct mpr121_touchkey {
	struct i2c_client	*client;
	struct input_dev	*input_dev;
	unsigned int		statusbits;
	unsigned int		keycount;
	u32			keycodes[MPR121_MAX_KEY_COUNT];
	struct cdev cdev;     // 新增：字符设备
    struct device *dev;   // 新增：设备指针
    struct mutex lock;    // 新增：互斥锁（保护I2C操作）
    unsigned int ele_enable_mask; // 新增：电极使能掩码
	dev_t devno;          // 新增：设备号
    struct class *class;  // 新增：设备类
};

struct mpr121_init_register {
	int addr;
	u8 val;
};

static const struct mpr121_init_register init_reg_table[] = {
	{ MHD_RISING_ADDR,	0x1 },
	{ NHD_RISING_ADDR,	0x1 },
	{ MHD_FALLING_ADDR,	0x1 },
	{ NHD_FALLING_ADDR,	0x1 },
	{ NCL_FALLING_ADDR,	0xff },
	{ FDL_FALLING_ADDR,	0x02 },
	//{ FILTER_CONF_ADDR,	0x04 },//默认值
	{ FILTER_CONF_ADDR,	0x94 },
	//{ AFE_CONF_ADDR,	0x0b },//默认值
	{ AFE_CONF_ADDR,	0x10 },
	//{ AUTO_CONFIG_CTRL_ADDR, 0x0b },//默认值
	{ AUTO_CONFIG_CTRL_ADDR, 0x08 }, //disable CDT和CDC自动配置
	// 新增：ELE0~ELE5 独立CDC配置（低6位有效，高2位保留0）
	{ ELE0_CDC_ADDR,	(ELE0_CDC_VAL & 0x3F) },
	{ ELE1_CDC_ADDR,	(ELE1_CDC_VAL & 0x3F) },
	{ ELE2_CDC_ADDR,	(ELE2_CDC_VAL & 0x3F) },
	{ ELE3_CDC_ADDR,	(ELE3_CDC_VAL & 0x3F) },
	{ ELE4_CDC_ADDR,	(ELE4_CDC_VAL & 0x3F) },
	{ ELE5_CDC_ADDR,	(ELE5_CDC_VAL & 0x3F) },

	// 新增：ELE0~ELE5 独立CDT配置（按寄存器位分配规则组合）
	// 0x6C：bit2~bit0=ELE0_CDT，bit6~bit4=ELE1_CDT（高2位保留0）
	{ ELE0_ELE1_CDT_ADDR,	((ELE1_CDT_VAL & 0x07) << 4) | (ELE0_CDT_VAL & 0x07) },
	// 0x6D：bit2~bit0=ELE2_CDT，bit6~bit4=ELE3_CDT
	{ ELE2_ELE3_CDT_ADDR,	((ELE3_CDT_VAL & 0x07) << 4) | (ELE2_CDT_VAL & 0x07) },
	// 0x6E：bit2~bit0=ELE4_CDT，bit6~bit4=ELE5_CDT
	{ ELE4_ELE5_CDT_ADDR,	((ELE5_CDT_VAL & 0x07) << 4) | (ELE4_CDT_VAL & 0x07) },
};

static struct mpr121_touchkey *g_mpr121_dev; // 新增：全局设备指针

static void mpr121_vdd_supply_disable(void *data)
{
	struct regulator *vdd_supply = data;

	regulator_disable(vdd_supply);
}

static struct regulator *mpr121_vdd_supply_init(struct device *dev)
{
	struct regulator *vdd_supply;
	int err;

	vdd_supply = devm_regulator_get(dev, "vdd");
	if (IS_ERR(vdd_supply)) {
		dev_err(dev, "failed to get vdd regulator: %ld\n",
			PTR_ERR(vdd_supply));
		return vdd_supply;
	}

	err = regulator_enable(vdd_supply);
	if (err) {
		dev_err(dev, "failed to enable vdd regulator: %d\n", err);
		return ERR_PTR(err);
	}

	err = devm_add_action_or_reset(dev, mpr121_vdd_supply_disable,
				       vdd_supply);
	if (err) {
		dev_err(dev, "failed to add disable regulator action: %d\n",
			err);
		return ERR_PTR(err);
	}

	return vdd_supply;
}

// 新增：读取指定电极的10位电容值
static int mpr121_read_ele_cap(struct i2c_client *client, int ele_num, u16 *cap)
{
	int ret;
	u8 cap_lsb, cap_msb_bits;

	if (ele_num < 0 || ele_num >= MPR121_MAX_KEY_COUNT)
		return -EINVAL;

	// 每个电极的电容值寄存器偏移：ELE0=0x04/0x05, ELE1=0x06/0x07...
	ret = i2c_smbus_read_byte_data(client, 0x04 + ele_num * 2);
	if (ret < 0) {
		dev_err(&client->dev, "read ELE%d cap LSB failed: %d\n", ele_num, ret);
		return ret;
	}
	cap_lsb = (u8)ret;

	ret = i2c_smbus_read_byte_data(client, 0x05 + ele_num * 2);
	if (ret < 0) {
		dev_err(&client->dev, "read ELE%d cap MSB bits failed: %d\n", ele_num, ret);
		return ret;
	}
	cap_msb_bits = (u8)ret & 0x03; // 仅保留bit0/1
	*cap = (cap_msb_bits << 8) | cap_lsb;

	return 0;
}

// 新增：读取指定电极的基线值
static int mpr121_read_ele_baseline(struct i2c_client *client, int ele_num, u16 *baseline)
{
	int ret;
	u8 baseline_reg;

	if (ele_num < 0 || ele_num >= MPR121_MAX_KEY_COUNT)
		return -EINVAL;

	// 每个电极的基线寄存器偏移：ELE0=0x1E, ELE1=0x1F...
	ret = i2c_smbus_read_byte_data(client, 0x1E + ele_num);
	if (ret < 0) {
		dev_err(&client->dev, "read ELE%d baseline failed: %d\n", ele_num, ret);
		return ret;
	}
	baseline_reg = (u8)ret;
	*baseline = (u16)baseline_reg << 2; // 转换为10位值
	return 0;
}

// 新增：字符设备ioctl处理函数
static long mpr121_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct mpr121_touchkey *mpr121 = g_mpr121_dev;
	struct mpr121_ioctl_data data;
	int ret = 0;
	u16 cap, baseline;
	u8 reg_val;

	if (!mpr121 || !mpr121->client)
		return -ENODEV;

	if (copy_from_user(&data, (void __user *)arg, sizeof(data)))
		return -EFAULT;

	mutex_lock(&mpr121->lock);

	switch (cmd) {
	case MPR121_CMD_READ_CAP:
		ret = mpr121_read_ele_cap(mpr121->client, data.ele_num, &cap);
		if (!ret) {
			data.value = cap;
			if (copy_to_user((void __user *)arg, &data, sizeof(data)))
				ret = -EFAULT;
		}
		break;

	case MPR121_CMD_READ_BASELINE:
		ret = mpr121_read_ele_baseline(mpr121->client, data.ele_num, &baseline);
		if (!ret) {
			data.value = baseline;
			if (copy_to_user((void __user *)arg, &data, sizeof(data)))
				ret = -EFAULT;
		}
		break;

	case MPR121_CMD_READ_REG:
		ret = i2c_smbus_read_byte_data(mpr121->client, data.reg_addr);
		if (ret >= 0) {
			data.value = ret;
			if (copy_to_user((void __user *)arg, &data, sizeof(data)))
				ret = -EFAULT;
		}
		break;

	case MPR121_CMD_WRITE_REG:
		ret = i2c_smbus_write_byte_data(mpr121->client, data.reg_addr, (u8)data.value);
		break;

	case MPR121_CMD_SET_ELE_ENABLE:
		mpr121->ele_enable_mask = data.mask;
		// 更新电极配置寄存器（保留快速充电位）
		reg_val = (data.mask & 0xfff) | ELECTRODE_CONF_QUICK_CHARGE;
		ret = i2c_smbus_write_byte_data(mpr121->client, ELECTRODE_CONF_ADDR, reg_val);
		break;

	default:
		ret = -EINVAL;
		break;
	}

	mutex_unlock(&mpr121->lock);
	return ret;
}

// 新增：字符设备文件操作集
static const struct file_operations mpr121_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = mpr121_ioctl,
	.compat_ioctl = mpr121_ioctl,
};

static void mpr_touchkey_report(struct input_dev *dev)
{
	struct mpr121_touchkey *mpr121 = input_get_drvdata(dev);
	struct input_dev *input = mpr121->input_dev;
	struct i2c_client *client = mpr121->client;
	unsigned long bit_changed;
	unsigned int key_num;
	int reg;

	// // ========== 新增：读取ELE0电容值和基线值 ==========
	// int ret;
	// u8 cap_lsb, cap_msb_bits;  // 电容值低8位、高2位
	// u16 ele0_cap;              // ELE0最终10位电容值
	// u8 ele0_baseline_reg;      // ELE0基线寄存器值
	// u16 ele0_baseline;         // ELE0最终基线值

	// // 1. 读取ELE0电容值低8位（寄存器0x04）
	// ret = i2c_smbus_read_byte_data(client, 0x04);
	// if (ret < 0) {
	// 	dev_err(&client->dev, "read ELE0 cap LSB failed: %d\n", ret);
	// } else {
	// 	cap_lsb = (u8)ret;

	// 	// 2. 读取ELE0电容值高2位（寄存器0x05的bit0/1）
	// 	ret = i2c_smbus_read_byte_data(client, 0x05);
	// 	if (ret < 0) {
	// 		dev_err(&client->dev, "read ELE0 cap MSB bits failed: %d\n", ret);
	// 	} else {
	// 		cap_msb_bits = (u8)ret & 0x03;  // 仅保留bit0和bit1
	// 		// 3. 组合10位电容值：高2位 << 8 + 低8位
	// 		ele0_cap = (cap_msb_bits << 8) | cap_lsb;

	// 		// 4. 读取ELE0基线寄存器（0x1E）
	// 		ret = i2c_smbus_read_byte_data(client, 0x1E);
	// 		if (ret < 0) {
	// 			dev_err(&client->dev, "read ELE0 baseline failed: %d\n", ret);
	// 		} else {
	// 			ele0_baseline_reg = (u8)ret;
	// 			// 5. 基线值转换：寄存器值 << 2（对应电容值的bit2~bit9）
	// 			ele0_baseline = (u16)ele0_baseline_reg << 2;

	// 			// 打印关键信息（便于调试）
	// 			printk(KERN_INFO "mpr121: ELE0 cap=0x%03x, baseline=0x%03x, diff=0x%03x\n",
	// 				ele0_cap, ele0_baseline, ele0_baseline - ele0_cap);
	// 		}
	// 	}
	// }

	reg = i2c_smbus_read_byte_data(client, ELE_TOUCH_STATUS_1_ADDR);
	if (reg < 0) {
		dev_err(&client->dev, "i2c read error [%d]\n", reg);
		return;
	}

	reg <<= 8;
	reg |= i2c_smbus_read_byte_data(client, ELE_TOUCH_STATUS_0_ADDR);
	if (reg < 0) {
		dev_err(&client->dev, "i2c read error [%d]\n", reg);
		return;
	}

	reg &= TOUCH_STATUS_MASK;
	/* use old press bit to figure out which bit changed */
	bit_changed = reg ^ mpr121->statusbits;
	mpr121->statusbits = reg;
	for_each_set_bit(key_num, &bit_changed, mpr121->keycount) {
		unsigned int key_val, pressed;

		pressed = reg & BIT(key_num);
		key_val = mpr121->keycodes[key_num];

		input_event(input, EV_MSC, MSC_SCAN, key_num);
		input_report_key(input, key_val, pressed);

		dev_dbg(&client->dev, "key %d %d %s\n", key_num, key_val,
			pressed ? "pressed" : "released");

	}
	input_sync(input);
	//printk("mpr121: <<< POLLING CALLBACK EXITED, status=0x%x >>>\n", mpr121->statusbits);
}

static irqreturn_t mpr_touchkey_interrupt(int irq, void *dev_id)
{
	struct mpr121_touchkey *mpr121 = dev_id;

	mpr_touchkey_report(mpr121->input_dev);

	return IRQ_HANDLED;
}

static int mpr121_phys_init(struct mpr121_touchkey *mpr121,
			    struct i2c_client *client, int vdd_uv)
{
	const struct mpr121_init_register *reg;
	unsigned char usl, lsl, tl, eleconf;
	int i, t, vdd, ret;

	/* Set up touch/release threshold for ele0-ele11 */
	for (i = 0; i <= MPR121_MAX_KEY_COUNT; i++) {
		t = ELE0_TOUCH_THRESHOLD_ADDR + (i * 2);
		ret = i2c_smbus_write_byte_data(client, t, TOUCH_THRESHOLD);
		if (ret < 0)
			goto err_i2c_write;
		ret = i2c_smbus_write_byte_data(client, t + 1,
						RELEASE_THRESHOLD);
		if (ret < 0)
			goto err_i2c_write;
	}

	/* Set up init register */
	for (i = 0; i < ARRAY_SIZE(init_reg_table); i++) {
		reg = &init_reg_table[i];
		ret = i2c_smbus_write_byte_data(client, reg->addr, reg->val);
		if (ret < 0)
			goto err_i2c_write;
	}


	/*
	 * Capacitance on sensing input varies and needs to be compensated.
	 * The internal MPR121-auto-configuration can do this if it's
	 * registers are set properly (based on vdd_uv).
	 */
	vdd = vdd_uv / 1000;
	usl = ((vdd - 700) * 256) / vdd;
	lsl = (usl * 65) / 100;
	tl = (usl * 90) / 100;

	// vdd = vdd_uv / 1000;
	// usl = 0x80;  // 最大校准上限（默认是基于VDD计算，改为固定大值）
	// lsl = 0x40;  // 校准下限（放宽）
	// tl = 0x60;   // 目标基线（中间值）

	ret = i2c_smbus_write_byte_data(client, AUTO_CONFIG_USL_ADDR, usl);
	ret |= i2c_smbus_write_byte_data(client, AUTO_CONFIG_LSL_ADDR, lsl);
	ret |= i2c_smbus_write_byte_data(client, AUTO_CONFIG_TL_ADDR, tl);

	/*
	 * Quick charge bit will let the capacitive charge to ready
	 * state quickly, or the buttons may not function after system
	 * boot.
	 */
	eleconf = mpr121->keycount | ELECTRODE_CONF_QUICK_CHARGE;
	// eleconf = mpr121->keycount; //close quick_charge
	ret |= i2c_smbus_write_byte_data(client, ELECTRODE_CONF_ADDR,eleconf);
	if (ret != 0)
		goto err_i2c_write;

	dev_dbg(&client->dev, "set up with %x keys.\n", mpr121->keycount);

	return 0;

err_i2c_write:
	dev_err(&client->dev, "i2c write error: %d\n", ret);
	return ret;
}

static int mpr_touchkey_probe(struct i2c_client *client,
			      const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct regulator *vdd_supply;
	int vdd_uv;
	struct mpr121_touchkey *mpr121;
	struct input_dev *input_dev;
	u32 poll_interval = 0;
	int error;
	int i;

	vdd_supply = mpr121_vdd_supply_init(dev);
	if (IS_ERR(vdd_supply))
		return PTR_ERR(vdd_supply);

	//vdd_uv = regulator_get_voltage(vdd_supply);
	vdd_uv = 33000;
	//printk("vdd_uv = %d\r\n",vdd_uv);
	mpr121 = devm_kzalloc(dev, sizeof(*mpr121), GFP_KERNEL);
	if (!mpr121)
		return -ENOMEM;

	/* 初始化互斥锁 */
	mutex_init(&mpr121->lock);

	/* 动态分配设备号 */
	error = alloc_chrdev_region(&mpr121->devno, 0, 1, MPR121_DEV_NAME);
	if (error) {
		dev_err(dev, "alloc chrdev region failed: %d\n", error);
		return error;
	}

	/* 创建设备类 */
	mpr121->class = class_create(THIS_MODULE, MPR121_CLASS_NAME);
	if (IS_ERR(mpr121->class)) {
		dev_err(dev, "class create failed\n");
		error = PTR_ERR(mpr121->class);
		goto err_unregister_region;
	}

	/* 初始化字符设备 */
	cdev_init(&mpr121->cdev, &mpr121_fops);
	mpr121->cdev.owner = THIS_MODULE;
	error = cdev_add(&mpr121->cdev, mpr121->devno, 1);
	if (error) {
		dev_err(dev, "cdev add failed: %d\n", error);
		goto err_destroy_class;
	}

	/* 创建设备节点 */
	mpr121->dev = device_create(mpr121->class, NULL, mpr121->devno, 
				    NULL, MPR121_DEV_NAME);
	if (IS_ERR(mpr121->dev)) {
		dev_err(dev, "device create failed\n");
		error = PTR_ERR(mpr121->dev);
		goto err_cdev_del;
	}

	input_dev = devm_input_allocate_device(dev);
	if (!input_dev) {
		error = -ENOMEM;
		goto err_device_destroy;
	}

	mpr121->client = client;
	mpr121->input_dev = input_dev;
	mpr121->keycount = device_property_count_u32(dev, "linux,keycodes");
	if (mpr121->keycount > MPR121_MAX_KEY_COUNT) {
		dev_err(dev, "too many keys defined (%d)\n", mpr121->keycount);
		error = -EINVAL;
		goto err_device_destroy;
	}

	error = device_property_read_u32_array(dev, "linux,keycodes",
					       mpr121->keycodes,
					       mpr121->keycount);
	if (error) {
		dev_err(dev,
			"failed to read linux,keycode property: %d\n", error);
		goto err_device_destroy;
	}

	input_dev->name = "Freescale MPR121 Touchkey";
	input_dev->id.bustype = BUS_I2C;
	input_dev->dev.parent = dev;
	if (device_property_read_bool(dev, "autorepeat"))
		__set_bit(EV_REP, input_dev->evbit);
	input_set_capability(input_dev, EV_MSC, MSC_SCAN);
	input_set_drvdata(input_dev, mpr121);

	input_dev->keycode = mpr121->keycodes;
	input_dev->keycodesize = sizeof(mpr121->keycodes[0]);
	input_dev->keycodemax = mpr121->keycount;

	for (i = 0; i < mpr121->keycount; i++)
		input_set_capability(input_dev, EV_KEY, mpr121->keycodes[i]);

	error = mpr121_phys_init(mpr121, client, vdd_uv);
	if (error) {
		dev_err(dev, "Failed to init register\n");
		goto err_device_destroy;
	}

	device_property_read_u32(dev, "poll-interval", &poll_interval);
	if (client->irq) {
		error = devm_request_threaded_irq(dev, client->irq, NULL,
						  mpr_touchkey_interrupt,
						  IRQF_TRIGGER_FALLING |
						  IRQF_ONESHOT,
						  dev->driver->name, mpr121);
		if (error) {
			dev_err(dev, "Failed to register interrupt\n");
			goto err_device_destroy;
		}
	} else if (poll_interval) {
		if (poll_interval < MPR121_MIN_POLL_INTERVAL || poll_interval > MPR121_MAX_POLL_INTERVAL) {
			error = -EINVAL;
			goto err_device_destroy;
		}

		error = input_setup_polling(input_dev, mpr_touchkey_report);
		if (error) {
			dev_err(dev, "Failed to setup polling\n");
			goto err_device_destroy;
		}

		input_set_poll_interval(input_dev, poll_interval);
		input_set_min_poll_interval(input_dev,
					    MPR121_MIN_POLL_INTERVAL);
		input_set_max_poll_interval(input_dev,
					    MPR121_MAX_POLL_INTERVAL);
	} else {
		dev_err(dev,"invalid IRQ number and polling not configured\n");
		error = -EINVAL;
		goto err_device_destroy;
	}

	error = input_register_device(input_dev);
	if (error) {
		dev_err(dev, "input register failed\n");
		goto err_device_destroy;
	}

	i2c_set_clientdata(client, mpr121);
	device_init_wakeup(dev, device_property_read_bool(dev, "wakeup-source"));
	g_mpr121_dev = mpr121; // 赋值全局指针

	dev_info(dev, "mpr121 probe success!!\n");

	return 0;

err_device_destroy:
	device_destroy(mpr121->class, mpr121->devno);
err_cdev_del:
	cdev_del(&mpr121->cdev);
err_destroy_class:
	class_destroy(mpr121->class);
err_unregister_region:
	unregister_chrdev_region(mpr121->devno, 1);
	return error;
}

static void mpr_touchkey_remove(struct i2c_client *client)
{
	struct mpr121_touchkey *mpr121 = i2c_get_clientdata(client);

	if (mpr121) {
		g_mpr121_dev = NULL;
		device_destroy(mpr121->class, mpr121->devno);
		cdev_del(&mpr121->cdev);
		class_destroy(mpr121->class);
		unregister_chrdev_region(mpr121->devno, 1);
	}
}

static int __maybe_unused mpr_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	//struct mpr121_touchkey *mpr121 = i2c_get_clientdata(client);
	/* 功能：
	1. 若设备配置为唤醒源，启用IRQ唤醒功能；
	2. 写入0x00到电极配置寄存器，失能所有电极，降低功耗；
	*/
	if (device_may_wakeup(&client->dev))
		enable_irq_wake(client->irq);

	i2c_smbus_write_byte_data(client, ELECTRODE_CONF_ADDR, 0x00);

	return 0;
}

static int __maybe_unused mpr_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct mpr121_touchkey *mpr121 = i2c_get_clientdata(client);

	/* 功能：
	1. 若设备配置为唤醒源，关闭IRQ唤醒功能；
	2. 恢复电极配置（仅启用之前配置的电极），恢复触摸检测；
	*/

	if (device_may_wakeup(&client->dev))
		disable_irq_wake(client->irq);

	i2c_smbus_write_byte_data(client, ELECTRODE_CONF_ADDR,mpr121->keycount | ELECTRODE_CONF_QUICK_CHARGE);

	return 0;
}

static SIMPLE_DEV_PM_OPS(mpr121_touchkey_pm_ops, mpr_suspend, mpr_resume);

static const struct i2c_device_id mpr121_id[] = {
	{ "mpr121_touchkey", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, mpr121_id);

#ifdef CONFIG_OF
static const struct of_device_id mpr121_touchkey_dt_match_table[] = {
	{ .compatible = "fsl,mpr121-touchkey" },
	{ },
};
MODULE_DEVICE_TABLE(of, mpr121_touchkey_dt_match_table);
#endif

static struct i2c_driver mpr_touchkey_driver = {
	.driver = {
		.name	= "mpr121",
		.pm	= &mpr121_touchkey_pm_ops,
		.of_match_table = of_match_ptr(mpr121_touchkey_dt_match_table),
	},
	.id_table	= mpr121_id,
	.probe		= mpr_touchkey_probe,
	.remove     = mpr_touchkey_remove,
};

module_i2c_driver(mpr_touchkey_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Zhang Jiejing <jiejing.zhang@freescale.com>");
MODULE_DESCRIPTION("Touch Key driver for Freescale MPR121 Chip");
