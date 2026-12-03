## CH9117 Linux驱动程序使用说明
CH9117 是 USB 转 I3C/I2C/SPI/GPIO 桥接芯片。本驱动在 Linux 下将 CH9117 注册为 I3C 主控制器、I2C 主控制器、SPI 主控制器和 GPIO 控制器，上层可直接使用内核标准设备驱动，无需修改。

支持的 Linux 内核版本：**最低 6.1，最高 7.0**。
## 1 驱动框架
### 1.1 USB to I3C/I2C/SPI
```text
用户空间
├── i2c-tools / i2c-dev        -> /dev/i2c-N
├── spidev / spidev_test       -> /dev/spidevB.C
└── libgpiod / sysfs           -> /dev/gpiochipN, /sys/class/gpio
        │
        ▼
内核子系统
├── I2C core
├── SPI core
└── GPIOLIB / GPIO CDEV
        │
        ▼
ch9117_module.ko
├── ch9117_i2c.c
├── ch9117_spi_master.c
├── ch9117_gpiochip.c
├── ch9117_i3c_master.c
└── ch9117_usb.c
        │
        ▼ USB 2.0
CH9117 USB 端点：INT IN（通知）、BULK OUT（命令）、BULK IN（响应）
        │
        ▼
CH9117 -> I3C / I2C / SPI / GPIO
```
### 1.2 USB to I3C + I3C设备驱动 + IIO
本节以 `st_lsm6dsx` 作为示例，演示 I3C 设备驱动与 IIO 的接入方式；CH9117 驱动本身不依赖特定 I3C 设备，其它 I3C 设备驱动可按相同方式接入。
```text
用户空间
├── /sys/bus/iio/devices/iio:deviceX/
└── /dev/iio:deviceX
        │
        ▼
IIO core
        │
        ▼
st_lsm6dsx.ko（core + buffer）
        │ regmap
        ▼
st_lsm6dsx_i3c.ko（i3c_driver）
        │ i3c_device_do_xfers() / CCC
        ▼
I3C core（i3c bus、i3c_device、DAA、IBI）
        │ usb_i3c_ops
        ▼
ch9117_i3c_master.c
        │ Bulk OUT/IN + Control + INT IN
        ▼
ch9117_usb.c -> USB -> CH9117 -> I3C 总线 -> LSM6DSx
```
## 2 编译与加载
### 2.1 内核配置
```text
CONFIG_I3C=y
CONFIG_I2C=y
CONFIG_SPI=y
CONFIG_GPIOLIB=y
CONFIG_GPIO_CDEV=y
CONFIG_GPIO_SYSFS=y          # 使用sysfs操作GPIO时需要（7.0还需GPIO_SYSFS_LEGACY）
```
### 2.2 编译
驱动目录已包含 `Makefile`，核心内容如下（完整文件还提供 `load`、`unload`、`install`、`uninstall` 目标）：
```make
CONFIG_MODULE_SIG=n

DRIVERNAME := ch9117_module
all : modules

ifneq ($(KERNELRELEASE),)
obj-m += $(DRIVERNAME).o
$(DRIVERNAME)-y := ch9117_i3c_master.o ch9117_spi_master.o ch9117_i2c.o ch9117_gpiochip.o ch9117_usb.o
else
KERNELDIR := /lib/modules/$(shell uname -r)/build
PWD := $(shell pwd)

modules:
	$(MAKE) -C $(KERNELDIR) M=$(PWD) modules
clean:
	rm -rf *.mk .tmp_versions Module.symvers *.mod.c *.o *.ko .*.cmd Module.markers modules.order *.a *.mod
endif
```
在驱动目录执行：
```bash
make
```
生成 `ch9117_module.ko`。交叉编译时设置 `KERNELDIR`、`ARCH`、`CROSS_COMPILE` 后执行 `make`。
### 2.3 加载
```bash
sudo insmod ch9117_module.ko
```
加载成功后查看日志：
```bash
dmesg | grep ch9117
```
正常日志示例：
```text
ch9117_module: ch9117 usb driver init
ch9117_usb 1-1:1.0: ch9117_usb_probe: vendor=0x1a86 product=0x55f0
ch9117_usb 1-1:1.0: fw version: V1.0
ch9117_usb 1-1:1.0: I3C bus initialized, master DA=0x08 bcr=0x07
ch9117_usb 1-1:1.0: USB I3C master registered as i3c-0
ch9117_usb 1-1:1.0: GPIO chip registered: base=512 ngpio=10 irq_base=...
ch9117_usb 1-1:1.0: SPI master registered as spi0
ch9117_usb 1-1:1.0: I2C adapter registered as i2c-3
ch9117_usb 1-1:1.0: ch9117_iodev0: character device
```
总线号、GPIO base、IRQ base 均为动态分配，以实际日志为准。

调试日志：
```bash
sudo insmod ch9117_module.ko drv_debug_enable=1
echo 2 | sudo tee /sys/module/ch9117_module/parameters/drv_debug_enable
```
## 3 I3C接口使用方法
### 3.1 查看I3C设备
CH9117 提供通用 I3C 主机接口，本节以 LSM6DSX 系列传感器作为示例，其它 I3C 设备的节点和属性查看方式相同。
```bash
ls /sys/bus/i3c/devices/
# i3c-0                 主控制器
# 0-208006c100b         LSM6DSOX，PID 0x006C

cat /sys/bus/i3c/devices/0-208006c100b/pid
cat /sys/bus/i3c/devices/0-208006c100b/dynamic_address
cat /sys/bus/i3c/devices/0-208006c100b/modalias
```
### 3.2 适配st_lsm6dsx_i3c驱动
本节以 `st_lsm6dsx_i3c` 驱动为例，它已包含 LSM6DSO/LSM6DSOX（PID `0x006C`）和 LSM6DSR（PID `0x006B`）：
```c
static const struct i3c_device_id st_lsm6dsx_i3c_ids[] = {
    I3C_DEVICE(0x0104, 0x006C, (void *)ST_LSM6DSO_ID),
    I3C_DEVICE(0x0104, 0x006B, (void *)ST_LSM6DSR_ID),
    { }
};
```
加载模块：
```bash
sudo modprobe st_lsm6dsx
sudo modprobe st_lsm6dsx_i3c
```
DAA 完成后，I3C 核心会根据 Manufacturer ID 和 Part ID 生成 modalias，驱动匹配后自动 probe。CH9117 作为 USB I3C 主控制器时不需要 DTS。

如需手动绑定：
```bash
echo 0-208006c100b | sudo tee /sys/bus/i3c/drivers/st_lsm6dsx_i3c/bind
echo 0-208006c100b | sudo tee /sys/bus/i3c/drivers/st_lsm6dsx_i3c/unbind
```
适配新传感器时，在 `st_lsm6dsx_i3c_ids[]` 中增加对应的 `I3C_DEVICE(厂商ID, 器件ID, ...)`；如果寄存器、量程或 ODR 与现有型号不同，还需要在 `st_lsm6dsx_core.c` 中补充 settings。
### 3.3 读取LSM6DSX数据
以下以 LSM6DSX 的 IIO 设备为例，实际设备名和通道名以所用传感器驱动为准。
```bash
for d in /sys/bus/iio/devices/iio:device*; do
    echo "$d: $(cat $d/name)"
done
```
典型输出：
```text
/sys/bus/iio/devices/iio:device0: lsm6dso_gyro
/sys/bus/iio/devices/iio:device1: lsm6dso_accel
```
LSM6DSOX 与 LSM6DSO 共用 PID，显示为 `lsm6dso_*` 属正常现象。下面的 `iio:device0` / `iio:device1` 以实际扫描结果为准。

读取加速度计：
```bash
ACC=/sys/bus/iio/devices/iio:device1
cat $ACC/in_accel_x_raw
cat $ACC/in_accel_y_raw
cat $ACC/in_accel_z_raw
cat $ACC/in_accel_scale
```
读取陀螺仪：
```bash
GYR=/sys/bus/iio/devices/iio:device0
cat $GYR/in_anglvel_x_raw
cat $GYR/in_anglvel_y_raw
cat $GYR/in_anglvel_z_raw
cat $GYR/in_anglvel_scale
```
物理量换算：
```text
加速度 [m/s^2] = in_accel_*_raw   * in_accel_scale
角速度 [rad/s] = in_anglvel_*_raw * in_anglvel_scale
```
读取 `*_raw` 前需确保 buffer 已关闭：
```bash
echo 0 | sudo tee $ACC/buffer0/enable
echo 0 | sudo tee $GYR/buffer0/enable
```
## 4 SPI接口使用方法
### 4.1 创建SPI从设备
驱动默认不创建 SPI 从设备，需要在 `ch9117_spi_master.c` 中打开自动探测：
```c
#define CH9117_SPI_AUTOPROBE 1
```
并在 `ch9117_spi_slave_configs[]` 中添加从设备（以 `spidev` 为例）：
```c
static const struct ch9117_spi_slave_config ch9117_spi_slave_configs[] = {
    {
        .modalias     = "spidev",
        .chip_select  = 0,
        .max_speed_hz = 1000000,
        .mode         = SPI_MODE_0,
        .gpio_index   = -1,
    },
};
```
`modalias` 必须与目标驱动的 `id_table` 或驱动名匹配。`gpio_index >= 0` 时使用对应的 CH9117 GPIO 作为中断，建议使用 GPIO0~GPIO6。
### 4.2 绑定SPI设备驱动
设备名格式为 `spiN.C`，可通过以下命令查看：
```bash
ls /sys/bus/spi/devices/
```
如果 `modalias` 与设备驱动的 `id_table` 匹配，驱动会自动 probe。`spidev` 通常需要手动绑定：
```bash
echo spidev | sudo tee /sys/bus/spi/devices/spi0.0/driver_override
echo spi0.0 | sudo tee /sys/bus/spi/drivers/spidev/bind

# 解绑
echo spi0.0 | sudo tee /sys/bus/spi/drivers/spidev/unbind
```
确认绑定结果：
```bash
ls -l /sys/bus/spi/devices/spi0.0/driver
ls /dev/spidev*
```
### 4.3 SPI测试
```bash
spidev_test -D /dev/spidev0.0 -s 1000000 -v -p "12345678"
```
注意：CS1/CS2/CS3 会占用 GPIO9/GPIO8/GPIO7；单次传输最大 4072 字节。
## 5 I2C接口使用方法
### 5.1 扫描与读写
以 `0x50` 地址的 EEPROM 为例：
```bash
i2cdetect -l
# i2c-3  i2c  ch9117-i2c  I2C adapter

sudo i2cdetect -y 3
sudo i2cget -y 3 0x50 0x00 w
sudo i2cset -y 3 0x50 0x00 0x1234 w
```
### 5.2 绑定I2C设备驱动
以 `at24` EEPROM 驱动为例，先加载设备驱动，再通过 `new_device` 创建设备：
```bash
sudo modprobe at24
echo at24 0x50 | sudo tee /sys/bus/i2c/devices/i2c-3/new_device
```
确认绑定：
```bash
ls -l /sys/bus/i2c/devices/3-0050/driver
```
手动绑定：
```bash
echo at24 | sudo tee /sys/bus/i2c/devices/3-0050/driver_override
echo 3-0050 | sudo tee /sys/bus/i2c/drivers/at24/bind
```
删除设备：
```bash
echo 0x50 | sudo tee /sys/bus/i2c/devices/i2c-3/delete_device
```
注意：I2C 速率固定为 1 MHz；单次最多 2 条消息；不支持 `I2C_M_RECV_LEN` 和 `I2C_M_IGNORE_NAK`。
## 6 GPIO接口使用方法
### 6.1 sysfs操作GPIO
加载驱动后，找到 `ch9117-gpio` 的 base：
```bash
for c in /sys/class/gpio/gpiochip*; do
    echo "$c label=$(cat $c/label) base=$(cat $c/base)"
done
```
以 GPIO0 为例（假设 `ch9117-gpio` 对应 `gpiochip512`）：
```bash
BASE=$(cat /sys/class/gpio/gpiochip512/base)
GPIO=$((BASE + 0))

echo $GPIO | sudo tee /sys/class/gpio/export
echo out | sudo tee /sys/class/gpio/gpio$GPIO/direction

echo 1 | sudo tee /sys/class/gpio/gpio$GPIO/value
echo 0 | sudo tee /sys/class/gpio/gpio$GPIO/value

cat /sys/class/gpio/gpio$GPIO/value
echo $GPIO | sudo tee /sys/class/gpio/unexport
```
输入模式：
```bash
echo in | sudo tee /sys/class/gpio/gpio$GPIO/direction
cat /sys/class/gpio/gpio$GPIO/value
```
### 6.2 GPIO中断
```bash
echo in | sudo tee /sys/class/gpio/gpio$GPIO/direction
echo rising | sudo tee /sys/class/gpio/gpio$GPIO/edge
```
支持 `rising`、`falling`、`both`。用户态对 `value` 文件执行 `poll()` 即可等待中断。

注意：GPIO7/GPIO8/GPIO9 默认被 SPI CS3/CS2/CS1 占用；如需作为普通 GPIO，需在 `ch9117_spi_init_cs()` 中将对应的 `cs_enabled[]` 改为 `false` 并重新编译。GPIO 控制器 `can_sleep = true`，不能在中断上下文调用。

如有技术问题，可联系 WCH 技术支持邮箱：<tech@wch.cn>
