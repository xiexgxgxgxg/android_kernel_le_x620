#ifndef __IMX230OTP_H
#define __IMX230OTP_H

#include <linux/i2c.h>

#define IMX230OTP_DEVICE_ID  0x34   /* 8-bit; 7-bit = 0x1A */
#define I2C_UNIT_SIZE        1

#define SUNNY_MODULE         0x07
#define PRIMAX_MODULE        0x03

unsigned int imx230otp_selective_read_region(
    struct i2c_client *client,
    unsigned int addr,
    unsigned char *data,
    unsigned int size);

#endif /* __IMX230OTP_H */