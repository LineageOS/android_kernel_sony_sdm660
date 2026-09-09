#ifndef _FP_LINUX_DIRVER_H_
#define _FP_LINUX_DIRVER_H_

#include <linux/ioctl.h>
#include <linux/types.h>

/* Keep the legacy userspace ABI intact. */
#define ET510_MAJOR                     100

#define FP_ADDRESS_0                    0x00
#define FP_WRITE_ADDRESS                0xAC
#define FP_READ_DATA                    0xAF
#define FP_WRITE_DATA                   0xAE

#define FDATA_FP_ADDR                   0x00
#define FSTATUS_FP_ADDR                 0x01
#define FRAME_READY_MASK                0x01

#define FP_REGISTER_READ                0x01
#define FP_REGISTER_WRITE               0x02
#define FP_GET_ONE_IMG                  0x03
#define FP_SENSOR_RESET                 0x04
#define FP_POWER_ONOFF                  0x05
#define FP_SET_SPI_CLOCK                0x06
#define FP_RESET_SET                    0x07

#define INT_TRIGGER_INIT                0xA4
#define INT_TRIGGER_CLOSE               0xA5
#define INT_TRIGGER_READ                0xA6
#define INT_TRIGGER_POLLING             0xA7
#define INT_TRIGGER_ABORT               0xA8

struct egis_ioc_transfer {
        u8 *tx_buf;
        u8 *rx_buf;
        __u32 len;
        __u32 speed_hz;
        __u16 delay_usecs;
        __u8 bits_per_word;
        __u8 cs_change;
        __u8 opcode;
        __u8 pad[3];
};

#define EGIS_IOC_MAGIC                  'k'
#define EGIS_MSGSIZE(N) \
        ((((N) * sizeof(struct egis_ioc_transfer)) < (1 << _IOC_SIZEBITS)) ? \
         ((N) * sizeof(struct egis_ioc_transfer)) : 0)
#define EGIS_IOC_MESSAGE(N) \
        _IOW(EGIS_IOC_MAGIC, 0, char[EGIS_MSGSIZE(N)])

#endif
