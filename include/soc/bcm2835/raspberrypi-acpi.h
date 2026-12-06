/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Raspberry Pi firmware mailbox on ACPI systems: the interface for drivers
 * of the auxiliary devices drivers/firmware/raspberrypi-acpi.c creates.
 */
#ifndef __SOC_RASPBERRY_ACPI_H__
#define __SOC_RASPBERRY_ACPI_H__

#include <linux/types.h>

struct auxiliary_device;
struct rpi_acpi_fw;

struct rpi_acpi_fw *rpi_acpi_fw_get(struct auxiliary_device *adev);
int rpi_acpi_fw_property(struct rpi_acpi_fw *fw, u32 tag, void *data, size_t len);

#endif /* __SOC_RASPBERRY_ACPI_H__ */
