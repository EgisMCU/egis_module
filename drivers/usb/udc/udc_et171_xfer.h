/*
 * Copyright (c) 2026 Google LLC
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef EGIS_UDC_ET171_XFER_H_
#define EGIS_UDC_ET171_XFER_H_

#include <errno.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/logging/log.h>
#include <zephyr/net_buf.h>
#include <zephyr/usb/usb_ch9.h>

#include "udc_common.h"

/*
 * Complete a UDC transfer buffer after a successful hardware transfer.
 * Callers must register or declare a Zephyr log module before including
 * this header.
 */
static inline void udc_et171_complete_buf(const struct device *dev, uint8_t ep_addr,
					  struct net_buf *buf, uint32_t actual)
{
	if (USB_EP_DIR_IS_OUT(ep_addr)) {
		size_t tailroom = net_buf_tailroom(buf);

		if (actual > tailroom) {
			LOG_ERR("ep%02X OUT overflow: %u > %zu",
				ep_addr, actual, tailroom);
			udc_submit_ep_event(dev, buf, -EOVERFLOW);
			return;
		}
		net_buf_add(buf, actual);
	}
	udc_submit_ep_event(dev, buf, 0);
}

#endif /* EGIS_UDC_ET171_XFER_H_ */
