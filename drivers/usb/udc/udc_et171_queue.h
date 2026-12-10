/*
 * Copyright (c) 2026 Google LLC
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef EGIS_UDC_ET171_QUEUE_H_
#define EGIS_UDC_ET171_QUEUE_H_

#include <errno.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/irq.h>
#include <zephyr/net_buf.h>

#include <et171_usb/cusbd_if.h>

#include "udc_common.h"

typedef int (*udc_et171_queue_fn_t)(void *pD, struct CUSBD_Ep *ep,
				    struct CUSBD_Req *req,
				    const struct udc_ep_config *cfg,
				    struct net_buf *buf);

/*
 * Populate @p req for a DMA transfer of @p dma_len bytes at @p dma_buf and
 * submit it via ep->ops->reqQueue() with interrupts locked.
 *
 * Returns 0 on success, or -EINVAL on a non-zero CUSBD status (storing the raw
 * status in @p raw_status when non-NULL).
 */
static inline int udc_et171_submit_req(void *pD, CUSBD_Ep *ep, CUSBD_Req *req,
				       uint8_t *dma_buf, uint32_t dma_len,
				       uint32_t *raw_status)
{
	req->buf = dma_buf;
	req->dma = (uintptr_t)dma_buf;
	req->length = dma_len;
	req->streamId = 0U;

	unsigned int key = irq_lock();
	uint32_t status = ep->ops->reqQueue(pD, ep, req);

	irq_unlock(key);

	if (raw_status != NULL) {
		*raw_status = status;
	}

	return (status == 0U) ? 0 : -EINVAL;
}

/*
 * Re-arm a non-control endpoint with the next queued buffer using @p queue_fn.
 *
 * On submission failure, dequeue and complete the failed buffer with its error
 * and try subsequent queued buffers. Marks @p cfg idle and frees @p req only
 * once no transfer remains active.
 */
static inline void udc_et171_rearm_epx(const struct device *dev,
				       const CUSBD_OBJ *drv,
				       CUSBD_Ep *ep, CUSBD_Req *req,
				       struct udc_ep_config *cfg,
				       udc_et171_queue_fn_t queue_fn)
{
	void *pD = udc_get_private(dev);
	struct net_buf *buf;

	while ((buf = udc_buf_peek(cfg)) != NULL) {
		int ret = queue_fn(pD, ep, req, cfg, buf);

		if (ret == 0) {
			return;
		}
		buf = udc_buf_get(cfg);
		udc_submit_ep_event(dev, buf, ret);
	}

	udc_ep_set_busy(cfg, false);
	drv->reqFree(pD, ep, req);
}

#endif /* EGIS_UDC_ET171_QUEUE_H_ */
