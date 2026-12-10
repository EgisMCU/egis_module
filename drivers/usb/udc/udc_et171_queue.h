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

#include <et171_usb/cusbd_if.h>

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

#endif /* EGIS_UDC_ET171_QUEUE_H_ */
