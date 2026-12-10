/*
 * Copyright (c) 2026 Google LLC
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef EGIS_UDC_ET171_XFER_H_
#define EGIS_UDC_ET171_XFER_H_

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/drivers/usb/usb_buf.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/util.h>
#include <zephyr/usb/usb_ch9.h>

/*
 * Select the DMA buffer and transfer length for the next hardware transfer on
 * @p buf.
 *
 * For OUT endpoints, @p bounce_buf must be UDC_BUF_ALIGN-aligned with at least
 * UDC_ROUND_UP(@p mps) bytes, the returned DMA length is always a positive
 * multiple of @p mps, and direct DMA is only used when both net_buf_tail(buf)
 * and the MPS-aligned length satisfy UDC_BUF_ALIGN:
 * - tailroom < mps, or tail/length is not UDC_BUF_ALIGN-aligned: receive one
 *   full-MPS packet into @p bounce_buf (rejecting EP0 when tailroom > mps).
 * - tailroom is a non-zero multiple of mps and aligned: DMA directly into
 *   net_buf_tail(buf).
 * - tailroom > mps and not a multiple of mps: for non-control endpoints, DMA
 *   the ROUND_DOWN(tailroom, mps) prefix directly and bounce the remaining
 *   < mps tail on the follow-up transfer; for EP0, return -EINVAL because
 *   CUSBD transitions EP0 to STATUSIN after the first reqQueue() and rejects
 *   a second sequential data-stage reqQueue() (udc_ctrl_data_alloc() already
 *   rounds EP0 OUT buffers up to bMaxPacketSize0).
 */
static inline int udc_et171_prep_xfer(uint8_t ep_addr, uint16_t mps,
				      struct net_buf *buf,
				      uint8_t *bounce_buf, size_t bounce_size,
				      uint8_t **dma_buf, uint32_t *dma_len)
{
	if (buf == NULL || dma_buf == NULL || dma_len == NULL) {
		return -EINVAL;
	}

	if (USB_EP_DIR_IS_IN(ep_addr)) {
		*dma_buf = buf->data;
		*dma_len = buf->len;
		return 0;
	}

	if (mps == 0U || bounce_buf == NULL || !IS_UDC_ALIGNED(bounce_buf) ||
	    UDC_ROUND_UP(mps) > bounce_size) {
		return -EINVAL;
	}

	size_t tailroom = net_buf_tailroom(buf);
	uint8_t *tail = net_buf_tail(buf);
	size_t aligned_len = ROUND_DOWN(tailroom, mps);
	bool direct = aligned_len > 0U && IS_UDC_ALIGNED(tail) &&
		      IS_UDC_ALIGNED(aligned_len);
	size_t xfer_len = direct ? aligned_len : mps;

	if (tailroom > xfer_len && USB_EP_GET_IDX(ep_addr) == 0U) {
		return -EINVAL;
	}

	*dma_buf = direct ? tail : bounce_buf;
	*dma_len = (uint32_t)xfer_len;
	return 0;
}

/*
 * Process a completed hardware transfer (req->status == 0) for @p buf.
 *
 * Returns true when @p buf is finished and should be dequeued and submitted
 * with *err (0 on success, -EOVERFLOW if the received byte count exceeds the
 * programmed DMA length or remaining tailroom). Returns false when a
 * multi-step non-control OUT transfer filled its current request and must stay
 * queued to receive the remaining bytes.
 */
static inline bool udc_et171_finish_xfer(uint8_t ep_addr, struct net_buf *buf,
					 const uint8_t *bounce_buf,
					 const void *req_buf, uint32_t req_len,
					 uint32_t actual, int *err)
{
	if (USB_EP_DIR_IS_IN(ep_addr)) {
		*err = 0;
		return true;
	}

	if (actual > net_buf_tailroom(buf) || actual > req_len) {
		*err = -EOVERFLOW;
		return true;
	}

	*err = 0;
	if (actual == 0U) {
		return true;
	}

	if (bounce_buf != NULL && req_buf == bounce_buf) {
		net_buf_add_mem(buf, bounce_buf, actual);
	} else {
		net_buf_add(buf, actual);
	}

	if (USB_EP_GET_IDX(ep_addr) != 0U &&
	    actual == req_len &&
	    net_buf_tailroom(buf) > 0U) {
		return false;
	}

	return true;
}

#endif /* EGIS_UDC_ET171_XFER_H_ */
