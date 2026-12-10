/*
 * Copyright (c) 2026 Google LLC
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/usb/udc.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/usb/usb_ch9.h>
#include <zephyr/ztest.h>

#include "udc_et171_queue.h"

#define TEST_MAX_BUFS           4U
#define TEST_BUF_SIZE           64U
#define TEST_DMA_LEN            48U
#define TEST_EP_BULK_OUT        (USB_EP_DIR_OUT | 1U)
#define TEST_SENTINEL_LEN       0x1234U
#define TEST_SENTINEL_STREAM_ID 0xBEEFU
#define TEST_SENTINEL_STATUS    0xDEADBEEFU

NET_BUF_POOL_DEFINE(test_queue_pool, TEST_MAX_BUFS, TEST_BUF_SIZE,
		    sizeof(struct udc_buf_info), NULL);

static struct udc_data fake_data;
static struct device fake_dev;
static struct udc_ep_config ep_cfg;
static uint8_t fake_pd;
static CUSBD_Ep fake_ep;
static CUSBD_Req fake_req;
static uint8_t fake_dma_buf[TEST_BUF_SIZE];

static struct net_buf *allocated_bufs[TEST_MAX_BUFS];
static size_t allocated_count;

static uint32_t stub_req_queue_result;
static size_t stub_req_queue_calls;
static bool stub_req_queue_irqs_locked;
static CUSBD_Req captured_req;

static int stub_queue_results[TEST_MAX_BUFS];
static struct net_buf *stub_queue_bufs[TEST_MAX_BUFS];
static size_t stub_queue_calls;

static size_t stub_req_free_calls;

static struct net_buf *completed_bufs[TEST_MAX_BUFS];
static int completed_errs[TEST_MAX_BUFS];
static size_t completed_count;

static uint32_t stub_req_queue(void *pD, CUSBD_Ep *ep, CUSBD_Req *req)
{
	zassert_equal_ptr(pD, &fake_pd);
	zassert_equal_ptr(ep, &fake_ep);
	zassert_equal_ptr(req, &fake_req);
	stub_req_queue_irqs_locked = !arch_cpu_irqs_are_enabled();
	captured_req = *req;
	stub_req_queue_calls++;
	return stub_req_queue_result;
}

static void stub_req_free(void *pD, CUSBD_Ep *ep, CUSBD_Req *req)
{
	zassert_equal_ptr(pD, &fake_pd);
	zassert_equal_ptr(ep, &fake_ep);
	zassert_equal_ptr(req, &fake_req);
	stub_req_free_calls++;
}

static int stub_queue_fn(void *pD, CUSBD_Ep *ep, CUSBD_Req *req,
			 const struct udc_ep_config *cfg, struct net_buf *buf)
{
	zassert_equal_ptr(pD, &fake_pd);
	zassert_equal_ptr(ep, &fake_ep);
	zassert_equal_ptr(req, &fake_req);
	zassert_equal_ptr(cfg, &ep_cfg);
	zassert_true(stub_queue_calls < TEST_MAX_BUFS);

	size_t idx = stub_queue_calls++;

	stub_queue_bufs[idx] = buf;
	return stub_queue_results[idx];
}

static int stub_event_cb(const struct device *dev,
			 const struct udc_event *const event)
{
	zassert_equal_ptr(dev, &fake_dev);
	zassert_equal(event->type, UDC_EVT_EP_REQUEST);
	zassert_true(completed_count < TEST_MAX_BUFS);

	completed_bufs[completed_count] = event->buf;
	completed_errs[completed_count] = udc_get_buf_info(event->buf)->err;
	completed_count++;
	return 0;
}

static const CUSBD_epOps fake_ep_ops = {
	.reqQueue = stub_req_queue,
};

static const CUSBD_OBJ fake_drv = {
	.reqFree = stub_req_free,
};

static struct net_buf *alloc_queued_buf(void)
{
	zassert_true(allocated_count < TEST_MAX_BUFS);

	struct net_buf *buf = net_buf_alloc(&test_queue_pool, K_NO_WAIT);

	zassert_not_null(buf);
	allocated_bufs[allocated_count++] = buf;
	udc_buf_put(&ep_cfg, buf);
	return buf;
}

static void udc_et171_queue_before(void *fixture)
{
	ARG_UNUSED(fixture);

	memset(&fake_data, 0, sizeof(fake_data));
	fake_data.event_cb = stub_event_cb;
	fake_data.priv = &fake_pd;
	atomic_set_bit(&fake_data.status, UDC_STATUS_INITIALIZED);

	memset(&fake_dev, 0, sizeof(fake_dev));
	fake_dev.data = &fake_data;

	memset(&ep_cfg, 0, sizeof(ep_cfg));
	ep_cfg.addr = TEST_EP_BULK_OUT;
	k_fifo_init(&ep_cfg.fifo);

	memset(&fake_ep, 0, sizeof(fake_ep));
	fake_ep.ops = &fake_ep_ops;

	memset(&fake_req, 0, sizeof(fake_req));
	memset(&captured_req, 0, sizeof(captured_req));
	memset(allocated_bufs, 0, sizeof(allocated_bufs));
	allocated_count = 0U;

	stub_req_queue_result = 0U;
	stub_req_queue_calls = 0U;
	stub_req_queue_irqs_locked = false;

	memset(stub_queue_results, 0, sizeof(stub_queue_results));
	memset(stub_queue_bufs, 0, sizeof(stub_queue_bufs));
	stub_queue_calls = 0U;

	stub_req_free_calls = 0U;

	memset(completed_bufs, 0, sizeof(completed_bufs));
	memset(completed_errs, 0, sizeof(completed_errs));
	completed_count = 0U;
}

static void udc_et171_queue_after(void *fixture)
{
	ARG_UNUSED(fixture);

	while (udc_buf_get(&ep_cfg) != NULL) {
	}
	for (size_t i = 0; i < allocated_count; i++) {
		net_buf_unref(allocated_bufs[i]);
		allocated_bufs[i] = NULL;
	}
	allocated_count = 0U;
}

ZTEST(udc_et171_queue, test_submit_req_populates_fields_and_clears_stream_id)
{
	uint32_t raw_status = TEST_SENTINEL_STATUS;

	fake_req.length = TEST_SENTINEL_LEN;
	fake_req.streamId = TEST_SENTINEL_STREAM_ID;
	stub_req_queue_result = 0U;

	zassert_ok(udc_et171_submit_req(&fake_pd, &fake_ep, &fake_req,
					fake_dma_buf, TEST_DMA_LEN,
					&raw_status));
	zassert_equal(stub_req_queue_calls, 1U);
	zassert_true(stub_req_queue_irqs_locked);
	zassert_true(arch_cpu_irqs_are_enabled());
	zassert_equal(raw_status, 0U);
	zassert_equal_ptr(captured_req.buf, fake_dma_buf);
	zassert_equal(captured_req.dma, (uintptr_t)fake_dma_buf);
	zassert_equal(captured_req.length, TEST_DMA_LEN);
	zassert_equal(captured_req.streamId, 0U);
}

ZTEST(udc_et171_queue, test_submit_req_zero_len_overwrites_length)
{
	uint32_t raw_status = TEST_SENTINEL_STATUS;

	fake_req.length = TEST_SENTINEL_LEN;
	fake_req.streamId = TEST_SENTINEL_STREAM_ID;
	stub_req_queue_result = 0U;

	zassert_ok(udc_et171_submit_req(&fake_pd, &fake_ep, &fake_req,
					fake_dma_buf, 0U, &raw_status));
	zassert_equal(stub_req_queue_calls, 1U);
	zassert_equal(raw_status, 0U);
	zassert_equal_ptr(captured_req.buf, fake_dma_buf);
	zassert_equal(captured_req.dma, (uintptr_t)fake_dma_buf);
	zassert_equal(captured_req.length, 0U);
	zassert_equal(captured_req.streamId, 0U);
}

ZTEST(udc_et171_queue, test_submit_req_failure_returns_einval_and_raw_status)
{
	uint32_t raw_status = 0U;

	stub_req_queue_result = EPERM;

	zassert_equal(udc_et171_submit_req(&fake_pd, &fake_ep, &fake_req,
					   fake_dma_buf, TEST_DMA_LEN,
					   &raw_status),
		      -EINVAL);
	zassert_equal(stub_req_queue_calls, 1U);
	zassert_true(stub_req_queue_irqs_locked);
	zassert_true(arch_cpu_irqs_are_enabled());
	zassert_equal(raw_status, EPERM);
}

ZTEST(udc_et171_queue, test_submit_req_failure_with_null_raw_status)
{
	stub_req_queue_result = EPROTO;

	zassert_equal(udc_et171_submit_req(&fake_pd, &fake_ep, &fake_req,
					   fake_dma_buf, TEST_DMA_LEN, NULL),
		      -EINVAL);
	zassert_equal(stub_req_queue_calls, 1U);
}

ZTEST(udc_et171_queue, test_rearm_empty_fifo_clears_busy_and_frees_req)
{
	udc_ep_set_busy(&ep_cfg, true);

	udc_et171_rearm_epx(&fake_dev, &fake_drv, &fake_ep, &fake_req,
			    &ep_cfg, stub_queue_fn);

	zassert_equal(stub_queue_calls, 0U);
	zassert_equal(completed_count, 0U);
	zassert_false(udc_ep_is_busy(&ep_cfg));
	zassert_equal(stub_req_free_calls, 1U);
}

ZTEST(udc_et171_queue, test_rearm_first_succeeds_keeps_buf_busy_and_req)
{
	struct net_buf *buf1 = alloc_queued_buf();
	struct net_buf *buf2 = alloc_queued_buf();

	ARG_UNUSED(buf2);
	stub_queue_results[0] = 0;
	udc_ep_set_busy(&ep_cfg, true);

	udc_et171_rearm_epx(&fake_dev, &fake_drv, &fake_ep, &fake_req,
			    &ep_cfg, stub_queue_fn);

	zassert_equal(stub_queue_calls, 1U);
	zassert_equal_ptr(stub_queue_bufs[0], buf1);
	zassert_equal(completed_count, 0U);
	zassert_equal_ptr(udc_buf_peek(&ep_cfg), buf1);
	zassert_true(udc_ep_is_busy(&ep_cfg));
	zassert_equal(stub_req_free_calls, 0U);
}

ZTEST(udc_et171_queue, test_rearm_single_failure_clears_busy_and_frees_req)
{
	struct net_buf *buf1 = alloc_queued_buf();

	stub_queue_results[0] = -EINVAL;
	udc_ep_set_busy(&ep_cfg, true);

	udc_et171_rearm_epx(&fake_dev, &fake_drv, &fake_ep, &fake_req,
			    &ep_cfg, stub_queue_fn);

	zassert_equal(stub_queue_calls, 1U);
	zassert_equal(completed_count, 1U);
	zassert_equal_ptr(completed_bufs[0], buf1);
	zassert_equal(completed_errs[0], -EINVAL);
	zassert_is_null(udc_buf_peek(&ep_cfg));
	zassert_false(udc_ep_is_busy(&ep_cfg));
	zassert_equal(stub_req_free_calls, 1U);
}

ZTEST(udc_et171_queue, test_rearm_first_fails_second_succeeds)
{
	struct net_buf *buf1 = alloc_queued_buf();
	struct net_buf *buf2 = alloc_queued_buf();

	stub_queue_results[0] = -EINVAL;
	stub_queue_results[1] = 0;
	udc_ep_set_busy(&ep_cfg, true);

	udc_et171_rearm_epx(&fake_dev, &fake_drv, &fake_ep, &fake_req,
			    &ep_cfg, stub_queue_fn);

	zassert_equal(stub_queue_calls, 2U);
	zassert_equal_ptr(stub_queue_bufs[0], buf1);
	zassert_equal_ptr(stub_queue_bufs[1], buf2);
	zassert_equal(completed_count, 1U);
	zassert_equal_ptr(completed_bufs[0], buf1);
	zassert_equal(completed_errs[0], -EINVAL);
	zassert_equal_ptr(udc_buf_peek(&ep_cfg), buf2);
	zassert_true(udc_ep_is_busy(&ep_cfg));
	zassert_equal(stub_req_free_calls, 0U);
}

ZTEST(udc_et171_queue, test_rearm_all_fail_drains_in_fifo_order_and_frees_once)
{
	struct net_buf *buf1 = alloc_queued_buf();
	struct net_buf *buf2 = alloc_queued_buf();
	struct net_buf *buf3 = alloc_queued_buf();

	stub_queue_results[0] = -EINVAL;
	stub_queue_results[1] = -EIO;
	stub_queue_results[2] = -EBUSY;
	udc_ep_set_busy(&ep_cfg, true);

	udc_et171_rearm_epx(&fake_dev, &fake_drv, &fake_ep, &fake_req,
			    &ep_cfg, stub_queue_fn);

	zassert_equal(stub_queue_calls, 3U);
	zassert_equal(completed_count, 3U);
	zassert_equal_ptr(completed_bufs[0], buf1);
	zassert_equal(completed_errs[0], -EINVAL);
	zassert_equal_ptr(completed_bufs[1], buf2);
	zassert_equal(completed_errs[1], -EIO);
	zassert_equal_ptr(completed_bufs[2], buf3);
	zassert_equal(completed_errs[2], -EBUSY);
	zassert_is_null(udc_buf_peek(&ep_cfg));
	zassert_false(udc_ep_is_busy(&ep_cfg));
	zassert_equal(stub_req_free_calls, 1U);
}

ZTEST_SUITE(udc_et171_queue, NULL, NULL, udc_et171_queue_before,
	    udc_et171_queue_after, NULL);
