/*
 * Copyright (c) 2026 Google LLC
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/irq.h>
#include <zephyr/ztest.h>

#include "udc_et171_queue.h"

#define TEST_BUF_SIZE           64U
#define TEST_DMA_LEN            48U
#define TEST_SENTINEL_LEN       0x1234U
#define TEST_SENTINEL_STREAM_ID 0xBEEFU
#define TEST_SENTINEL_STATUS    0xDEADBEEFU

static uint8_t fake_pd;
static CUSBD_Ep fake_ep;
static CUSBD_Req fake_req;
static uint8_t fake_dma_buf[TEST_BUF_SIZE];

static uint32_t stub_req_queue_result;
static size_t stub_req_queue_calls;
static bool stub_req_queue_irqs_locked;
static CUSBD_Req captured_req;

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

static const CUSBD_epOps fake_ep_ops = {
	.reqQueue = stub_req_queue,
};

static void udc_et171_queue_before(void *fixture)
{
	ARG_UNUSED(fixture);

	memset(&fake_ep, 0, sizeof(fake_ep));
	fake_ep.ops = &fake_ep_ops;

	memset(&fake_req, 0, sizeof(fake_req));
	memset(&captured_req, 0, sizeof(captured_req));

	stub_req_queue_result = 0U;
	stub_req_queue_calls = 0U;
	stub_req_queue_irqs_locked = false;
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

ZTEST_SUITE(udc_et171_queue, NULL, NULL, udc_et171_queue_before, NULL, NULL);
