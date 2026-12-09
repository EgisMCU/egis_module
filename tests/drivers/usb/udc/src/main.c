/*
 * Copyright (c) 2026 Google LLC
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(udc_et171_test, LOG_LEVEL_ERR);

#include <errno.h>
#include <limits.h>
#include <stdint.h>

#include <zephyr/drivers/usb/udc.h>
#include <zephyr/net_buf.h>
#include <zephyr/usb/usb_ch9.h>
#include <zephyr/ztest.h>

#include "udc_et171_xfer.h"

#define TEST_BUF_POOL_COUNT 1U
#define TEST_BUF_SIZE       64U
#define TEST_PARTIAL_PREFIX 16U
#define TEST_EP_BULK_OUT    0x01U
#define TEST_EP_BULK_IN     0x81U

NET_BUF_POOL_DEFINE(test_udc_pool, TEST_BUF_POOL_COUNT, TEST_BUF_SIZE,
		    sizeof(struct udc_buf_info), NULL);

static const struct device fake_dev;
static const struct device *last_dev;
static struct net_buf *last_buf;
static struct net_buf *test_buf;
static int last_err;
static int submit_count;

int udc_submit_ep_event(const struct device *dev, struct net_buf *const buf, const int err)
{
	last_dev = dev;
	last_buf = buf;
	last_err = err;
	submit_count++;
	return 0;
}

static void udc_et171_xfer_before(void *fixture)
{
	ARG_UNUSED(fixture);
	last_dev = NULL;
	last_buf = NULL;
	last_err = INT_MIN;
	submit_count = 0;

	test_buf = net_buf_alloc(&test_udc_pool, K_NO_WAIT);
	zassert_not_null(test_buf);
}

static void udc_et171_xfer_after(void *fixture)
{
	ARG_UNUSED(fixture);
	if (test_buf != NULL) {
		net_buf_unref(test_buf);
		test_buf = NULL;
	}
}

ZTEST(udc_et171_xfer, test_out_exact_tailroom_succeeds)
{
	udc_et171_complete_buf(&fake_dev, TEST_EP_BULK_OUT, test_buf, TEST_BUF_SIZE);

	zassert_equal(submit_count, 1);
	zassert_equal(last_dev, &fake_dev);
	zassert_equal(last_buf, test_buf);
	zassert_equal(last_err, 0);
	zassert_equal(test_buf->len, TEST_BUF_SIZE);
}

ZTEST(udc_et171_xfer, test_out_short_transfer_below_tailroom_succeeds)
{
	udc_et171_complete_buf(&fake_dev, TEST_EP_BULK_OUT, test_buf, TEST_BUF_SIZE - 1U);

	zassert_equal(submit_count, 1);
	zassert_equal(last_dev, &fake_dev);
	zassert_equal(last_buf, test_buf);
	zassert_equal(last_err, 0);
	zassert_equal(test_buf->len, TEST_BUF_SIZE - 1U);
}

ZTEST(udc_et171_xfer, test_out_exceeding_tailroom_returns_eoverflow)
{
	/* Off-by-one above tailroom must not assert in net_buf_add(). */
	udc_et171_complete_buf(&fake_dev, TEST_EP_BULK_OUT, test_buf, TEST_BUF_SIZE + 1U);

	zassert_equal(submit_count, 1);
	zassert_equal(last_dev, &fake_dev);
	zassert_equal(last_buf, test_buf);
	zassert_equal(last_err, -EOVERFLOW);
	zassert_equal(test_buf->len, 0);
}

ZTEST(udc_et171_xfer, test_out_partial_buf_exact_remaining_tailroom_succeeds)
{
	size_t remaining_tailroom;

	net_buf_add(test_buf, TEST_PARTIAL_PREFIX);
	remaining_tailroom = net_buf_tailroom(test_buf);

	udc_et171_complete_buf(&fake_dev, USB_CONTROL_EP_OUT, test_buf, remaining_tailroom);

	zassert_equal(submit_count, 1);
	zassert_equal(last_dev, &fake_dev);
	zassert_equal(last_buf, test_buf);
	zassert_equal(last_err, 0);
	zassert_equal(test_buf->len, TEST_BUF_SIZE);
}

ZTEST(udc_et171_xfer, test_out_partial_buf_exceeding_remaining_tailroom_returns_eoverflow)
{
	size_t remaining_tailroom;

	net_buf_add(test_buf, TEST_PARTIAL_PREFIX);
	remaining_tailroom = net_buf_tailroom(test_buf);

	/* Fits in total buffer capacity, but exceeds remaining tailroom. */
	udc_et171_complete_buf(&fake_dev, USB_CONTROL_EP_OUT, test_buf, remaining_tailroom + 1U);

	zassert_equal(submit_count, 1);
	zassert_equal(last_dev, &fake_dev);
	zassert_equal(last_buf, test_buf);
	zassert_equal(last_err, -EOVERFLOW);
	zassert_equal(test_buf->len, TEST_PARTIAL_PREFIX);
}

ZTEST(udc_et171_xfer, test_out_zero_length_succeeds)
{
	udc_et171_complete_buf(&fake_dev, USB_CONTROL_EP_OUT, test_buf, 0U);

	zassert_equal(submit_count, 1);
	zassert_equal(last_dev, &fake_dev);
	zassert_equal(last_buf, test_buf);
	zassert_equal(last_err, 0);
	zassert_equal(test_buf->len, 0);
}

ZTEST(udc_et171_xfer, test_out_full_buf_zero_length_succeeds)
{
	net_buf_add(test_buf, TEST_BUF_SIZE); /* tailroom == 0 */

	udc_et171_complete_buf(&fake_dev, TEST_EP_BULK_OUT, test_buf, 0U);

	zassert_equal(submit_count, 1);
	zassert_equal(last_dev, &fake_dev);
	zassert_equal(last_buf, test_buf);
	zassert_equal(last_err, 0);
	zassert_equal(test_buf->len, TEST_BUF_SIZE);
}

ZTEST(udc_et171_xfer, test_out_full_buf_nonzero_returns_eoverflow)
{
	net_buf_add(test_buf, TEST_BUF_SIZE); /* tailroom == 0 */

	udc_et171_complete_buf(&fake_dev, TEST_EP_BULK_OUT, test_buf, 1U);

	zassert_equal(submit_count, 1);
	zassert_equal(last_dev, &fake_dev);
	zassert_equal(last_buf, test_buf);
	zassert_equal(last_err, -EOVERFLOW);
	zassert_equal(test_buf->len, TEST_BUF_SIZE);
}

ZTEST(udc_et171_xfer, test_out_uint32_max_returns_eoverflow)
{
	net_buf_add(test_buf, TEST_PARTIAL_PREFIX);

	udc_et171_complete_buf(&fake_dev, TEST_EP_BULK_OUT, test_buf, UINT32_MAX);

	zassert_equal(submit_count, 1);
	zassert_equal(last_dev, &fake_dev);
	zassert_equal(last_buf, test_buf);
	zassert_equal(last_err, -EOVERFLOW);
	zassert_equal(test_buf->len, TEST_PARTIAL_PREFIX);
}

ZTEST(udc_et171_xfer, test_out_uint16_wrap_returns_eoverflow)
{
	net_buf_add(test_buf, TEST_PARTIAL_PREFIX);

	udc_et171_complete_buf(&fake_dev, TEST_EP_BULK_OUT, test_buf,
			       (uint32_t)UINT16_MAX + 1U);

	zassert_equal(submit_count, 1);
	zassert_equal(last_dev, &fake_dev);
	zassert_equal(last_buf, test_buf);
	zassert_equal(last_err, -EOVERFLOW);
	zassert_equal(test_buf->len, TEST_PARTIAL_PREFIX);
}

ZTEST(udc_et171_xfer, test_in_ignores_tailroom_check)
{
	net_buf_add(test_buf, TEST_BUF_SIZE); /* tailroom == 0 */

	udc_et171_complete_buf(&fake_dev, TEST_EP_BULK_IN, test_buf, TEST_BUF_SIZE);

	zassert_equal(submit_count, 1);
	zassert_equal(last_dev, &fake_dev);
	zassert_equal(last_buf, test_buf);
	zassert_equal(last_err, 0);
	zassert_equal(test_buf->len, TEST_BUF_SIZE);
}

ZTEST_SUITE(udc_et171_xfer, NULL, NULL, udc_et171_xfer_before, udc_et171_xfer_after, NULL);
