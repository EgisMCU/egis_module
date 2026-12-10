/*
 * Copyright (c) 2026 Google LLC
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <limits.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/drivers/usb/udc.h>
#include <zephyr/net_buf.h>
#include <zephyr/usb/usb_ch9.h>
#include <zephyr/ztest.h>

#include "udc_et171_xfer.h"

#define TEST_BUF_POOL_COUNT   1U
#define TEST_MPS              64U
#define TEST_NON_POW2_MPS     48U
#define TEST_UNALIGNED_MPS    6U
#define TEST_MAX_BUF_SIZE     512U
#define TEST_CANARY_SIZE      64U
#define TEST_CANARY_BYTE      0xA5U
#define TEST_PATTERN_PREFIX   0x77U
#define TEST_PATTERN_PHASE1   0x11U
#define TEST_PATTERN_PHASE2   0x22U
#define TEST_PATTERN_UNREAD   0xEEU
#define TEST_PATTERN_OVERFLOW 0xDEU
#define TEST_SPLIT_SIZE       464U /* 7 * 64 + 16 (528 - 64 continuation) */
#define TEST_SPLIT_PREFIX     448U /* 7 * 64 */
#define TEST_SPLIT_TAIL       16U
#define TEST_EP_BULK_OUT      (USB_EP_DIR_OUT | 1U)
#define TEST_EP_BULK_IN       (USB_EP_DIR_IN | 1U)

NET_BUF_POOL_DEFINE(test_udc_pool, TEST_BUF_POOL_COUNT, 0,
		    sizeof(struct udc_buf_info), NULL);

static uint8_t __aligned(UDC_BUF_ALIGN)
	backing_buf[TEST_MAX_BUF_SIZE + TEST_CANARY_SIZE];
static uint8_t __aligned(UDC_BUF_ALIGN) bounce_buf[TEST_MPS];
static struct net_buf *test_buf;

static struct net_buf *alloc_test_buf(size_t size)
{
	zassert_true(size <= TEST_MAX_BUF_SIZE);
	zassert_is_null(test_buf);

	test_buf = net_buf_alloc_with_data(&test_udc_pool, backing_buf, size,
					   K_NO_WAIT);
	zassert_not_null(test_buf);
	test_buf->len = 0U;
	return test_buf;
}

static void assert_filled(const uint8_t *ptr, size_t len, uint8_t expected)
{
	for (size_t i = 0; i < len; i++) {
		zassert_equal(ptr[i], expected,
			      "byte mismatch at offset %zu: got 0x%02x want 0x%02x",
			      i, ptr[i], expected);
	}
}

static void assert_canary_intact(size_t offset)
{
	assert_filled(&backing_buf[offset], sizeof(backing_buf) - offset,
		      TEST_CANARY_BYTE);
}

static void udc_et171_xfer_before(void *fixture)
{
	ARG_UNUSED(fixture);
	memset(backing_buf, TEST_CANARY_BYTE, sizeof(backing_buf));
	memset(bounce_buf, 0, sizeof(bounce_buf));
	test_buf = NULL;
}

static void udc_et171_xfer_after(void *fixture)
{
	ARG_UNUSED(fixture);
	if (test_buf != NULL) {
		net_buf_unref(test_buf);
		test_buf = NULL;
	}
}

ZTEST(udc_et171_xfer, test_prep_out_invalid_args_returns_einval)
{
	struct net_buf *buf = alloc_test_buf(TEST_MPS);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;

	zassert_equal(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, NULL,
					  bounce_buf, sizeof(bounce_buf),
					  &dma_buf, &dma_len),
		      -EINVAL);
	zassert_equal(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
					  bounce_buf, sizeof(bounce_buf),
					  NULL, &dma_len),
		      -EINVAL);
	zassert_equal(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
					  bounce_buf, sizeof(bounce_buf),
					  &dma_buf, NULL),
		      -EINVAL);
	zassert_equal(udc_et171_prep_xfer(TEST_EP_BULK_OUT, 0U, buf,
					  bounce_buf, sizeof(bounce_buf),
					  &dma_buf, &dma_len),
		      -EINVAL);
	zassert_equal(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
					  NULL, sizeof(bounce_buf),
					  &dma_buf, &dma_len),
		      -EINVAL);
	zassert_equal(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_SPLIT_TAIL, buf,
					  &bounce_buf[1],
					  sizeof(bounce_buf) - 1U,
					  &dma_buf, &dma_len),
		      -EINVAL);
	zassert_equal(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS + 1U, buf,
					  bounce_buf, sizeof(bounce_buf),
					  &dma_buf, &dma_len),
		      -EINVAL);
	zassert_equal(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_UNALIGNED_MPS,
					  buf, bounce_buf,
					  UDC_ROUND_UP(TEST_UNALIGNED_MPS) - 1U,
					  &dma_buf, &dma_len),
		      -EINVAL);
}

ZTEST(udc_et171_xfer, test_prep_out_ep0_unaligned_gt_mps_returns_einval)
{
	struct net_buf *buf = alloc_test_buf(TEST_MPS + TEST_SPLIT_TAIL);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;

	zassert_equal(udc_et171_prep_xfer(USB_CONTROL_EP_OUT, TEST_MPS, buf,
					  bounce_buf, sizeof(bounce_buf),
					  &dma_buf, &dma_len),
		      -EINVAL);
}

ZTEST(udc_et171_xfer, test_ep0_out_aligned_multi_mps_direct_succeeds)
{
	const size_t size = 2U * TEST_MPS;
	struct net_buf *buf = alloc_test_buf(size);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	zassert_ok(udc_et171_prep_xfer(USB_CONTROL_EP_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_equal_ptr(dma_buf, backing_buf);
	zassert_equal(dma_len, size);

	memset(dma_buf, TEST_PATTERN_PHASE1, size);
	zassert_true(udc_et171_finish_xfer(USB_CONTROL_EP_OUT, buf, bounce_buf,
					   dma_buf, dma_len, size, &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, size);
	assert_filled(backing_buf, size, TEST_PATTERN_PHASE1);
	assert_canary_intact(size);
}

ZTEST(udc_et171_xfer, test_ep0_out_sub_mps_bounced_succeeds)
{
	struct net_buf *buf = alloc_test_buf(TEST_SPLIT_TAIL);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	zassert_ok(udc_et171_prep_xfer(USB_CONTROL_EP_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_equal_ptr(dma_buf, bounce_buf);
	zassert_equal(dma_len, TEST_MPS);

	memset(bounce_buf, TEST_PATTERN_PHASE1, TEST_SPLIT_TAIL);
	memset(&bounce_buf[TEST_SPLIT_TAIL], TEST_PATTERN_UNREAD,
	       TEST_MPS - TEST_SPLIT_TAIL);

	zassert_true(udc_et171_finish_xfer(USB_CONTROL_EP_OUT, buf, bounce_buf,
					   dma_buf, dma_len, TEST_SPLIT_TAIL,
					   &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, TEST_SPLIT_TAIL);
	assert_filled(backing_buf, TEST_SPLIT_TAIL, TEST_PATTERN_PHASE1);
	assert_canary_intact(TEST_SPLIT_TAIL);
}

ZTEST(udc_et171_xfer, test_ep0_out_sub_mps_bounced_overflow_returns_eoverflow)
{
	struct net_buf *buf = alloc_test_buf(TEST_SPLIT_TAIL);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	zassert_ok(udc_et171_prep_xfer(USB_CONTROL_EP_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_equal_ptr(dma_buf, bounce_buf);
	zassert_equal(dma_len, TEST_MPS);

	memset(bounce_buf, TEST_PATTERN_OVERFLOW, TEST_MPS);
	zassert_true(udc_et171_finish_xfer(USB_CONTROL_EP_OUT, buf, bounce_buf,
					   dma_buf, dma_len, TEST_MPS, &err));
	zassert_equal(err, -EOVERFLOW);
	zassert_equal(buf->len, 0U);
	assert_canary_intact(0U);
}

ZTEST(udc_et171_xfer, test_out_sub_mps_off_by_one_returns_eoverflow)
{
	struct net_buf *buf = alloc_test_buf(TEST_SPLIT_TAIL);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	memset(bounce_buf, TEST_PATTERN_OVERFLOW, TEST_SPLIT_TAIL + 1U);

	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   dma_buf, dma_len,
					   TEST_SPLIT_TAIL + 1U, &err));
	zassert_equal(err, -EOVERFLOW);
	zassert_equal(buf->len, 0U);
	assert_canary_intact(0U);
}

ZTEST(udc_et171_xfer, test_out_tailroom_mps_minus_one_bounces)
{
	const size_t size = TEST_MPS - 1U;
	struct net_buf *buf = alloc_test_buf(size);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_equal_ptr(dma_buf, bounce_buf);
	zassert_equal(dma_len, TEST_MPS);

	memset(bounce_buf, TEST_PATTERN_PHASE1, size);
	bounce_buf[size] = TEST_PATTERN_UNREAD;
	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   dma_buf, dma_len, size, &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, size);
	assert_filled(backing_buf, size, TEST_PATTERN_PHASE1);
	assert_canary_intact(size);
}

ZTEST(udc_et171_xfer, test_out_exact_mps_direct_succeeds)
{
	struct net_buf *buf = alloc_test_buf(TEST_MPS);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_equal_ptr(dma_buf, backing_buf);
	zassert_equal(dma_len, TEST_MPS);

	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   dma_buf, dma_len, TEST_MPS, &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, TEST_MPS);
	assert_canary_intact(TEST_MPS);
}

ZTEST(udc_et171_xfer, test_epx_out_tailroom_mps_plus_one_splits)
{
	const size_t size = TEST_MPS + 1U;
	struct net_buf *buf = alloc_test_buf(size);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_equal_ptr(dma_buf, backing_buf);
	zassert_equal(dma_len, TEST_MPS);

	memset(dma_buf, TEST_PATTERN_PHASE1, TEST_MPS);
	zassert_false(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					    dma_buf, dma_len, TEST_MPS, &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, TEST_MPS);

	err = INT_MIN;
	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_equal_ptr(dma_buf, bounce_buf);
	zassert_equal(dma_len, TEST_MPS);

	bounce_buf[0] = TEST_PATTERN_PHASE2;
	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   dma_buf, dma_len, 1U, &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, size);
	assert_filled(backing_buf, TEST_MPS, TEST_PATTERN_PHASE1);
	zassert_equal(backing_buf[TEST_MPS], TEST_PATTERN_PHASE2);
	assert_canary_intact(size);
}

ZTEST(udc_et171_xfer, test_out_short_direct_succeeds)
{
	struct net_buf *buf = alloc_test_buf(TEST_MPS);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   dma_buf, dma_len, TEST_MPS - 1U,
					   &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, TEST_MPS - 1U);
}

ZTEST(udc_et171_xfer, test_out_direct_exceeding_req_len_returns_eoverflow)
{
	struct net_buf *buf = alloc_test_buf(TEST_MPS);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   dma_buf, dma_len, TEST_MPS + 1U,
					   &err));
	zassert_equal(err, -EOVERFLOW);
	zassert_equal(buf->len, 0U);
}

ZTEST(udc_et171_xfer, test_epx_split_464_normal_two_phase_succeeds)
{
	struct net_buf *buf = alloc_test_buf(TEST_SPLIT_SIZE);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	/* Phase 1: direct MPS-aligned prefix (448 bytes). */
	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_equal_ptr(dma_buf, backing_buf);
	zassert_equal(dma_len, TEST_SPLIT_PREFIX);

	memset(dma_buf, TEST_PATTERN_PHASE1, TEST_SPLIT_PREFIX);
	zassert_false(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					    dma_buf, dma_len, TEST_SPLIT_PREFIX,
					    &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, TEST_SPLIT_PREFIX);
	zassert_equal(net_buf_tailroom(buf), TEST_SPLIT_TAIL);

	/* Phase 2: bounced tail (16 bytes expected in a 64-byte DMA slot). */
	err = INT_MIN;
	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_equal_ptr(dma_buf, bounce_buf);
	zassert_equal(dma_len, TEST_MPS);

	memset(bounce_buf, TEST_PATTERN_PHASE2, TEST_SPLIT_TAIL);
	memset(&bounce_buf[TEST_SPLIT_TAIL], TEST_PATTERN_UNREAD,
	       TEST_MPS - TEST_SPLIT_TAIL);
	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   dma_buf, dma_len, TEST_SPLIT_TAIL,
					   &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, TEST_SPLIT_SIZE);
	assert_filled(backing_buf, TEST_SPLIT_PREFIX, TEST_PATTERN_PHASE1);
	assert_filled(&backing_buf[TEST_SPLIT_PREFIX], TEST_SPLIT_TAIL,
		      TEST_PATTERN_PHASE2);
	assert_canary_intact(TEST_SPLIT_SIZE);
}

ZTEST(udc_et171_xfer, test_epx_split_464_babble_tail_returns_eoverflow)
{
	struct net_buf *buf = alloc_test_buf(TEST_SPLIT_SIZE);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	memset(dma_buf, TEST_PATTERN_PHASE1, TEST_SPLIT_PREFIX);
	zassert_false(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					    dma_buf, dma_len, TEST_SPLIT_PREFIX,
					    &err));
	zassert_equal(err, 0);

	/* Full 64-byte final packet exceeds the 16-byte tailroom. */
	err = INT_MIN;
	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_equal_ptr(dma_buf, bounce_buf);
	zassert_equal(dma_len, TEST_MPS);

	memset(dma_buf, TEST_PATTERN_OVERFLOW, TEST_MPS);
	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   dma_buf, dma_len, TEST_MPS, &err));
	zassert_equal(err, -EOVERFLOW);
	zassert_equal(buf->len, TEST_SPLIT_PREFIX);
	assert_filled(backing_buf, TEST_SPLIT_PREFIX, TEST_PATTERN_PHASE1);
	assert_canary_intact(TEST_SPLIT_PREFIX);
}

ZTEST(udc_et171_xfer, test_epx_split_464_phase1_short_packet_finishes_early)
{
	const uint32_t short_len = 300U;
	struct net_buf *buf = alloc_test_buf(TEST_SPLIT_SIZE);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   dma_buf, dma_len, short_len, &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, short_len);
}

ZTEST(udc_et171_xfer, test_epx_split_464_phase1_zlp_after_mps_finishes_early)
{
	struct net_buf *buf = alloc_test_buf(TEST_SPLIT_SIZE);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	/* Multiple of MPS, yet less than req_len (terminated by ZLP). */
	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   dma_buf, dma_len, TEST_MPS, &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, TEST_MPS);
}

ZTEST(udc_et171_xfer, test_epx_split_464_phase1_overflow_above_req_len)
{
	struct net_buf *buf = alloc_test_buf(TEST_SPLIT_SIZE);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	/* Fits in total tailroom (464), but exceeds programmed req_len (448). */
	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   dma_buf, dma_len,
					   TEST_SPLIT_PREFIX + 1U, &err));
	zassert_equal(err, -EOVERFLOW);
	zassert_equal(buf->len, 0U);
}

ZTEST(udc_et171_xfer, test_epx_split_464_phase2_zlp_succeeds)
{
	struct net_buf *buf = alloc_test_buf(TEST_SPLIT_SIZE);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_false(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					    dma_buf, dma_len, TEST_SPLIT_PREFIX,
					    &err));
	zassert_equal(err, 0);

	err = INT_MIN;
	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   dma_buf, dma_len, 0U, &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, TEST_SPLIT_PREFIX);
	assert_canary_intact(TEST_SPLIT_PREFIX);
}

ZTEST(udc_et171_xfer, test_epx_split_non_power_of_two_mps)
{
	const size_t total = 100U; /* 2 * 48 + 4 */
	const uint32_t prefix = 2U * TEST_NON_POW2_MPS;
	const uint32_t tail = total - prefix;
	struct net_buf *buf = alloc_test_buf(total);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_NON_POW2_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_equal_ptr(dma_buf, backing_buf);
	zassert_equal(dma_len, prefix);

	memset(dma_buf, TEST_PATTERN_PHASE1, prefix);
	zassert_false(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					    dma_buf, dma_len, prefix, &err));
	zassert_equal(err, 0);

	err = INT_MIN;
	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_NON_POW2_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_equal_ptr(dma_buf, bounce_buf);
	zassert_equal(dma_len, TEST_NON_POW2_MPS);

	memset(bounce_buf, TEST_PATTERN_PHASE2, tail);
	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   dma_buf, dma_len, tail, &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, total);
	assert_filled(backing_buf, prefix, TEST_PATTERN_PHASE1);
	assert_filled(&backing_buf[prefix], tail, TEST_PATTERN_PHASE2);
	assert_canary_intact(total);
}

ZTEST(udc_et171_xfer, test_out_partial_buf_aligned_tail_uses_net_buf_tail)
{
	const size_t prefix = UDC_BUF_ALIGN;
	const size_t total = prefix + TEST_MPS;
	struct net_buf *buf = alloc_test_buf(total);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	memset(net_buf_add(buf, prefix), TEST_PATTERN_PREFIX, prefix);

	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_equal_ptr(dma_buf, &backing_buf[prefix]);
	zassert_equal(dma_len, TEST_MPS);

	memset(dma_buf, TEST_PATTERN_PHASE1, TEST_MPS);
	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   dma_buf, dma_len, TEST_MPS, &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, total);
	assert_filled(backing_buf, prefix, TEST_PATTERN_PREFIX);
	assert_filled(&backing_buf[prefix], TEST_MPS, TEST_PATTERN_PHASE1);
	assert_canary_intact(total);
}

ZTEST(udc_et171_xfer, test_out_partial_buf_unaligned_tail_bounces_multi_packet)
{
	const size_t prefix = 1U;
	const size_t total = prefix + TEST_MPS + TEST_SPLIT_TAIL;
	struct net_buf *buf = alloc_test_buf(total);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	memset(net_buf_add(buf, prefix), TEST_PATTERN_PREFIX, prefix);

	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_equal_ptr(dma_buf, bounce_buf);
	zassert_equal(dma_len, TEST_MPS);

	memset(bounce_buf, TEST_PATTERN_PHASE1, TEST_MPS);
	zassert_false(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					    dma_buf, dma_len, TEST_MPS, &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, prefix + TEST_MPS);

	err = INT_MIN;
	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_equal_ptr(dma_buf, bounce_buf);
	zassert_equal(dma_len, TEST_MPS);

	memset(bounce_buf, TEST_PATTERN_PHASE2, TEST_SPLIT_TAIL);
	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   dma_buf, dma_len, TEST_SPLIT_TAIL,
					   &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, total);
	assert_filled(backing_buf, prefix, TEST_PATTERN_PREFIX);
	assert_filled(&backing_buf[prefix], TEST_MPS, TEST_PATTERN_PHASE1);
	assert_filled(&backing_buf[prefix + TEST_MPS], TEST_SPLIT_TAIL,
		      TEST_PATTERN_PHASE2);
	assert_canary_intact(total);
}

ZTEST(udc_et171_xfer, test_ep0_out_unaligned_tail_eq_mps_bounces)
{
	const size_t prefix = 1U;
	const size_t total = prefix + TEST_MPS;
	struct net_buf *buf = alloc_test_buf(total);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	memset(net_buf_add(buf, prefix), TEST_PATTERN_PREFIX, prefix);

	zassert_ok(udc_et171_prep_xfer(USB_CONTROL_EP_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_equal_ptr(dma_buf, bounce_buf);
	zassert_equal(dma_len, TEST_MPS);

	memset(bounce_buf, TEST_PATTERN_PHASE1, TEST_MPS);
	zassert_true(udc_et171_finish_xfer(USB_CONTROL_EP_OUT, buf, bounce_buf,
					   dma_buf, dma_len, TEST_MPS, &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, total);
	assert_filled(backing_buf, prefix, TEST_PATTERN_PREFIX);
	assert_filled(&backing_buf[prefix], TEST_MPS, TEST_PATTERN_PHASE1);
	assert_canary_intact(total);
}

ZTEST(udc_et171_xfer, test_ep0_out_unaligned_tail_gt_mps_returns_einval)
{
	const size_t prefix = 1U;
	struct net_buf *buf = alloc_test_buf(prefix + 2U * TEST_MPS);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;

	net_buf_add(buf, prefix);

	zassert_equal(udc_et171_prep_xfer(USB_CONTROL_EP_OUT, TEST_MPS, buf,
					  bounce_buf, sizeof(bounce_buf),
					  &dma_buf, &dma_len),
		      -EINVAL);
}

ZTEST(udc_et171_xfer, test_out_unaligned_direct_len_bounces)
{
	struct net_buf *buf = alloc_test_buf(TEST_UNALIGNED_MPS);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	/* Pins !IS_UDC_ALIGNED(aligned_len) so trailing cache lines stay safe. */
	zassert_false(IS_UDC_ALIGNED(TEST_UNALIGNED_MPS));
	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_UNALIGNED_MPS,
				       buf, bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_equal_ptr(dma_buf, bounce_buf);
	zassert_equal(dma_len, TEST_UNALIGNED_MPS);

	memset(bounce_buf, TEST_PATTERN_PHASE1, TEST_UNALIGNED_MPS);
	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   dma_buf, dma_len, TEST_UNALIGNED_MPS,
					   &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, TEST_UNALIGNED_MPS);
	assert_filled(backing_buf, TEST_UNALIGNED_MPS, TEST_PATTERN_PHASE1);
	assert_canary_intact(TEST_UNALIGNED_MPS);
}

ZTEST(udc_et171_xfer, test_out_zero_tailroom_bounced_zlp_succeeds)
{
	struct net_buf *buf = alloc_test_buf(TEST_MPS);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	net_buf_add(buf, TEST_MPS); /* tailroom == 0 */

	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_equal_ptr(dma_buf, bounce_buf);
	zassert_equal(dma_len, TEST_MPS);

	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   dma_buf, dma_len, 0U, &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, TEST_MPS);
	assert_canary_intact(TEST_MPS);
}

ZTEST(udc_et171_xfer, test_out_zero_tailroom_bounced_nonzero_returns_eoverflow)
{
	struct net_buf *buf = alloc_test_buf(TEST_MPS);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	net_buf_add(buf, TEST_MPS); /* tailroom == 0 */

	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_OUT, TEST_MPS, buf,
				       bounce_buf, sizeof(bounce_buf),
				       &dma_buf, &dma_len));
	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   dma_buf, dma_len, 1U, &err));
	zassert_equal(err, -EOVERFLOW);
	zassert_equal(buf->len, TEST_MPS);
	assert_canary_intact(TEST_MPS);
}

ZTEST(udc_et171_xfer, test_out_bounced_uint32_max_returns_eoverflow)
{
	const size_t prefix = 16U;
	struct net_buf *buf = alloc_test_buf(TEST_MPS);
	int err = INT_MIN;

	net_buf_add(buf, prefix);

	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   bounce_buf, TEST_MPS, UINT32_MAX,
					   &err));
	zassert_equal(err, -EOVERFLOW);
	zassert_equal(buf->len, prefix);
}

ZTEST(udc_et171_xfer, test_out_direct_uint16_wrap_returns_eoverflow)
{
	const size_t prefix = 16U;
	struct net_buf *buf = alloc_test_buf(TEST_MPS);
	int err = INT_MIN;

	net_buf_add(buf, prefix);

	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   net_buf_tail(buf), TEST_MPS - prefix,
					   (uint32_t)UINT16_MAX + 1U, &err));
	zassert_equal(err, -EOVERFLOW);
	zassert_equal(buf->len, prefix);
}

ZTEST(udc_et171_xfer, test_ep0_out_finish_never_continues_with_tailroom)
{
	struct net_buf *buf = alloc_test_buf(2U * TEST_MPS);
	int err = INT_MIN;

	/* Pins USB_EP_GET_IDX(ep_addr) != 0U guard in udc_et171_finish_xfer(). */
	zassert_true(udc_et171_finish_xfer(USB_CONTROL_EP_OUT, buf, bounce_buf,
					   backing_buf, TEST_MPS, TEST_MPS,
					   &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, TEST_MPS);
}

ZTEST(udc_et171_xfer, test_epx_out_finish_zero_req_len_does_not_loop)
{
	struct net_buf *buf = alloc_test_buf(TEST_MPS);
	int err = INT_MIN;

	/* Pins actual == 0U early return against re-queueing when req_len == 0. */
	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_OUT, buf, bounce_buf,
					   backing_buf, 0U, 0U, &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, 0U);
}

ZTEST(udc_et171_xfer, test_in_transfer_uses_data_and_ignores_tailroom)
{
	struct net_buf *buf = alloc_test_buf(TEST_MPS);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = 0U;
	int err = INT_MIN;

	net_buf_add(buf, TEST_MPS); /* tailroom == 0 */

	zassert_ok(udc_et171_prep_xfer(TEST_EP_BULK_IN, TEST_MPS, buf,
				       NULL, 0U, &dma_buf, &dma_len));
	zassert_equal_ptr(dma_buf, backing_buf);
	zassert_equal(dma_len, TEST_MPS);

	zassert_true(udc_et171_finish_xfer(TEST_EP_BULK_IN, buf, NULL,
					   dma_buf, dma_len, TEST_MPS, &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, TEST_MPS);
}

ZTEST(udc_et171_xfer, test_ep0_in_zlp_succeeds)
{
	struct net_buf *buf = alloc_test_buf(TEST_MPS);
	uint8_t *dma_buf = NULL;
	uint32_t dma_len = UINT32_MAX;
	int err = INT_MIN;

	zassert_ok(udc_et171_prep_xfer(USB_CONTROL_EP_IN, TEST_MPS, buf,
				       NULL, 0U, &dma_buf, &dma_len));
	zassert_equal_ptr(dma_buf, backing_buf);
	zassert_equal(dma_len, 0U);

	zassert_true(udc_et171_finish_xfer(USB_CONTROL_EP_IN, buf, NULL,
					   dma_buf, dma_len, 0U, &err));
	zassert_equal(err, 0);
	zassert_equal(buf->len, 0U);
}

ZTEST_SUITE(udc_et171_xfer, NULL, NULL, udc_et171_xfer_before,
	    udc_et171_xfer_after, NULL);
