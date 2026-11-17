/* Host-side tests for the API-independent DaynaPORT protocol core. */

#include <assert.h>
#include <string.h>

#include "../win10-11/shared/daynaport.h"

struct capture {
	int count;
	int last_len;
	unsigned char last[ SCSILINK_RX_MAXREC ];
};

static void capture_frame(void *ctx, const unsigned char *frame, int len)
{
	struct capture *capture = (struct capture *)ctx;

	capture->count++;
	capture->last_len = len;
	memcpy(capture->last, frame, (size_t)len);
}

static void put_record(unsigned char *buf, int len, unsigned char flags,
			       unsigned char seed)
{
	int i;

	buf[0] = (unsigned char)((len >> 8) & 0xff);
	buf[1] = (unsigned char)(len & 0xff);
	buf[2] = 0;
	buf[3] = 0;
	buf[4] = 0;
	buf[5] = flags;
	for (i = 0; i < len; i++)
		buf[SCSILINK_RX_HDR + i] = (unsigned char)(seed + i);
}

static void test_classic_parser(void)
{
	unsigned char buf[2 * (SCSILINK_RX_HDR + 64)];
	struct capture capture;
	struct daynaport_rx_diag diag;
	int errors = 0;
	int unicast = 0;
	int used;

	memset(&capture, 0, sizeof(capture));
	memset(buf, 0, sizeof(buf));
	put_record(buf, 64, 0, 0x10);
	used = SCSILINK_RX_HDR + 64;
	put_record(buf + used, SCSILINK_MINFRAME, 0, 0x80);
	used += SCSILINK_RX_HDR + SCSILINK_MINFRAME;

	assert(daynaport_rx_parse(buf, used, capture_frame, &capture,
				 &errors, &unicast, &diag) == 2);
	assert(errors == 0);
	assert(capture.count == 2);
	assert(capture.last_len == SCSILINK_MINFRAME);
	assert(unicast == 2);

	memset(&capture, 0, sizeof(capture));
	memset(buf, 0, sizeof(buf));
	put_record(buf, SCSILINK_MINFRAME - 1, 0, 0x20);
	assert(daynaport_rx_parse(buf, sizeof(buf), capture_frame, &capture,
				 &errors, &unicast, &diag) == 0);
	assert(errors == 1);
	assert(capture.count == 0);
}

static void test_chunk_reassembly(void)
{
	unsigned char first[SCSILINK_RX_HDR + 32];
	unsigned char second[SCSILINK_RX_HDR + 32];
	unsigned char reasm[SCSILINK_RX_MAXREC];
	struct capture capture;
	int reasm_len = 0;
	int errors = 0;
	int unicast = 0;

	memset(&capture, 0, sizeof(capture));
	memset(reasm, 0, sizeof(reasm));
	put_record(first, 32, SCSILINK_RECV_CHUNK_FLAG, 0x40);
	put_record(second, 32, 0, 0x60);

	assert(daynaport_rx_chunk(first, sizeof(first), reasm,
					 sizeof(reasm), &reasm_len, capture_frame,
					 &capture, &errors, &unicast) ==
		       DAYNAPORT_CHUNK_MORE);
	assert(reasm_len == 32);
	assert(daynaport_rx_chunk(second, sizeof(second), reasm,
					 sizeof(reasm), &reasm_len, capture_frame,
					 &capture, &errors, &unicast) ==
		       DAYNAPORT_CHUNK_DONE);
	assert(reasm_len == 0);
	assert(capture.count == 1);
	assert(capture.last_len == 60);
	assert(unicast == 1);
}

static void test_chunk_errors(void)
{
	unsigned char record[SCSILINK_RX_HDR + 64];
	unsigned char reasm[32];
	struct capture capture;
	int reasm_len = 0;
	int errors = 0;
	int unicast = 0;

	memset(&capture, 0, sizeof(capture));
	put_record(record, 64, SCSILINK_RECV_CHUNK_FLAG, 0x10);
	assert(daynaport_rx_chunk(record, sizeof(record), reasm,
					 sizeof(reasm), &reasm_len, capture_frame,
					 &capture, &errors, &unicast) ==
		       DAYNAPORT_CHUNK_ERROR);
	assert(reasm_len == 0);
	assert(errors == 1);
	assert(capture.count == 0);

	assert(daynaport_rx_chunk(record, SCSILINK_RX_HDR - 1, reasm,
					 sizeof(reasm), &reasm_len, capture_frame,
					 &capture, &errors, &unicast) ==
		       DAYNAPORT_CHUNK_EMPTY);
}

static void test_chunk_short_frame(void)
{
	unsigned char record[SCSILINK_RX_HDR + SCSILINK_MINFRAME];
	unsigned char reasm[SCSILINK_MINFRAME];
	struct capture capture;
	int reasm_len = 0;
	int errors = 0;
	int unicast = 0;

	memset(&capture, 0, sizeof(capture));
	put_record(record, SCSILINK_MINFRAME, 0, 0x70);
	assert(daynaport_rx_chunk(record, sizeof(record), reasm,
					 sizeof(reasm), &reasm_len, capture_frame,
					 &capture, &errors, &unicast) ==
		       DAYNAPORT_CHUNK_DONE);
	assert(errors == 0);
	assert(capture.count == 1);
	assert(capture.last_len == SCSILINK_MINFRAME);
	assert(unicast == 1);
}

static void test_poll_policy(void)
{
	int fast_left = 0;

	assert(daynaport_poll_fast(1, &fast_left, 3) != 0);
	assert(fast_left == 3);
	assert(daynaport_poll_fast(0, &fast_left, 3) != 0);
	assert(fast_left == 2);
	assert(daynaport_poll_fast(0, &fast_left, 3) != 0);
	assert(daynaport_poll_fast(0, &fast_left, 3) == 0);
	assert(fast_left == 0);
}

static void test_cdb_builder(void)
{
	unsigned char cdb[6];

	daynaport_cdb6(cdb, SCSILINK_CMD_SEND, 0x123, SCSILINK_SEND_FLAG);
	assert(cdb[0] == SCSILINK_CMD_SEND);
	assert(cdb[1] == 0);
	assert(cdb[2] == 0);
	assert(cdb[3] == 0x01);
	assert(cdb[4] == 0x23);
	assert(cdb[5] == SCSILINK_SEND_FLAG);
}

int main(void)
{
	test_classic_parser();
	test_chunk_reassembly();
	test_chunk_errors();
	test_chunk_short_frame();
	test_poll_policy();
	test_cdb_builder();
	return 0;
}
