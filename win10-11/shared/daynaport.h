/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (C) 2026 Jeff Flitton <jeff@flitton.dev>
 *   Original linux-7.0 driver core, of which this is a port.
 * Copyright (C) 2026 Andrei Kazialetski <andrei.kazialetski@gmail.com>
 *   Windows port, USB-bridge (chunked) support, and improvements.
 *
 * DaynaPORT and Dayna are trademarks of Dayna Communications, Inc.
 */
/*
 * daynaport.h - DaynaPORT SCSI/Link protocol definitions, CDB assembly, RX frame
 *               parser, and adaptive-poll cadence: the version-independent core
 *               shared across every kernel-version driver in this repo.
 *
 * This header is deliberately free of any kernel API (no sk_buff, net_device,
 * or stats types) and is C89-clean, so the same code compiles under gcc 2.7.x
 * for the Linux 2.0 driver and under a modern toolchain for later ports.  The
 * per-frame delivery -- which necessarily touches each era's network stack --
 * is supplied by the caller as a callback.
 *
 * Protocol reference: reference/daynaport.md.
 */

#ifndef DAYNAPORT_H
#define DAYNAPORT_H

/* SCSI opcodes the adapter uses to move Ethernet frames. */
#define SCSILINK_CMD_RECV	0x08	/* READ(6)  - receive packet(s) */
#define SCSILINK_CMD_STATS	0x09	/* retrieve MAC + stats (18 bytes) */
#define SCSILINK_CMD_SEND	0x0A	/* WRITE(6) - transmit a packet */
#define SCSILINK_CMD_ENABLE	0x0E	/* enable/disable the interface */

#define SCSILINK_STATS_LEN	0x12	/* 18 bytes: 6 MAC + 3x4 counters */
#define SCSILINK_ENABLE_FLAG	0x80	/* cdb[5] for ENABLE */
#define SCSILINK_RECV_FLAG	0xC0	/* cdb[5] for READ: blind mode (per NetBSD dse) */
#define SCSILINK_SEND_FLAG	0x00	/* cdb[5] for WRITE: raw frame format */

/* SCSI INQUIRY identity of a DaynaPORT SCSI/Link: a TYPE_PROCESSOR device whose
 * vendor/product strings match these.  Drivers do the fixed-width comparison
 * themselves (the scsi_device struct differs across kernels); centralizing the
 * strings lets the match lengths come from the literals instead of magic numbers
 * (memcmp <string> with sizeof(SCSILINK_VENDOR) - 1, etc.). */
#define SCSILINK_VENDOR		"Dayna"
#define SCSILINK_MODEL		"SCSI/Link"

/* RX framing: each record is a 2-byte big-endian length + 4-byte flag field,
 * followed by <length> bytes of frame.  Most frames include a trailing 4-byte
 * Ethernet FCS, but BlueSCSI can also report the exact 60-byte short-frame
 * form without the FCS. */
#define SCSILINK_RX_HDR		6	/* 2-byte length + 4-byte flag field */
#define SCSILINK_FCS_LEN	4	/* trailing Ethernet FCS, stripped */
#define SCSILINK_MINFRAME	60	/* minimum Ethernet payload (also TX pad) */
#define SCSILINK_MAXFRAME	1514	/* == ETH_FRAME_LEN, no FCS */
#define SCSILINK_RX_MAXREC	(SCSILINK_MAXFRAME + SCSILINK_FCS_LEN)

/* USB MSC bridge chunking.  A DaynaPORT reached through a USB-SCSI bridge (e.g.
 * BlueSCSI's MSC device) sees every SCSI transfer capped at the bridge's
 * 512-byte endpoint buffer, so frames larger than one transfer can carry are
 * split across multiple commands:
 *   - READ(6): one frame record per READ.  A record whose flag field has
 *     SCSILINK_RECV_CHUNK_FLAG set is a continuation of the same frame; the
 *     final record has the flag clear.  Each record's length is the payload
 *     length of THAT chunk only -- daynaport_rx_chunk() reassembles the full
 *     frame (which, as usual, ends in the 4-byte FCS).
 *   - WRITE(6): the host sends the frame as several WRITE(6)s, each at most
 *     SCSILINK_TX_CHUNK bytes, marking every chunk except the last with
 *     SCSILINK_TX_CHUNK_FLAG in cdb[5]; the bridge reassembles and transmits on
 *     the final chunk (flag clear).  A zero-length WRITE(6) aborts a partial
 *     chain.
 * Native SCSI (real DaynaPORT, PiSCSI over a PCI HBA) never chunks; only the
 * USB-bridge path uses these. */
#define SCSILINK_RECV_CHUNK_FLAG	0x20
#define SCSILINK_TX_CHUNK_FLAG		0x20
#define SCSILINK_TX_CHUNK		506	/* max payload per WRITE(6) on USB (<=512) */

/*
 * Build a DaynaPORT 6-byte CDB in cdb[0..5]: opcode in cdb[0], a big-endian
 * transfer length in cdb[3..4], the per-command flag in cdb[5]; cdb[1..2] are
 * always zero.  All four commands this driver issues share this one shape, so
 * ENABLE passes len 0 (no data phase) and STATS passes SCSILINK_STATS_LEN.  Pure
 * byte assembly, no kernel API.
 */
static void daynaport_cdb6(unsigned char *cdb, unsigned char op,
			   int len, unsigned char flag)
{
	cdb[0] = op;
	cdb[1] = 0;
	cdb[2] = 0;
	cdb[3] = (len >> 8) & 0xff;
	cdb[4] = len & 0xff;
	cdb[5] = flag;
}

/*
 * Per-frame delivery callback.  daynaport_rx_parse() calls this once for each
 * good frame, with the FCS already stripped; ctx is passed through untouched so
 * the caller can recover its per-interface state.
 */
typedef void (*daynaport_deliver_fn)(void *ctx, const unsigned char *frame, int len);

/* Keep the protocol core independent of a particular kernel C runtime. */
static void daynaport_copy_bytes(unsigned char *dst,
				 const unsigned char *src, int len)
{
	while (len-- > 0)
		*dst++ = *src++;
}

/* Optional debug result for a malformed READ(6) record.  The parser keeps
 * running exactly as before; callers may pass this to capture the first bad
 * header without changing normal behavior. */
struct daynaport_rx_diag {
	int bad_off;		/* byte offset of the bad record header */
	int bad_len;		/* raw record length field, includes FCS */
	int bad_avail;		/* bytes remaining after the header */
	unsigned char bad_hdr[SCSILINK_RX_HDR];
};

/*
 * Walk a DaynaPORT READ(6) response and deliver each frame via deliver().
 *
 *   buf/buflen  the RX transfer buffer and its length.  The caller MUST pre-zero
 *               the buffer before the READ: the device returns a variable number
 *               of records and we terminate on a zero-length header, so the
 *               cleared tail past the device's data reads back as that
 *               terminator.  (The device's per-record "more" flag scopes only to
 *               one response and is NOT a reliable cross-READ signal, so we
 *               ignore it and rely on the length headers and the zero
 *               terminator.  We also cannot bound the walk by an ISA HBA's
 *               residual: it reports the device's early end of the DATA-IN phase
 *               as a short transfer.)
 *   deliver/ctx per-frame callback and its opaque context.
 *   errors      if non-NULL, incremented by 1 when a garbled record is seen (the
 *               walk then stops); lets the caller fold it into its own stats
 *               without this code knowing the stats representation.
 *   unicast     if non-NULL, incremented for each frame addressed to a single
 *               station (Ethernet group bit clear).  The DaynaPORT only ever
 *               delivers an initiator its own unicast plus broadcast/multicast,
 *               so this is effectively "frames that were really for us" -- the
 *               signal an adaptive RX poll should accelerate on, so ambient
 *               broadcast/multicast chatter does not pin it in fast-poll.
 *
 * Returns the number of frames delivered.
 */
static int daynaport_rx_parse(const unsigned char *buf, int buflen,
			      daynaport_deliver_fn deliver, void *ctx,
			      int *errors, int *unicast,
			      struct daynaport_rx_diag *diag)
{
	const unsigned char *p = buf;
	int avail = buflen;
	int n = 0;
	int len;
	int off;

	while (avail >= SCSILINK_RX_HDR) {
		off = (int)(p - buf);
		len    = (p[0] << 8) | p[1];	/* big-endian, includes FCS */
		p     += SCSILINK_RX_HDR;
		avail -= SCSILINK_RX_HDR;

		if (len == 0)			/* zeroed tail / no (more) data */
			break;

		if (len < SCSILINK_MINFRAME ||
		    (len > SCSILINK_MINFRAME &&
		     len < SCSILINK_MINFRAME + SCSILINK_FCS_LEN) ||
		    len > SCSILINK_RX_MAXREC) {
			if (diag) {
				diag->bad_off = off;
				diag->bad_len = len;
				diag->bad_avail = avail;
				diag->bad_hdr[0] = p[-6];
				diag->bad_hdr[1] = p[-5];
				diag->bad_hdr[2] = p[-4];
				diag->bad_hdr[3] = p[-3];
				diag->bad_hdr[4] = p[-2];
				diag->bad_hdr[5] = p[-1];
			}
			if (errors)		/* garbled record; bail out */
				*errors += 1;
			break;
		}

		if (len > avail)		/* would run off the buffer */
			break;

		if (len == SCSILINK_MINFRAME)
			deliver(ctx, p, len);
		else
			deliver(ctx, p, len - SCSILINK_FCS_LEN);
		n += 1;
		if (unicast && !(p[0] & 0x01))	/* group bit clear -> unicast (for us) */
			*unicast += 1;

		p     += len;
		avail -= len;
	}

	return n;
}

/* Result of daynaport_rx_chunk().  The USB-SCSI bridge serves exactly one frame
 * record per READ(6), splitting any frame too big for its 512-byte endpoint
 * buffer across several READs; this parser reassembles the chunks and delivers
 * exactly one frame (FCS stripped) on the final chunk. */
enum daynaport_chunk_rc {
	DAYNAPORT_CHUNK_DONE = 0,	/* one complete frame delivered */
	DAYNAPORT_CHUNK_MORE,		/* accepted a chunk; issue another READ */
	DAYNAPORT_CHUNK_EMPTY,		/* no record (empty / zero terminator) */
	DAYNAPORT_CHUNK_ERROR		/* garbled or overlong; reassembly reset */
};

/*
 * Feed one READ(6) response from a chunking USB bridge into the reassembler.
 *
 *   buf/buflen  the (pre-zeroed) RX transfer buffer and its length, exactly as
 *               handed to daynaport_rx_parse().
 *   reasm/reasm_cap
 *               reassembly buffer and its capacity (use SCSILINK_RX_MAXREC).
 *               The reassembly buffer must not overlap buf: the core uses a
 *               simple forward byte copy suitable for the legacy toolchains.
 *   reasm_len   bytes accumulated so far; must be 0 when starting a fresh frame.
 *   deliver/ctx per-frame callback, invoked once when the final chunk arrives.
 *   errors      if non-NULL, incremented on a garbled/overlong frame (reassembly
 *               is then reset and the caller may retry).
 *   unicast     if non-NULL, incremented for each delivered frame with the
 *               Ethernet group bit clear (same meaning as in daynaport_rx_parse).
 *
 * Returns DONE (frame delivered), MORE (feed another READ), EMPTY (no data), or
 * ERROR (bad record; reassembly reset).  A single-chunk frame is just a final
 * chunk arriving with an empty reassembly, so DONE covers it with the same
 * FCS-strip rules as the classic parser.
 */
static enum daynaport_chunk_rc daynaport_rx_chunk(
	const unsigned char *buf, int buflen,
	unsigned char *reasm, int reasm_cap, int *reasm_len,
	daynaport_deliver_fn deliver, void *ctx, int *errors, int *unicast)
{
	const unsigned char *p = buf;
	int len;

	if (buflen < SCSILINK_RX_HDR)
		return DAYNAPORT_CHUNK_EMPTY;	/* truncated: nothing usable */

	len = (p[0] << 8) | p[1];	/* big-endian payload length of THIS chunk */
	if (len == 0)
		return DAYNAPORT_CHUNK_EMPTY;	/* zeroed tail / no (more) data */

	p     += SCSILINK_RX_HDR;
	buflen -= SCSILINK_RX_HDR;

	if (len > buflen)		/* runs off the buffer: ignore */
		return DAYNAPORT_CHUNK_EMPTY;

	if (*reasm_len + len > reasm_cap) {	/* overlong frame: re-sync */
		if (errors)
			*errors += 1;
		*reasm_len = 0;
		return DAYNAPORT_CHUNK_ERROR;
	}

	daynaport_copy_bytes(reasm + *reasm_len, p, len);
	*reasm_len += len;

	/* Chunk flag lives in the last of the four flag bytes (record byte 5). */
	if (p[-1] & SCSILINK_RECV_CHUNK_FLAG)
		return DAYNAPORT_CHUNK_MORE;

	/* Final chunk (or a whole single-chunk frame): validate and deliver. */
	if (*reasm_len < SCSILINK_MINFRAME ||
	    (*reasm_len > SCSILINK_MINFRAME &&
	     *reasm_len < SCSILINK_MINFRAME + SCSILINK_FCS_LEN) ||
	    *reasm_len > SCSILINK_RX_MAXREC) {
		if (errors)
			*errors += 1;
		*reasm_len = 0;
		return DAYNAPORT_CHUNK_ERROR;
	}

	if (*reasm_len == SCSILINK_MINFRAME)
		deliver(ctx, reasm, *reasm_len);
	else
		deliver(ctx, reasm, *reasm_len - SCSILINK_FCS_LEN);
	if (unicast && !(reasm[0] & 0x01))	/* group bit clear -> unicast (for us) */
		*unicast += 1;
	*reasm_len = 0;
	return DAYNAPORT_CHUNK_DONE;
}

/*
 * Adaptive RX-poll cadence (shared policy; the mechanism -- a 2.0 timer or a 7.x
 * kthread sleep -- is the caller's).  Call once after each READ with the number
 * of `unicast` (to-us) frames it delivered; this updates the held-fast counter
 * and returns whether the NEXT poll should use the fast rate.  Any to-us frame
 * re-arms a full run of fast_hold fast polls; otherwise each empty poll spends
 * one held fast poll, and once they are gone we relax to the idle rate.  The
 * caller passes only the unicast count, so ambient broadcast/multicast chatter
 * is delivered but does not pin us in fast-poll.  Returns nonzero for fast.
 */
static int daynaport_poll_fast(int unicast, int *fast_left, int fast_hold)
{
	if (unicast > 0)
		*fast_left = fast_hold;
	else if (*fast_left > 0)
		*fast_left -= 1;

	return *fast_left > 0;
}

#endif /* DAYNAPORT_H */
