/* ReBOX: from pcsx_rearmed c8816799 (plugins/dfsound/psemuxa.h); the notice below is the original's. This file is part of ReBOX. GPL-2.0-or-later. */
//============================================
//=== Audio XA decoding
//=== Kazzuya
//============================================

#ifndef DECODEXA_H
#define DECODEXA_H

struct xa_decode;

int xa_decode_sector( struct xa_decode *xdp,
					   unsigned char *sectorp,
					   int is_first_sector );

#endif
