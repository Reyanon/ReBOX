/* ReBOX: from pcsx_rearmed c8816799 (plugins/dfsound/out.h); the notice below is the original's. This file is part of ReBOX. GPL-2.0-or-later. */
#ifndef __P_OUT_H__
#define __P_OUT_H__

struct out_driver {
	const char *name;
	int (*init)(void);
	void (*finish)(void);
	int (*busy)(void);
	void (*feed)(void *data, int bytes);
};

extern struct out_driver *out_current;

void SetupSound(void);

#endif /* __P_OUT_H__ */
