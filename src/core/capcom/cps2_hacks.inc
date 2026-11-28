/*  CPS2 hacks added on request (ADR-232, ADR-234): not MAME sets. Each table is MAME's xmvsf (gen/cps2.inc) with the
    hack's changed members, their names, sizes and CRCs taken from the hack's own files built from xmvsf.zip; no other
    emulator's source or set list is used. The unchanged members come from the parent's zip (xmvsf.zip).
    XMvsSF 3v3 + DHC v1.1.1 (three-character teams, Delayed Hyper Combos, snapbacks, 18 colours; an unaffiliated fan
    modification): xmvsf3v3 = its two-player Fightcade build (stock CPS2 hardware: the files of its xmvsf.zip),
    xmvsf6pd = its six-player build on the original screen (the files of system/standard/fbneo/patched/xmvsf6pd.zip),
    which needs the hack's virtual board (machine "cps2xm6p", boards/cps1.c). Its wide-screen build is not supported.
    This file is part of ReBOX. GPL-2.0-or-later.
*/

static const rbx_rom_load cps2_roml_xmvsf3v3[] = {
	{ RBX_ROM_LOAD, 0, "xvse.03f", 0x0, 0x80000, 0x42f1316f, 2, 0, 1, 0 },
	{ RBX_ROM_LOAD, 0, "xvse.04f", 0x80000, 0x80000, 0xef015aef, 2, 0, 1, 0 },
	{ RBX_ROM_LOAD, 0, "xvs.05a", 0x100000, 0x80000, 0x7db6025d, 2, 0, 1, 0 },
	{ RBX_ROM_LOAD, 0, "xvs.06a", 0x180000, 0x80000, 0xe8e2c75c, 2, 0, 1, 0 },
	{ RBX_ROM_LOAD, 0, "xvs.07", 0x200000, 0x80000, 0x08f0abed, 2, 0, 1, 0 },
	{ RBX_ROM_LOAD, 0, "xvs.08", 0x280000, 0x80000, 0xecaea6b5, 2, 0, 1, 0 },
	{ RBX_ROM_LOAD, 0, "xvs.09", 0x300000, 0x80000, 0xf5aac9db, 2, 0, 1, 0 },
	{ RBX_ROM_LOAD, 1, "xvs.13m", 0x0, 0x400000, 0xf6684efd, 2, 6, 0, 0 },
	{ RBX_ROM_LOAD, 1, "xvs.15m", 0x2, 0x400000, 0x29109221, 2, 6, 0, 0 },
	{ RBX_ROM_LOAD, 1, "xvs.17m", 0x4, 0x400000, 0x92db3474, 2, 6, 0, 0 },
	{ RBX_ROM_LOAD, 1, "xvs.19m", 0x6, 0x400000, 0x3733473c, 2, 6, 0, 0 },
	{ RBX_ROM_LOAD, 1, "xvs.14m", 0x1000000, 0x400000, 0xbcac2e41, 2, 6, 0, 0 },
	{ RBX_ROM_LOAD, 1, "xvs.16m", 0x1000002, 0x400000, 0xea04a272, 2, 6, 0, 0 },
	{ RBX_ROM_LOAD, 1, "xvs.18m", 0x1000004, 0x400000, 0xb0def86a, 2, 6, 0, 0 },
	{ RBX_ROM_LOAD, 1, "xvs.20m", 0x1000006, 0x400000, 0x4b40ff9f, 2, 6, 0, 0 },
	{ RBX_ROM_LOAD, 2, "xvs.01", 0x0, 0x8000, 0x3999e93a, 1, 0, 0, 0 },
	{ RBX_ROM_CONTINUE, 2, NULL, 0x10000, 0x18000, 0, 0, 0, 0, 0 },
	{ RBX_ROM_LOAD, 2, "xvs.02", 0x28000, 0x20000, 0x101bdee9, 1, 0, 0, 0 },
	{ RBX_ROM_LOAD, 3, "xvs.11m", 0x0, 0x200000, 0x9cadcdbc, 2, 0, 1, 0 },
	{ RBX_ROM_LOAD, 3, "xvs.12m", 0x200000, 0x200000, 0x7b11e460, 2, 0, 1, 0 },
	{ RBX_ROM_LOAD, 4, "xmvsf.key", 0x0, 0x14, 0xd5c07311, 1, 0, 0, 0 },
	{ RBX_ROM_LOAD, 5, "dl-1425.bin", 0x0, 0x2000, 0xd6cf5ef5, 1, 0, 0, 0 },
	{ RBX_ROM_END, 0, NULL, 0, 0, 0, 0, 0, 0, 0 }
};

static const rbx_rom_load cps2_roml_xmvsf6pd[] = {
	{ RBX_ROM_LOAD, 0, "xvse.03f", 0x0, 0x80000, 0x8940699a, 2, 0, 1, 0 },
	{ RBX_ROM_LOAD, 0, "xvse.04f", 0x80000, 0x80000, 0xef015aef, 2, 0, 1, 0 },
	{ RBX_ROM_LOAD, 0, "xvs.05a", 0x100000, 0x80000, 0x7db6025d, 2, 0, 1, 0 },
	{ RBX_ROM_LOAD, 0, "xvs.06a", 0x180000, 0x80000, 0xe8e2c75c, 2, 0, 1, 0 },
	{ RBX_ROM_LOAD, 0, "xvs.07", 0x200000, 0x80000, 0x08f0abed, 2, 0, 1, 0 },
	{ RBX_ROM_LOAD, 0, "xvs.08", 0x280000, 0x80000, 0x14b6a689, 2, 0, 1, 0 },
	{ RBX_ROM_LOAD, 0, "xvs.09", 0x300000, 0x80000, 0x6ea8fdea, 2, 0, 1, 0 },
	{ RBX_ROM_LOAD, 1, "xvs.13m", 0x0, 0x400000, 0xc8b777f6, 2, 6, 0, 0 },
	{ RBX_ROM_LOAD, 1, "xvs.15m", 0x2, 0x400000, 0x8143c2b0, 2, 6, 0, 0 },
	{ RBX_ROM_LOAD, 1, "xvs.17m", 0x4, 0x400000, 0x10cceec9, 2, 6, 0, 0 },
	{ RBX_ROM_LOAD, 1, "xvs.19m", 0x6, 0x400000, 0xf458a1f8, 2, 6, 0, 0 },
	{ RBX_ROM_LOAD, 1, "xvs.14m", 0x1000000, 0x400000, 0xbcac2e41, 2, 6, 0, 0 },
	{ RBX_ROM_LOAD, 1, "xvs.16m", 0x1000002, 0x400000, 0xea04a272, 2, 6, 0, 0 },
	{ RBX_ROM_LOAD, 1, "xvs.18m", 0x1000004, 0x400000, 0xb0def86a, 2, 6, 0, 0 },
	{ RBX_ROM_LOAD, 1, "xvs.20m", 0x1000006, 0x400000, 0x4b40ff9f, 2, 6, 0, 0 },
	{ RBX_ROM_LOAD, 2, "xvs.01", 0x0, 0x8000, 0x3999e93a, 1, 0, 0, 0 },
	{ RBX_ROM_CONTINUE, 2, NULL, 0x10000, 0x18000, 0, 0, 0, 0, 0 },
	{ RBX_ROM_LOAD, 2, "xvs.02", 0x28000, 0x20000, 0x101bdee9, 1, 0, 0, 0 },
	{ RBX_ROM_LOAD, 3, "xvs.11m", 0x0, 0x200000, 0x9cadcdbc, 2, 0, 1, 0 },
	{ RBX_ROM_LOAD, 3, "xvs.12m", 0x200000, 0x200000, 0x7b11e460, 2, 0, 1, 0 },
	{ RBX_ROM_LOAD, 4, "xmvsf.key", 0x0, 0x14, 0xd5c07311, 1, 0, 0, 0 },
	{ RBX_ROM_LOAD, 5, "dl-1425.bin", 0x0, 0x2000, 0xd6cf5ef5, 1, 0, 0, 0 },
	{ RBX_ROM_END, 0, NULL, 0, 0, 0, 0, 0, 0, 0 }
};

static const rbx_rom_region cps2_romr_xmvsf3v3[] = {
	{ "maincpu", 0x400000, 0x00 },
	{ "gfx", 0x2000000, 0x00 },
	{ "audiocpu", 0x50000, 0x00 },
	{ "qsound", 0x400000, 0x00 },
	{ "key", 0x20, 0x00 },
	{ "qsound:dsp", 0x2000, 0x00 },
	{ NULL, 0, 0 }
};

static const rbx_game cps2_hack_games[] = {
	{ "xmvsf3v3", "xmvsf", "X-Men Vs. Street Fighter 3v3 + DHC (hack, two players)", "1996", "hack", "Capcom CPS2", "cps2",
	  0, 0, cps2_romr_xmvsf3v3, cps2_roml_xmvsf3v3, cps2_ipp_cps2_2p6b, cps2_ipf_cps2_2p6b, cps2_ips_cps2_2p6b },
	{ "xmvsf6pd", "xmvsf", "X-Men Vs. Street Fighter 3v3 + DHC (hack, six players)", "1996", "hack", "Capcom CPS2",
	  "cps2xm6p", 0, 0, cps2_romr_xmvsf3v3, cps2_roml_xmvsf6pd, cps2_ipp_cps2_2p6b, cps2_ipf_cps2_2p6b,
	  cps2_ips_cps2_2p6b },
};
#define CPS2_HACK_GAME_COUNT 2
