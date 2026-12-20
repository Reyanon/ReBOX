ST-V GPU renderer contract

rstv_capture.h and rstv_vdp1rec.h are byte-identical copies of ReST-V src/core/ (the ReST-V project, GPL-2.0-or-later):
the data the ST-V core hands the GPU renderer every frame (VDP2 scroll/rotation layer captures, the recorded VDP1
command list). The ST-V core in src/core/sega/stv/ must carry the same files (same names) with the same layout; when it
does, vita/CMakeLists.txt uses the core's copies and this folder only for nothing. core.h here is a stand-in for the
Yabause core.h integer types.
