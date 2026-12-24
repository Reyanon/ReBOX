// The Sega Model 2 GPU renderer's shaders (Cg). The rules of a pixel are MAME's (model2_v.c's CPU rasterizer, from
// MAME's src/mame/sega/model2_v.cpp / model2rd.ipp, BSD-3-Clause, R. Belmont, Olivier Galibert, ElSemi, Angelo Salese
// and Matthew Daniels).
// This file is part of ReBOX. GPL-2.0-or-later.
#ifndef RBX_M2SHADER_H
#define RBX_M2SHADER_H

#define NL "\n"
static const char k_vs[] =
	"void main(float4 aP, float3 aT, float4 aR, float4 aC, float4 aF, float4 aG, float4 aE," NL
	"  float4 out vPosition : POSITION, float4 out v0 : TEXCOORD0, float4 out v1 : TEXCOORD1, float4 out v2 : TEXCOORD2," NL
	"  float4 out v3 : TEXCOORD3, float4 out v4 : TEXCOORD4, float4 out v5 : TEXCOORD5)" NL
	"{" NL
	"  vPosition = float4(aP.x, aP.y, aP.z * aP.w, aP.w);" NL
	"  v0 = float4(aT.x, aT.y, aP.w, aT.z);" NL
	"  v1 = aR;" NL
	"  v2 = float4(aR.z * (1.0 + aF.z), aR.w * (1.0 + aF.w), aF.x, aF.y);" NL
	"  v3 = float4(aG.x, aG.y, aG.z / 256.0, (aC.x + 0.5) / 1024.0);" NL
	"  v4 = float4((aG.w + 0.5) / 256.0, aE.y, aE.z, aC.w);" NL
	"  v5 = float4(aC.y, aC.z + 1024.0 * (1.0 - aG.y), exp2(exp2(aE.x)), 0.5 * exp2(-aE.x));" NL
	"}" NL;

// four texels around m (in texels of a level of size sz at org), MAME's edges: clamped, or the opposite one when smooth
static const char k_bil[] =
	"float tap(sampler2D t, float2 p) { return tex2D(t, (p + 0.5) / 2048.0).x; }" NL
	"float2 bil(sampler2D t, float2 org, float2 sz, float2 m, float2 wrap, float trans)" NL
	"{" NL
	"  float2 q = clamp(m - 0.5, -wrap, sz - 1.0 + wrap);" NL
	"  float2 a = floor(q), f = q - a, b = a + 1.0;" NL
	"  a = lerp(a, sz - 1.0, step(a, float2(-0.5, -0.5)));" NL
	"  b = lerp(b, (1.0 - wrap) * (sz - 2.0), step(sz - 0.5, b));" NL
	"  a += org; b += org;" NL
	"  float4 c = float4(tap(t, a), tap(t, float2(b.x, a.y)), tap(t, float2(a.x, b.y)), tap(t, b));" NL
	"#ifdef DISC" NL   // texel 15 is clear: it takes its neighbour's luma, the alpha is filtered as well
	"  float4 o = max(step(c, float4(0.92, 0.92, 0.92, 0.92)), 1.0 - trans);" NL
	"  c = lerp(c.yxwz, c, o);" NL
	"  float2 p = lerp(c.xz, c.yw, f.x), pa = lerp(o.xz, o.yw, f.x);" NL
	"  p = lerp(p.yx, p, step(float2(0.002, 0.002), pa));" NL
	"  return float2(lerp(p.x, p.y, f.y), lerp(pa.x, pa.y, f.y));" NL
	"#else" NL
	"  float2 p = lerp(c.xz, c.yw, f.x);" NL
	"  return float2(lerp(p.x, p.y, f.y), 1.0);" NL
	"#endif" NL
	"}" NL;

static const char k_fs[] =
	"float4 main(float4 v0 : TEXCOORD0, float4 v1 : TEXCOORD1, float4 v2 : TEXCOORD2, float4 v3 : TEXCOORD3," NL
	"  float4 v4 : TEXCOORD4, float4 v5 : TEXCOORD5, float4 pos : WPOS," NL
	"  uniform sampler2D tSheet : TEXUNIT0, uniform sampler2D tColor : TEXUNIT1, uniform sampler2D tLuma : TEXUNIT2) : COLOR" NL
	"{" NL
	"#ifdef DISC" NL
	"  float2 ip = floor(pos.xy);" NL
	"  if (v4.y > 0.5 && frac((ip.x + ip.y) * 0.5) < 0.25) discard;" NL
	"#endif" NL
	"#ifdef SOLID" NL
	"  return tex2D(tColor, float2((floor(v3.z * 64.0 + 0.01) + 0.5) / 64.0, v3.w));" NL
	"#else" NL
	"  float trans = v4.z;" NL
	"  float lod = 2.0 * log2(v0.z) - v0.w, maxl = floor(v3.x + 0.5), bank = floor(v3.y + 0.5);" NL
	"  float lv = clamp(floor(lod), 0.0, maxl), s = exp2(-lv);" NL
	"  float2 sz = floor(v1.zw + 0.5), per = floor(v2.xy + 0.5), wrap = floor(v2.zw + 0.5);" NL
	"  float2 m = sz - abs(frac(v0.xy / per) * per - sz);" NL
	"  float2 at = floor(v1.xy + 0.5) - float2(2048.0, 1024.0);" NL
	"  float b0 = abs(bank - 2.0 * frac(lv * 0.5));" NL
	"  float2 c = bil(tSheet, floor(at * s + 0.01) + float2(2048.0, 1024.0 + 1024.0 * b0), sz * s, m * s, wrap, trans);" NL
	"  float s2 = s * 0.5;" NL
	"  float k = (lod > 0.0 && lv < maxl - 0.5) ? frac(lod) : 0.0;" NL
	"  float2 org2 = floor(at * s2 + 0.01) + float2(2048.0, 2048.0 - 1024.0 * b0), sz2 = sz * s2, m2 = m * s2;" NL
	"#ifdef UTEX" NL
	"  if (lod < 0.0) {" NL
	"    float2 p2 = 128.0 * per / sz;" NL
	"    k = min(-lod * v5.w, 0.496);" NL
	"    org2 = floor(v5.xy + 0.5);" NL
	"    sz2 = float2(128.0, 128.0);" NL
	"    m2 = 128.0 - abs(frac(v0.xy * v5.z / p2) * p2 - 128.0);" NL
	"  }" NL
	"#endif" NL
	"  c = lerp(c, bil(tSheet, org2, sz2, m2, wrap, trans), k);" NL
	"#ifdef DISC" NL
	"  if (c.y < 0.5) discard;" NL
	"#endif" NL
	"  float l = tex2D(tLuma, float2((floor(c.x * 127.5 + 0.01) + 0.5) / 128.0, v4.x)).x * 255.0;" NL
	"  l = min(floor(l * v3.z + 0.01), 63.0);" NL
	"  return tex2D(tColor, float2((l + 0.5) / 64.0, v3.w));" NL
	"#endif" NL
	"}" NL;

// a texture of the cache (m2gpu.c): its own levels, the GPU's filter and edges. One fetch for the shader's eight
static const char k_vs3[] =
	"void main(float3 aP, float2 aT, float2 aI, float aL, float2 aG," NL   // (x, y, w; u, v; rank, row; lod; luma, table)
	"  float4 out vPosition : POSITION, float4 out v0 : TEXCOORD0, float4 out v1 : TEXCOORD1)" NL
	"{" NL
	"  float check = step(2047.5, aI.y);" NL
	"  vPosition = float4(aP.x, aP.y, aI.x * (1.0 / 32768.0) * aP.z, aP.z);" NL
	"  v0 = float4(aT.x, aT.y, aP.z, aL * (1.0 / 128.0));" NL
	"  v1 = float4(aG.x * (255.0 / 256.0 / 64.0), (aI.y - 2048.0 * check + 0.5) / 1024.0, (aG.y + 0.5) / 256.0, check);" NL
	"}" NL;
static const char k_fs3[] =
	"float4 main(float4 v0 : TEXCOORD0, float4 v1 : TEXCOORD1, float4 pos : WPOS," NL
	"  uniform sampler2D tSheet : TEXUNIT0, uniform sampler2D tColor : TEXUNIT1, uniform sampler2D tLuma : TEXUNIT2) : COLOR" NL
	"{" NL
	"#ifdef CHECK" NL
	"  float2 ip = floor(pos.xy);" NL
	"  if (v1.w > 0.5 && frac((ip.x + ip.y) * 0.5) < 0.25) discard;" NL
	"#endif" NL
	"  float2 c = tex2Dlod(tSheet, float4(v0.xy, 0.0, max(2.0 * log2(v0.z) - v0.w, 0.0))).xy;" NL
	"#ifdef CLEAR" NL   // (the lumas are of the texels not clear, their share of the sample in y)
	"  if (c.y < 0.5) discard;" NL
	"  c.x /= c.y;" NL
	"#endif" NL
	"  float l = tex2D(tLuma, float2(c.x * (255.0 / 256.0) + 0.0001, v1.z)).x;" NL
	"  return tex2D(tColor, float2(l * v1.x + 0.0002, v1.y));" NL
	"}" NL;

static const char k_vs2[] =
	"void main(float3 aP, float2 aT, float4 out vPosition : POSITION, float2 out vT : TEXCOORD0)" NL
	"{ vPosition = float4(aP, 1.0); vT = aT; }" NL;
static const char k_fs2[] =
	"float4 main(float2 vT : TEXCOORD0, uniform sampler2D tSheet : TEXUNIT0, uniform sampler2D tPens : TEXUNIT3) : COLOR" NL
	"{" NL   // (a pen's low byte; its high four bits | 16, or 0: clear)
	"  float2 p = tex2D(tSheet, vT).xy * 255.0 + 0.5;" NL
	"  float4 c = tex2D(tPens, float2(p.x / 256.0, frac(p.y / 16.0)));" NL
	"  return float4(c.zyx, p.y > 16.0 ? 1.0 : 0.0);" NL
	"}" NL;

#endif
