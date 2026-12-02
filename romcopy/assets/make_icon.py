# This file is part of ReBOX. GPL-3.0-or-later.
#
# Makes the app icon from the Vita icon (vita/sce_sys/icon0.png): a round bubble like the Vita home screen (circle
# mask, a soft rim, a glossy highlight on the top). Writes icon.ico (16..256, embedded in the Windows exe by build.rs),
# icon.png (256) and icon64.rgba (the window icon, raw RGBA). Run from the repository root:
#   python romcopy/assets/make_icon.py
import os
from PIL import Image, ImageChops, ImageDraw, ImageFilter

here = os.path.dirname(os.path.abspath(__file__))
src = Image.open(os.path.join(here, '..', '..', 'vita', 'sce_sys', 'icon0.png')).convert('RGBA')

N = 1024   # (drawn large, scaled down: smooth edges)
art = src.resize((N, N), Image.LANCZOS)

# the circle mask (a small margin for the rim's glow)
pad = N // 32
mask = Image.new('L', (N, N), 0)
ImageDraw.Draw(mask).ellipse((pad, pad, N - pad, N - pad), fill=255)

# the art inside the circle, zoomed a little so the logo fills the round shape
zoom = 1.06
z = art.resize((int(N * zoom), int(N * zoom)), Image.LANCZOS)
o = (z.width - N) // 2
inner = z.crop((o, o, o + N, o + N))

bubble = Image.new('RGBA', (N, N), (0, 0, 0, 0))
bubble.paste(inner, (0, 0), mask)

# a darker rim on the inside edge (depth)
edge = Image.new('L', (N, N), 0)
ImageDraw.Draw(edge).ellipse((pad, pad, N - pad, N - pad), outline=255, width=N // 40)
edge = edge.filter(ImageFilter.GaussianBlur(N // 60))
edge = ImageChops.multiply(edge, mask)
shade = Image.new('RGBA', (N, N), (0, 0, 0, 0))
shade.putalpha(edge.point(lambda v: v * 150 // 255))
bubble = Image.alpha_composite(bubble, shade)

# the gloss: a soft white ellipse on the upper part, fading downwards
gloss_mask = Image.new('L', (N, N), 0)
gd = ImageDraw.Draw(gloss_mask)
gd.ellipse((N * 0.17, N * 0.07, N * 0.83, N * 0.52), fill=255)
fade = Image.linear_gradient('L').resize((N, N))           # 0 at the top, 255 at the bottom
fade = fade.point(lambda v: max(0, 255 - v * 2))           # strong on top, gone by the middle
gloss_mask = ImageChops.multiply(gloss_mask, fade).filter(ImageFilter.GaussianBlur(N // 80))
gloss_mask = ImageChops.multiply(gloss_mask, mask).point(lambda v: v * 120 // 255)
gloss = Image.new('RGBA', (N, N), (255, 255, 255, 0))
gloss.putalpha(gloss_mask)
bubble = Image.alpha_composite(bubble, gloss)

# a thin light ring (the bubble's outline)
ring = Image.new('L', (N, N), 0)
ImageDraw.Draw(ring).ellipse((pad, pad, N - pad, N - pad), outline=255, width=N // 120)
ring = ring.filter(ImageFilter.GaussianBlur(N // 400))
ringc = Image.new('RGBA', (N, N), (255, 255, 255, 0))
ringc.putalpha(ring.point(lambda v: v * 90 // 255))
bubble = Image.alpha_composite(bubble, ringc)

# a soft drop shadow under it
shadow = Image.new('RGBA', (N, N), (0, 0, 0, 0))
sm = Image.new('L', (N, N), 0)
ImageDraw.Draw(sm).ellipse((pad, pad + N // 64, N - pad, N - pad + N // 64), fill=110)
shadow.putalpha(sm.filter(ImageFilter.GaussianBlur(N // 50)))
out = Image.alpha_composite(shadow, bubble)

big = out.resize((256, 256), Image.LANCZOS)
big.save(os.path.join(here, 'icon.png'))
big.save(os.path.join(here, 'icon.ico'), sizes=[(16, 16), (24, 24), (32, 32), (48, 48), (64, 64), (128, 128), (256, 256)])
with open(os.path.join(here, 'icon64.rgba'), 'wb') as f:
    f.write(out.resize((64, 64), Image.LANCZOS).tobytes())
print('icon.ico, icon.png, icon64.rgba')
