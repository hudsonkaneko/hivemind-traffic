"""Concept illustration of the cooperative planner's top-down screen (documentation/cooperative-planner-plan-v01.md).

Made-up positions; not from any run. Usage: python -I experiments/cooperative_planner_concept.py OUT.png
"""
import math
import sys

from PIL import Image, ImageDraw, ImageFont

OUT = sys.argv[1]
W, H = 1600, 860
BG = (18, 22, 30)
ROAD = (44, 48, 58)
MARK = (150, 155, 165)
GREY = (150, 150, 150)
CYAN = (60, 200, 230)
BLUE = (60, 130, 255)
ORANGE = (255, 150, 40)
AMBER = (255, 200, 60)
GREEN = (80, 220, 120)
WHITE = (235, 235, 240)

F = lambda size, bold=False: ImageFont.truetype('C:/Windows/Fonts/segoeuib.ttf' if bold else 'C:/Windows/Fonts/segoeui.ttf', size)

img = Image.new('RGBA', (W, H), BG + (255,))
over = Image.new('RGBA', (W, H), (0, 0, 0, 0))
d = ImageDraw.Draw(img)
o = ImageDraw.Draw(over)

# lanes: left (top) to the ending lane (bottom); travel is left to right
TOP, LH = 220, 76
lane_y = [TOP + LH * (i + .5) for i in range(4)]   # 0 left, 1 middle, 2 right, 3 ending lane
END_X, TAPER_X = 1180, 1340
d.rectangle([0, TOP, W, TOP + 3 * LH], fill=ROAD)
d.polygon([(0, TOP + 3 * LH), (END_X, TOP + 3 * LH), (TAPER_X, TOP + 3 * LH), (END_X, TOP + 4 * LH), (0, TOP + 4 * LH)], fill=ROAD)
d.line([(0, TOP), (W, TOP)], fill=MARK, width=3)
d.line([(0, TOP + 4 * LH), (END_X, TOP + 4 * LH), (TAPER_X, TOP + 3 * LH), (W, TOP + 3 * LH)], fill=MARK, width=3)
for k in (1, 2):
    y = TOP + k * LH
    for x in range(0, W, 60):
        d.line([(x, y), (x + 30, y)], fill=MARK, width=2)
for x in range(0, END_X, 60):                         # the ending lane's dashed edge
    d.line([(x, TOP + 3 * LH), (x + 30, TOP + 3 * LH)], fill=MARK, width=2)
d.text((END_X - 40, TOP + 4 * LH + 8), 'lane ends', font=F(20), fill=MARK)

CAR_L, CAR_W = 64, 32


def car(x, lane, colour, outline=None, label=None):
    y = lane_y[lane]
    d.rounded_rectangle([x - CAR_L, y - CAR_W / 2, x, y + CAR_W / 2], radius=7, fill=colour,
                        outline=outline or colour, width=4 if outline else 1)
    if label:
        d.text((x - CAR_L / 2, y), label, font=F(18, True), fill=BG, anchor='mm')


def dashed(points, colour, width=3, dash=14, gap=10, fade=True):
    total = sum(math.dist(points[i], points[i + 1]) for i in range(len(points) - 1))
    run, on, left = 0., True, dash
    for i in range(len(points) - 1):
        (x0, y0), (x1, y1) = points[i], points[i + 1]
        seg = math.dist((x0, y0), (x1, y1))
        t = 0.
        while t < seg:
            step = min(left, seg - t)
            a = (x0 + (x1 - x0) * t / seg, y0 + (y1 - y0) * t / seg)
            b = (x0 + (x1 - x0) * (t + step) / seg, y0 + (y1 - y0) * (t + step) / seg)
            if on:
                alpha = int(255 * (1 - .8 * (run + t) / total)) if fade else 255
                o.line([a, b], fill=colour + (alpha,), width=width)
            t += step
            left -= step
            if left <= 0:
                on = not on
                left = dash if on else gap
        run += seg


# human cars (grey) with predicted paths
humans = [(300, 0), (760, 0), (1250, 0), (180, 1), (980, 1), (1460, 1), (1360, 2)]
for x, lane in humans:
    dashed([(x + 4, lane_y[lane]), (x + 230, lane_y[lane])], GREY)
    car(x, lane, GREY)

# our cars: the helper H behind the gap, A ahead of it, B further back; their own plans in cyan
GAP_BACK, GAP_FRONT = 700, 1010
o.line([(GAP_FRONT + 4, lane_y[2]), (GAP_FRONT + 200, lane_y[2])], fill=CYAN + (230,), width=4)          # A holds speed
o.line([(GAP_BACK - CAR_L - 230, lane_y[2] - 6), (GAP_BACK - CAR_L - 70, lane_y[2] - 6)], fill=CYAN + (180,), width=3)  # B follows H
o.line([(GAP_BACK + 4, lane_y[2]), (GAP_BACK + 120, lane_y[2])], fill=AMBER + (255,), width=5)            # H's shorter plan: easing off
o.rectangle([GAP_BACK + 8, lane_y[2] - 30, GAP_FRONT - CAR_L - 8, lane_y[2] + 30], fill=GREEN + (45,))
img.alpha_composite(over)
over = Image.new('RGBA', (W, H), (0, 0, 0, 0))
o = ImageDraw.Draw(over)
dashed([(GAP_BACK + 8, lane_y[2] - 30), (GAP_FRONT - CAR_L - 8, lane_y[2] - 30), (GAP_FRONT - CAR_L - 8, lane_y[2] + 30),
        (GAP_BACK + 8, lane_y[2] + 30), (GAP_BACK + 8, lane_y[2] - 30)], GREEN, width=3, dash=10, gap=7, fade=False)
car(GAP_FRONT, 2, CYAN, label='A')
car(GAP_BACK, 2, CYAN, outline=AMBER, label='H')
car(GAP_BACK - CAR_L - 230 - 20, 2, CYAN, label='B')

# the merging car M on the ending lane, and its planned path into the gap (a wide ribbon)
MX = 560
pts = []
for i in range(81):
    s = i / 80
    x = MX + 4 + s * (930 - MX - 4)
    blend = min(1., max(0., (x - 720) / (900 - 720)))
    blend = blend * blend * (3 - 2 * blend)
    pts.append((x, lane_y[3] + (lane_y[2] - lane_y[3]) * blend))
half = 15
upper, lower = [], []
for i, (x, y) in enumerate(pts):
    (xa, ya), (xb, yb) = pts[max(i - 1, 0)], pts[min(i + 1, len(pts) - 1)]
    n = math.hypot(xb - xa, yb - ya) or 1
    nx, ny = -(yb - ya) / n, (xb - xa) / n
    upper.append((x + nx * half, y + ny * half))
    lower.append((x - nx * half, y - ny * half))
o.polygon(upper + lower[::-1], fill=BLUE + (120,))
o.line(pts, fill=BLUE + (255,), width=3)
img.alpha_composite(over)
over = Image.new('RGBA', (W, H), (0, 0, 0, 0))
o = ImageDraw.Draw(over)
end = pts[-1]
d.ellipse([end[0] - 9, end[1] - 9, end[0] + 9, end[1] + 9], fill=WHITE, outline=BLUE, width=3)
car(MX, 3, ORANGE, label='M')

# radio messages: ASK from M to H, OK from H to M (arcs above the road)
def arc_msg(a, b, label, lift, colour=WHITE):
    pts = []
    for i in range(41):
        t = i / 40
        x = a[0] + (b[0] - a[0]) * t
        y = a[1] + (b[1] - a[1]) * t - lift * 4 * t * (1 - t)
        pts.append((x, y))
    dashed(pts, colour, width=3, dash=9, gap=7, fade=False)
    mx, my = pts[20]
    box = d.textbbox((mx, my), label, font=F(18, True), anchor='mm')
    return (box, label, mx, my)


labels = [arc_msg((MX - 30, lane_y[3] - 16), (GAP_BACK - 30, lane_y[2] - 16), 'ASK', 150),
          arc_msg((GAP_BACK - 34, lane_y[2] - 18), (MX - 34, lane_y[3] - 18), 'OK', 250),
          arc_msg((MX - 30, lane_y[3] - 16), (GAP_FRONT - 30, lane_y[2] - 16), 'PLAN', 280)]
img.alpha_composite(over)
over = Image.new('RGBA', (W, H), (0, 0, 0, 0))
o = ImageDraw.Draw(over)
d = ImageDraw.Draw(img)
for box, label, mx, my in labels:
    d.rounded_rectangle([box[0] - 8, box[1] - 4, box[2] + 8, box[3] + 4], radius=6, fill=BG, outline=WHITE, width=2)
    d.text((mx, my), label, font=F(18, True), fill=WHITE, anchor='mm')

# callouts
d.text((GAP_BACK + 16, lane_y[2] - 26), 'target gap', font=F(19, True), fill=GREEN)
d.text((end[0] + 18, lane_y[3] - 30), 'merge point', font=F(18, True), fill=WHITE)
d.line([(end[0] + 4, end[1] + 8), (end[0] + 16, lane_y[3] - 20)], fill=WHITE, width=2)
d.text((MX - CAR_L, TOP + 4 * LH + 10), "M's planned path", font=F(18, True), fill=BLUE)

# title and panel
d.text((32, 24), 'Planner screen: concept illustration', font=F(34, True), fill=WHITE)
d.text((32, 70), 'Made-up positions, not from a run. Travel is left to right. A lane-end merge, drawn as a schematic.',
       font=F(20), fill=MARK)
PX = 1170
d.rounded_rectangle([PX, 22, W - 24, 196], radius=10, fill=(28, 33, 44), outline=(70, 76, 90), width=2)
d.text((PX + 18, 34), 'Plan', font=F(22, True), fill=WHITE)
for k, (tag, colour, text) in enumerate([('M', ORANGE, 'committed: merging behind A'), ('H', AMBER, 'helping: making room'),
                                         ('A', CYAN, 'holding speed'), ('B', CYAN, 'following H')]):
    y = 72 + 30 * k
    d.rounded_rectangle([PX + 18, y, PX + 46, y + 22], radius=5, fill=colour)
    d.text((PX + 32, y + 11), tag, font=F(15, True), fill=BG, anchor='mm')
    d.text((PX + 58, y + 11), text, font=F(19), fill=WHITE, anchor='lm')

# legend
LY = 600
d.text((32, LY), 'Key', font=F(22, True), fill=WHITE)
items = [('grey', 'human car and its predicted path'), ('cyan', "our car and the plan it has sent"),
         ('orange', 'the merging car'), ('blue', "the merging car's planned path to the merge point"),
         ('green', 'the gap the plan uses'), ('amber', 'the helper, easing off to open the gap'),
         ('white', 'a radio message (ASK, OK, PLAN)')]
for k, (kind, text) in enumerate(items):
    col, row = k % 2, k // 2
    x, y = 32 + col * 760, LY + 40 + row * 44
    if kind == 'grey':
        car(x + 52, 0, GREY) if False else d.rounded_rectangle([x, y, x + 40, y + 20], radius=5, fill=GREY)
        dashed([(x + 46, y + 10), (x + 110, y + 10)], GREY, fade=False)
    elif kind == 'cyan':
        d.rounded_rectangle([x, y, x + 40, y + 20], radius=5, fill=CYAN)
        o2 = ImageDraw.Draw(img)
        o2.line([(x + 46, y + 10), (x + 110, y + 10)], fill=CYAN, width=4)
    elif kind == 'orange':
        d.rounded_rectangle([x, y, x + 40, y + 20], radius=5, fill=ORANGE)
    elif kind == 'blue':
        d.rounded_rectangle([x, y + 2, x + 110, y + 18], radius=4, fill=(40, 80, 160))
        d.line([(x, y + 10), (x + 110, y + 10)], fill=BLUE, width=3)
    elif kind == 'green':
        d.rectangle([x, y, x + 110, y + 20], fill=(32, 70, 48), outline=GREEN, width=2)
    elif kind == 'amber':
        d.rounded_rectangle([x, y, x + 40, y + 20], radius=5, fill=CYAN, outline=AMBER, width=4)
    elif kind == 'white':
        dashed([(x, y + 14), (x + 55, y), (x + 110, y + 14)], WHITE, fade=False)
    d.text((x + 128, y + 10), text, font=F(20), fill=WHITE, anchor='lm')
    img.alpha_composite(over)
    over = Image.new('RGBA', (W, H), (0, 0, 0, 0))
    o = ImageDraw.Draw(over)
    d = ImageDraw.Draw(img)

img.convert('RGB').save(OUT, optimize=True)
print(OUT)
