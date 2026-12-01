"""Build the project slide deck (PowerPoint) from the real-robot metrics and
figures produced by ``real_robot_report.py``.

    python analysis/build_deck.py --metrics docs/real_robot/metrics.json \
        --out ../real_logs/SMC_TurtleBot3_Project.pptx
"""

import argparse
import json
import os

from PIL import Image
from pptx import Presentation
from pptx.chart.data import CategoryChartData
from pptx.dml.color import RGBColor
from pptx.enum.chart import XL_CHART_TYPE, XL_LEGEND_POSITION, XL_LABEL_POSITION
from pptx.enum.shapes import MSO_SHAPE
from pptx.enum.text import PP_ALIGN, MSO_ANCHOR
from pptx.util import Inches, Pt

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
IMG = os.path.join(REPO, 'docs', 'real_robot', 'images')
SIMIMG = os.path.join(REPO, 'docs', 'images')

# palette: deep ink + aqua (control/robotics), blue and orange match the charts
INK = RGBColor(0x14, 0x1E, 0x2E)
INK2 = RGBColor(0x55, 0x5F, 0x6D)
MUTED = RGBColor(0x8A, 0x93, 0x9F)
AQUA = RGBColor(0x00, 0xB8, 0x94)
AQUA_DK = RGBColor(0x00, 0x8A, 0x6E)
BLUE = RGBColor(0x25, 0x7D, 0xE0)
ORANGE = RGBColor(0xF4, 0x72, 0x30)
CARD = RGBColor(0xF1, 0xF4, 0xF7)
WHITE = RGBColor(0xFF, 0xFF, 0xFF)
DARK_BG = RGBColor(0x10, 0x18, 0x26)
DARK_TXT2 = RGBColor(0xB8, 0xC2, 0xCF)
FONT = 'Calibri'

W, H = 13.333, 7.5
MX = 0.6


# ------------------------------------------------------------------ helpers
def bg(slide, color):
    f = slide.background.fill
    f.solid()
    f.fore_color.rgb = color


def text(slide, x, y, w, h, paras, anchor=MSO_ANCHOR.TOP, name=None):
    """paras: list of dicts {t, size, bold, color, italic, align, space, bullet}
    or (t, size, ...) shorthand; t may be a list of (text, overrides) runs."""
    tb = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    if name:
        tb.name = name
    tf = tb.text_frame
    tf.word_wrap = True
    tf.vertical_anchor = anchor
    tf.margin_left = tf.margin_right = Inches(0)
    tf.margin_top = tf.margin_bottom = Inches(0)
    for i, p in enumerate(paras):
        para = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        para.alignment = p.get('align', PP_ALIGN.LEFT)
        para.space_after = Pt(p.get('space', 6))
        if p.get('bullet'):
            _bullet(para)
        runs = p['t'] if isinstance(p['t'], list) else [(p['t'], {})]
        for rt, ov in runs:
            r = para.add_run()
            r.text = rt
            f = r.font
            f.name = ov.get('font', FONT)
            f.size = Pt(ov.get('size', p.get('size', 16)))
            f.bold = ov.get('bold', p.get('bold', False))
            f.italic = ov.get('italic', p.get('italic', False))
            f.color.rgb = ov.get('color', p.get('color', INK))
    return tb


def _bullet(para):
    from pptx.oxml.ns import qn
    pPr = para._p.get_or_add_pPr()
    pPr.set('marL', str(int(Inches(0.25))))
    pPr.set('indent', str(-int(Inches(0.22))))
    for tag in ('a:buNone', 'a:buChar', 'a:buAutoNum'):
        for e in pPr.findall(qn(tag)):
            pPr.remove(e)
    bf = pPr.makeelement(qn('a:buFont'), {'typeface': 'Arial'})
    bc = pPr.makeelement(qn('a:buChar'), {'char': '•'})
    pPr.append(bf)
    pPr.append(bc)


def title(slide, t, sub=None, dark=False):
    text(slide, MX, 0.42, W - 2 * MX, 0.75,
         [{'t': t, 'size': 32, 'bold': True, 'color': WHITE if dark else INK}],
         anchor=MSO_ANCHOR.TOP, name='Title')
    if sub:
        text(slide, MX, 1.12, W - 2 * MX, 0.45,
             [{'t': sub, 'size': 16, 'color': DARK_TXT2 if dark else INK2}], name='Subtitle')


def rect(slide, x, y, w, h, fill, rounded=True, line=None, name=None):
    shp = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE if rounded else MSO_SHAPE.RECTANGLE,
                                 Inches(x), Inches(y), Inches(w), Inches(h))
    if rounded:
        shp.adjustments[0] = 0.08
    shp.fill.solid()
    shp.fill.fore_color.rgb = fill
    if line is None:
        shp.line.fill.background()
    else:
        shp.line.color.rgb = line
        shp.line.width = Pt(1.25)
    shp.shadow.inherit = False
    if name:
        shp.name = name
    return shp


def chip(slide, x, y, label, fill=AQUA, d=0.42, size=14):
    c = slide.shapes.add_shape(MSO_SHAPE.OVAL, Inches(x), Inches(y), Inches(d), Inches(d))
    c.fill.solid()
    c.fill.fore_color.rgb = fill
    c.line.fill.background()
    c.shadow.inherit = False
    tf = c.text_frame
    tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0
    p = tf.paragraphs[0]
    p.alignment = PP_ALIGN.CENTER
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    r = p.add_run()
    r.text = label
    r.font.size = Pt(size)
    r.font.bold = True
    r.font.name = FONT
    r.font.color.rgb = WHITE
    return c


def picture(slide, path, x, y, w, h, align='center'):
    """Fit an image inside the box, preserving aspect ratio."""
    iw, ih = Image.open(path).size
    s = min(w / iw, h / ih)
    pw, ph = iw * s, ih * s
    px = x + (w - pw) / 2 if align == 'center' else x
    py = y + (h - ph) / 2
    pic = slide.shapes.add_picture(path, Inches(px), Inches(py), Inches(pw), Inches(ph))
    pic.name = os.path.basename(path)
    return pic


def stat(slide, x, y, w, big, label, color=AQUA_DK, big_size=40, dark=False):
    text(slide, x, y, w, 0.75, [{'t': big, 'size': big_size, 'bold': True, 'color': color}])
    text(slide, x, y + 0.78, w, 0.7,
         [{'t': label, 'size': 13, 'color': DARK_TXT2 if dark else INK2}])


def footer(slide, n, dark=False):
    text(slide, W - MX - 3.0, H - 0.42, 3.0, 0.25,
         [{'t': 'SMC TurtleBot3  |  %d' % n, 'size': 10, 'align': PP_ALIGN.RIGHT,
           'color': DARK_TXT2 if dark else MUTED}])


def style_chart(chart, colors, legend=True, number_format='0.0'):
    chart.font.name = FONT
    chart.font.size = Pt(11)
    chart.font.color.rgb = INK2
    chart.has_legend = legend
    if legend:
        chart.legend.position = XL_LEGEND_POSITION.TOP
        chart.legend.include_in_layout = False
        chart.legend.font.size = Pt(11)
    plot = chart.plots[0]
    plot.gap_width = 60
    plot.has_data_labels = True
    dl = plot.data_labels
    dl.number_format = number_format
    dl.number_format_is_linked = False
    dl.font.size = Pt(10)
    dl.font.color.rgb = INK
    dl.position = XL_LABEL_POSITION.OUTSIDE_END
    for s, c in zip(plot.series, colors):
        s.format.fill.solid()
        s.format.fill.fore_color.rgb = c
    va = chart.value_axis
    va.has_major_gridlines = True
    va.major_gridlines.format.line.color.rgb = RGBColor(0xE3, 0xE7, 0xEC)
    va.format.line.fill.background()
    va.tick_labels.font.size = Pt(10)
    ca = chart.category_axis
    ca.format.line.color.rgb = RGBColor(0xC8, 0xCE, 0xD6)
    ca.tick_labels.font.size = Pt(11)


# ------------------------------------------------------------------ slides
def build(metrics, out):
    M = {m['run']: m for m in metrics}
    prs = Presentation()
    prs.slide_width, prs.slide_height = Inches(W), Inches(H)
    blank = prs.slide_layouts[6]
    n = [0]

    def new(dark=False):
        s = prs.slides.add_slide(blank)
        n[0] += 1
        if dark:
            bg(s, DARK_BG)
        if n[0] > 1:
            footer(s, n[0], dark)
        return s

    free = ['R1_A', 'R1_B', 'R1_C', 'R1_D', 'R2_line', 'R2_sine', 'R2_random', 'R2_circle',
            'R2_figure8', 'R3_try1_box_not_seen']
    free_rms = [M[r]['rmse_position_m'] * 1e3 for r in free if r in M]

    # 1 -------------------------------------------------------------- title
    s = new(dark=True)
    text(s, MX, 1.9, 9.5, 0.4, [{'t': 'AR521 PROJECT', 'size': 14, 'bold': True,
                                 'color': AQUA}])
    text(s, MX, 2.4, 10.5, 1.9,
         [{'t': 'Sliding Mode Control for TurtleBot3', 'size': 46, 'bold': True, 'color': WHITE,
           'space': 4},
          {'t': 'Trajectory tracking with LiDAR obstacle avoidance, from simulation to the real robot',
           'size': 20, 'color': DARK_TXT2}])
    text(s, MX, 5.2, 8, 0.4,
         [{'t': 'ROS 2 Jazzy  ·  Gazebo Harmonic  ·  13 real-robot runs  ·  December 2026',
           'size': 14, 'color': DARK_TXT2}])
    s.notes_slide.notes_text_frame.text = (
        'Project overview: a kinematic sliding-mode controller for a differential-drive TurtleBot3, '
        'with a LiDAR safety filter, validated offline, in Gazebo and on the physical robot.')

    # 2 -------------------------------------------------------------- at a glance
    s = new()
    title(s, 'The project at a glance',
          'One ROS 2 node runs in simulation and on the robot; only the parameter file changes')
    reqs = [
        ('1', 'Varying start and goal', 'Trajectory is generated from the robot\'s actual pose at start-up; goal x, y, yaw are launch arguments'),
        ('2', 'Random and desired trajectories', 'Line, sine, circle, figure-8, waypoints and seeded random splines'),
        ('3', 'Obstacle avoidance', 'LiDAR corridor check as a safety filter, plus a reference-time governor'),
        ('4', 'Modelling and control', 'Unicycle model, Kanayama error, two sliding surfaces, Lyapunov proof'),
        ('5', 'Sensors and feedback', '/odom, /imu, /scan with TF, sensor watchdogs, 20 Hz CSV logging'),
    ]
    y0 = 1.85
    for i, (k, h, d) in enumerate(reqs):
        y = y0 + i * 1.0
        chip(s, MX, y + 0.05, k)
        text(s, MX + 0.6, y, 7.2, 0.9,
             [{'t': h, 'size': 17, 'bold': True, 'space': 2}, {'t': d, 'size': 14, 'color': INK2}])
    rect(s, 8.75, 1.85, 3.98, 4.85, CARD)
    stat(s, 9.1, 2.1, 3.4, '13', 'logged runs on a real TurtleBot3 Burger')
    stat(s, 9.1, 3.6, 3.4, '%.1f–%.1f mm' % (min(free_rms), max(free_rms)),
         'RMS tracking error, obstacle-free runs (odometry)', big_size=34)
    stat(s, 9.1, 5.1, 3.4, '1', 'open failure mode: orbiting a box next to the goal',
         color=ORANGE)
    s.notes_slide.notes_text_frame.text = (
        'The five project requirements and where each is handled. Right: the headline numbers '
        'from the real-robot campaign.')

    # 3 -------------------------------------------------------------- architecture
    s = new()
    title(s, 'Architecture: SMC with a minimally invasive safety filter',
          'The avoidance layer passes the SMC command through unchanged whenever the path is clear')
    boxes = [
        (MX, 'Trajectory\ngenerator', 'line, sine, circle,\nfigure-8, random', CARD, INK),
        (MX + 2.5, 'Sliding mode\ncontroller', 'v, ω from two\nsliding surfaces', AQUA, WHITE),
        (MX + 5.0, 'Safety filter', 'LiDAR corridor check,\ndetour heading', CARD, INK),
        (MX + 7.5, 'Limits and\nramps', 'v ≤ 0.15 m/s\n|ω| ≤ 1.5 rad/s', CARD, INK),
        (MX + 10.0, 'TurtleBot3', '/cmd_vel\n(TwistStamped)', INK, WHITE),
    ]
    by, bw, bh = 2.05, 2.05, 1.65
    for x, h, d, fill, fg in boxes:
        r = rect(s, x, by, bw, bh, fill)
        tf = r.text_frame
        tf.word_wrap = True
        tf.vertical_anchor = MSO_ANCHOR.MIDDLE
        for i, (t, sz, b) in enumerate(((h, 16, True), (d, 12, False))):
            p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
            p.alignment = PP_ALIGN.CENTER
            p.space_after = Pt(4)
            r_ = p.add_run()
            r_.text = t
            r_.font.size = Pt(sz)
            r_.font.bold = b
            r_.font.name = FONT
            r_.font.color.rgb = fg if b else (fg if fg == WHITE else INK2)
    for i in range(4):
        x1 = MX + i * 2.5 + bw
        a = s.shapes.add_shape(MSO_SHAPE.RIGHT_ARROW, Inches(x1 + 0.08), Inches(by + bh / 2 - 0.14),
                               Inches(0.3), Inches(0.28))
        a.fill.solid()
        a.fill.fore_color.rgb = MUTED
        a.line.fill.background()
    # feedback row
    rect(s, MX, 4.25, W - 2 * MX, 0.8, CARD)
    text(s, MX + 0.3, 4.25, W - 2 * MX - 0.6, 0.8,
         [{'t': [('Feedback:  ', {'bold': True}),
                 ('/odom pose (IMU-fused)  ·  /scan LiDAR transformed by TF  ·  '
                  '/imu gyro (optional complementary filter)  ·  watchdogs stop the robot on stale data',
                  {'color': INK2})], 'size': 14}], anchor=MSO_ANCHOR.MIDDLE)
    # phase machine
    text(s, MX, 5.35, 4, 0.35, [{'t': 'Phase machine', 'size': 16, 'bold': True}])
    phases = [('TRACK', AQUA), ('REJOIN', ORANGE), ('GOAL', BLUE), ('ALIGN', BLUE), ('DONE', INK)]
    for i, (p, c) in enumerate(phases):
        x = MX + i * 2.5
        r = rect(s, x, 5.8, 1.9, 0.6, c)
        tf = r.text_frame
        tf.vertical_anchor = MSO_ANCHOR.MIDDLE
        pp = tf.paragraphs[0]
        pp.alignment = PP_ALIGN.CENTER
        rr = pp.add_run()
        rr.text = p
        rr.font.size = Pt(14)
        rr.font.bold = True
        rr.font.name = FONT
        rr.font.color.rgb = WHITE
        if i < 4:
            a = s.shapes.add_shape(MSO_SHAPE.RIGHT_ARROW, Inches(x + 2.0), Inches(5.96),
                                   Inches(0.4), Inches(0.28))
            a.fill.solid()
            a.fill.fore_color.rgb = MUTED
            a.line.fill.background()
    text(s, MX, 6.5, W - 2 * MX, 0.35,
         [{'t': 'REJOIN only when the robot is more than e_pause = 0.5 m from the reference; '
                'ALIGN only when a goal yaw is requested', 'size': 12, 'color': INK2}])
    s.notes_slide.notes_text_frame.text = (
        'Data flow from reference generation to the wheel command, and the phase machine '
        'logged in every CSV.')

    # 4 -------------------------------------------------------------- model
    s = new()
    title(s, 'Model: unicycle kinematics and robot-frame tracking error')
    rect(s, MX, 1.6, 5.9, 4.6, CARD)
    text(s, MX + 0.35, 1.85, 5.3, 4.5, [
        {'t': 'Robot', 'size': 18, 'bold': True, 'color': AQUA_DK, 'space': 4},
        {'t': 'q = [x, y, θ],  u = [v, ω]', 'size': 18, 'italic': True},
        {'t': 'ẋ = v cosθ,   ẏ = v sinθ,   θ̇ = ω', 'size': 18,
         'italic': True, 'space': 14},
        {'t': 'Reference', 'size': 18, 'bold': True, 'color': AQUA_DK, 'space': 4},
        {'t': 'Same model, driven by (vᵣ, ωᵣ) from an arc-length path with a smooth '
              'trapezoidal speed profile: θᵣ = atan2(P′), ωᵣ = κ·ṡ',
         'size': 15, 'color': INK2, 'space': 14},
        {'t': 'TurtleBot3 Burger', 'size': 18, 'bold': True, 'color': AQUA_DK, 'space': 4},
        {'t': 'wheel radius 0.033 m, track 0.160 m; firmware converts (v, ω) to wheel speeds',
         'size': 15, 'color': INK2},
    ])
    rect(s, 6.83, 1.6, 5.9, 4.6, CARD)
    text(s, 7.18, 1.85, 5.3, 4.5, [
        {'t': 'Tracking error (Kanayama, 1990)', 'size': 18, 'bold': True, 'color': AQUA_DK,
         'space': 4},
        {'t': 'xₑ =  cosθ (xᵣ−x) + sinθ (yᵣ−y)', 'size': 18, 'italic': True,
         'space': 2},
        {'t': 'yₑ = −sinθ (xᵣ−x) + cosθ (yᵣ−y)', 'size': 16,
         'italic': True, 'space': 2},
        {'t': 'θₑ = θᵣ − θ', 'size': 18, 'italic': True, 'space': 14},
        {'t': 'Error dynamics', 'size': 18, 'bold': True, 'color': AQUA_DK, 'space': 4},
        {'t': 'ẋₑ = ω yₑ − v + vᵣ cosθₑ', 'size': 18, 'italic': True, 'space': 2},
        {'t': 'ẏₑ = −ω xₑ + vᵣ sinθₑ', 'size': 18, 'italic': True, 'space': 2},
        {'t': 'θ̇ₑ = ωᵣ − ω', 'size': 18, 'italic': True, 'space': 14},
        {'t': 'xₑ = along-track, yₑ = cross-track, θₑ = heading error', 'size': 14,
         'color': INK2},
    ])
    s.notes_slide.notes_text_frame.text = (
        'The nonholonomic unicycle model and the error expressed in the robot frame. '
        'These three error signals are logged as x_e, y_e, theta_e.')

    # 5 -------------------------------------------------------------- control law
    s = new()
    title(s, 'Control: two sliding surfaces and an exponential reaching law')
    cols = [
        ('Sliding surfaces', [
            's₁ = xₑ',
            's₂ = θₑ + atan(k₀ σ(vᵣ) yₑ)',
            'σ(v) = v / √(v² + ε²)',
        ], 'On s₂ = 0 the cross-track error decays at rate k₀|vᵣ|, forwards or in '
           'reverse: about 7× faster than the textbook atan(k₀ vᵣ yₑ) at 0.15 m/s.'),
        ('Reaching law', [
            'ṡᵢ = −Qᵢ sᵢ − Pᵢ sat(sᵢ/φᵢ)',
        ], 'Solving for the inputs gives closed-form ω and v; the denominator 1 + Aᵧxₑ is '
           'bounded below by 0.3. A boundary layer φ replaces sign() to suppress chattering.'),
        ('Stability', [
            'V = ½(s₁² + s₂²)',
            'V̇ = −Σ (Qᵢ sᵢ² + Pᵢ|sᵢ|) < 0',
        ], 'Surfaces are reached in finite time and stay invariant under matched disturbances '
           '|dᵢ| < Pᵢ (wheel slip, actuator lag).'),
    ]
    cw = (W - 2 * MX - 2 * 0.35) / 3
    for i, (h, eqs, note) in enumerate(cols):
        x = MX + i * (cw + 0.35)
        rect(s, x, 1.6, cw, 3.0, CARD)
        paras = [{'t': h, 'size': 18, 'bold': True, 'color': AQUA_DK, 'space': 8}]
        paras += [{'t': e, 'size': 18, 'italic': True, 'space': 4} for e in eqs]
        paras += [{'t': note, 'size': 13, 'color': INK2}]
        paras[-2]['space'] = 12
        text(s, x + 0.3, 1.85, cw - 0.6, 3.3, paras)
    # gains table
    gains = [('Gains', 'k₀', 'Q₁', 'P₁', 'Q₂', 'P₂', 'φ₁', 'φ₂',
              'v max', 'ω max'),
             ('Simulation', '3.0', '1.0', '0.15', '3.0', '0.6', '0.05 m', '0.10 rad', '0.22', '2.84'),
             ('Real robot', '2.5', '0.8', '0.08', '2.0', '0.4', '0.06 m', '0.15 rad', '0.15', '1.5')]
    tbl = s.shapes.add_table(3, len(gains[0]), Inches(MX), Inches(4.95), Inches(W - 2 * MX),
                             Inches(1.15)).table
    for r, row in enumerate(gains):
        for c, v in enumerate(row):
            cell = tbl.cell(r, c)
            cell.text = v
            p = cell.text_frame.paragraphs[0]
            p.alignment = PP_ALIGN.CENTER if c else PP_ALIGN.LEFT
            f = p.runs[0].font
            f.size = Pt(13)
            f.name = FONT
            f.bold = r == 0 or c == 0
            f.color.rgb = WHITE if r == 0 else INK
            cell.fill.solid()
            cell.fill.fore_color.rgb = INK if r == 0 else (CARD if r == 1 else WHITE)
            cell.margin_top = cell.margin_bottom = Inches(0.05)
    s.notes_slide.notes_text_frame.text = (
        'Surfaces, reaching law and Lyapunov argument. The hardware gains are softer with wider '
        'boundary layers than simulation, to cope with slip, latency and an imperfect LiDAR.')

    # 6 -------------------------------------------------------------- avoidance
    s = new()
    title(s, 'Obstacle avoidance: a safety filter plus a reference-time governor')
    steps = [
        ('1', 'Corridor check', 'Project the SMC command forward; if a corridor of width 2(r + margin) '
                                'is clear of LiDAR points, pass it through unchanged'),
        ('2', 'Detour heading', 'If blocked, score a fan of headings by angle to a look-ahead point '
                                '2 s ahead on the reference; low-pass filter and side-switch penalty'),
        ('3', 'Latch and slow down', 'Stay latched until line-of-sight is clear; scale speed with '
                                     'free distance, stop inside 0.20 m'),
        ('4', 'Govern the reference', 'Reference time advances at rate r ∈ [0, 1], falling as the '
                                      'error grows; REJOIN if more than 0.5 m behind'),
    ]
    for i, (k, h, d) in enumerate(steps):
        y = 1.65 + i * 1.22
        chip(s, MX, y + 0.04, k, fill=ORANGE if i < 3 else AQUA)
        text(s, MX + 0.6, y, 5.3, 1.15,
             [{'t': h, 'size': 17, 'bold': True, 'space': 2}, {'t': d, 'size': 14, 'color': INK2}])
    picture(s, os.path.join(SIMIMG, 'gazebo_figure8_obstacles.png'), 6.7, 1.6, 6.05, 4.5)
    text(s, 6.7, 6.25, 6.05, 0.5,
         [{'t': 'Gazebo: figure-8 through an obstacle course, 38 % of the time avoiding, '
                'closest return 0.17 m, no contact', 'size': 12, 'color': INK2}])
    s.notes_slide.notes_text_frame.text = (
        'The avoidance layer only intervenes when the commanded direction is blocked. '
        'The governor keeps the reference from running away during a detour.')

    # 7 -------------------------------------------------------------- simulation
    s = new()
    title(s, 'Simulation first: millimetre tracking, zero collisions')
    picture(s, os.path.join(SIMIMG, 'offline_figure8_disturbance.png'), MX, 1.55, 7.4, 4.5)
    text(s, MX, 6.15, 7.4, 0.5,
         [{'t': 'Offline: figure-8 from a (−0.5 m, 0.4 m, 1.5 rad) offset with a 0.3 rad/s '
                'disturbance and sensor noise', 'size': 12, 'color': INK2}])
    rect(s, 8.4, 1.55, 4.33, 5.1, CARD)
    stat(s, 8.75, 1.8, 3.8, '0.8–3.3 mm', 'offline RMS error across line, circle, '
                                               'figure-8, sine, random', big_size=32)
    stat(s, 8.75, 3.3, 3.8, '100 / 100', 'random obstacle fields reached the goal with no '
                                          'collision (min clearance 6.9 cm)', big_size=32)
    stat(s, 8.75, 4.8, 3.8, '1.4 mm', 'Gazebo RMS on an empty-world line; 7 mm ground-truth '
                                      'goal error', big_size=32)
    s.notes_slide.notes_text_frame.text = (
        'Simulation results from the README: offline closed loop with actuator lag, '
        'and Gazebo Harmonic with realistic sensor models.')

    # 8 -------------------------------------------------------------- section: real robot
    s = new(dark=True)
    text(s, MX, 1.4, 11, 0.4, [{'t': 'REAL ROBOT CAMPAIGN', 'size': 14, 'bold': True,
                                'color': AQUA}])
    text(s, MX, 1.85, 11.5, 1.0, [{'t': 'Three experiment series, 13 logged runs', 'size': 36,
                                   'bold': True, 'color': WHITE}])
    series = [
        ('R1', 'Square', '4 chained 1.1 m line legs with an in-place turn to the next heading', '4 runs'),
        ('R2', 'Trajectory library', 'Line, sine, random spline, circle (r 0.7 m), figure-8; '
                                     'circle and figure-8 repeated near obstacles', '7 runs'),
        ('R3', 'Obstacle on a line', 'A box placed on a 1.2 m line: first not seen, then seen', '2 runs'),
    ]
    cw = (W - 2 * MX - 2 * 0.35) / 3
    for i, (k, h, d, c) in enumerate(series):
        x = MX + i * (cw + 0.35)
        rect(s, x, 3.3, cw, 2.6, RGBColor(0x1B, 0x27, 0x3A))
        chip(s, x + 0.3, 3.55, k, fill=[BLUE, AQUA, ORANGE][i], d=0.6, size=16)
        text(s, x + 1.05, 3.6, cw - 1.3, 0.5, [{'t': h, 'size': 20, 'bold': True, 'color': WHITE}])
        text(s, x + 0.3, 4.35, cw - 0.6, 1.1, [{'t': d, 'size': 14, 'color': DARK_TXT2}])
        text(s, x + 0.3, 5.35, cw - 0.6, 0.4, [{'t': c, 'size': 14, 'bold': True, 'color': AQUA}])
    text(s, MX, 6.3, W - 2 * MX, 0.6,
         [{'t': 'TurtleBot3 Burger · vᵣ = 0.10 m/s · 20 Hz control and logging · '
                'positions from wheel/IMU odometry (no external tracking system)',
           'size': 14, 'color': DARK_TXT2}])
    s.notes_slide.notes_text_frame.text = (
        'All 13 CSV logs from real_logs. Note: every position in this section is odometry, so '
        'errors are tracking errors relative to what the robot believes, not absolute ground truth.')

    # 9 -------------------------------------------------------------- overview
    s = new()
    title(s, 'All 13 runs: tight tracking until obstacles force a detour')
    picture(s, os.path.join(IMG, 'overview_paths.png'), MX, 1.25, W - 2 * MX, 5.75)
    s.notes_slide.notes_text_frame.text = (
        'Dashed grey is the reference, blue the odometry path, orange where avoidance was active. '
        'Obstacle-free runs overlay the reference; the two v2 repeats and R3_try2 show detours.')

    # 10 ------------------------------------------------------------- R1 square
    s = new()
    title(s, 'R1: four chained legs close a 1.1 m square within 12.5 mm',
          'Each leg starts where the previous one stopped, in the same odometry frame')
    picture(s, os.path.join(IMG, 'square_R1.png'), MX, 1.75, 8.6, 4.9)
    rect(s, 9.55, 1.75, 3.18, 4.9, CARD)
    r1 = [M[k] for k in ('R1_A', 'R1_B', 'R1_C', 'R1_D') if k in M]
    stat(s, 9.85, 1.95, 2.7, '%.1f–%.1f mm' % (min(m['rmse_position_m'] for m in r1) * 1e3,
                                                   max(m['rmse_position_m'] for m in r1) * 1e3),
         'RMS error per leg', big_size=30)
    stat(s, 9.85, 3.45, 2.7, '≤ %.0f mm' % (max(m['max_position_err_m'] for m in r1) * 1e3),
         'peak error, at start and stop of each leg', big_size=30)
    stat(s, 9.85, 4.95, 2.7, '13.8 s', 'per leg including the in-place ALIGN turn',
         big_size=30)
    s.notes_slide.notes_text_frame.text = (
        'Error peaks at the start (acceleration ramp) and the end (deceleration) of each leg, '
        'and sits around 2 mm in between. Spikes are single-sample odometry steps.')

    # 11 ------------------------------------------------------------- per-run accuracy chart
    s = new()
    title(s, 'Obstacle-free runs: RMS error stays below 1 cm on every shape')
    cd = CategoryChartData()
    labels = [r.replace('R3_try1_box_not_seen', 'R3_try1') for r in free if r in M]
    cd.categories = labels
    cd.add_series('RMS error [mm]', [round(M[r]['rmse_position_m'] * 1e3, 1) for r in free if r in M])
    cd.add_series('Max error [mm]', [round(M[r]['max_position_err_m'] * 1e3, 1) for r in free if r in M])
    gf = s.shapes.add_chart(XL_CHART_TYPE.COLUMN_CLUSTERED, Inches(MX), Inches(1.45),
                            Inches(8.6), Inches(5.3), cd)
    style_chart(gf.chart, [AQUA, RGBColor(0xA9, 0xB4, 0xC2)])
    gf.chart.value_axis.has_title = True
    gf.chart.value_axis.axis_title.text_frame.text = 'position error [mm]'
    gf.chart.value_axis.axis_title.text_frame.paragraphs[0].runs[0].font.size = Pt(11)
    text(s, 9.55, 1.65, 3.18, 5.0, [
        {'t': 'Curvature drives the error', 'size': 18, 'bold': True, 'space': 6},
        {'t': 'Straight legs: about 3 mm RMS.', 'size': 15, 'bullet': True, 'color': INK2},
        {'t': 'Sine and circle: about 8 mm RMS, max 30–41 mm, when ω changes fastest.',
         'size': 15, 'bullet': True, 'color': INK2},
        {'t': 'R2_sine starts 0.92 rad off heading, so ω saturates for about 1 s '
              '(see next slides).', 'size': 15, 'bullet': True, 'color': INK2},
        {'t': 'R3_try1: the box was never seen, so it ran as a plain line.', 'size': 15,
         'bullet': True, 'color': INK2},
    ])
    s.notes_slide.notes_text_frame.text = (
        'RMS and max position error during the TRACK phase for every run without an avoidance '
        'event. Values from docs/real_robot/metrics.md.')

    # 12 ------------------------------------------------------------- sim vs real
    s = new()
    title(s, 'Real robot vs simulation: up to 10× larger error, still under 1 cm')
    sim = {'line': 1.2, 'circle': 0.8, 'figure8': 0.9, 'sine': 3.3, 'random': 3.1}
    keys = [k for k in sim if 'R2_' + k in M]
    cd = CategoryChartData()
    cd.categories = keys
    cd.add_series('Offline simulation', [sim[k] for k in keys])
    cd.add_series('Real TurtleBot3', [round(M['R2_' + k]['rmse_position_m'] * 1e3, 1) for k in keys])
    gf = s.shapes.add_chart(XL_CHART_TYPE.COLUMN_CLUSTERED, Inches(MX), Inches(1.45),
                            Inches(7.6), Inches(5.3), cd)
    style_chart(gf.chart, [BLUE, ORANGE])
    gf.chart.value_axis.has_title = True
    gf.chart.value_axis.axis_title.text_frame.text = 'RMS position error [mm]'
    gf.chart.value_axis.axis_title.text_frame.paragraphs[0].runs[0].font.size = Pt(11)
    rect(s, 8.6, 1.6, 4.13, 5.05, CARD)
    text(s, 8.9, 1.85, 3.6, 4.7, [
        {'t': 'Why the gap', 'size': 18, 'bold': True, 'space': 6},
        {'t': 'Softer hardware gains and wider boundary layers (φ₂ 0.15 vs 0.10 rad).',
         'size': 15, 'bullet': True, 'color': INK2},
        {'t': 'Odometry is quantised: single-sample jumps of 5–10 mm appear in every run.',
         'size': 15, 'bullet': True, 'color': INK2},
        {'t': 'Wheel slip, motor deadband and Wi-Fi latency are not in the offline model.',
         'size': 15, 'bullet': True, 'color': INK2},
        {'t': 'Caveat: shape sizes and speeds differ between simulation and hardware runs.',
         'size': 13, 'italic': True, 'color': INK2},
    ])
    s.notes_slide.notes_text_frame.text = (
        'Simulation values are the offline closed-loop numbers from the README; real values '
        'are R2 runs. The comparison is indicative because path sizes differ.')

    # 13 ------------------------------------------------------------- inside a run
    s = new()
    title(s, 'Inside one run: R2_sine reaches the sliding surface in about 1 s')
    picture(s, os.path.join(IMG, 'runs', 'R2_sine.png'), MX, 1.35, 8.9, 5.4)
    text(s, 9.75, 1.6, 2.98, 5.1, [
        {'t': 'What the log shows', 'size': 18, 'bold': True, 'space': 6},
        {'t': 'Start: θₑ = 0.92 rad because the sine leaves at 43° while the robot faces 0°.',
         'size': 14, 'bullet': True, 'color': INK2},
        {'t': 'ω saturates at 1.5 rad/s, then s₂ enters the boundary layer and stays there.',
         'size': 14, 'bullet': True, 'color': INK2},
        {'t': 'After that, errors stay within a few mm and 0.1 rad.', 'size': 14,
         'bullet': True, 'color': INK2},
        {'t': 'v tracks vᵣ = 0.10 m/s throughout.', 'size': 14, 'bullet': True,
         'color': INK2},
    ])
    s.notes_slide.notes_text_frame.text = (
        'A per-run dashboard; the same figure exists for every run in '
        'docs/real_robot/images/runs/.')

    # 14 ------------------------------------------------------------- phase portraits + effort
    s = new()
    title(s, 'Sliding behaviour: smooth commands inside the boundary layer')
    picture(s, os.path.join(IMG, 'sliding_phase_portraits.png'), MX, 1.35, W - 2 * MX, 3.25)
    cards = [
        ('100 %', 'of TRACK samples inside the layer on line, circle and figure-8; '
                  '93 % on sine (initial reaching phase)'),
        ('0.06–0.74', 'rad/s² mean |Δω|/Δt across runs: smooth commands, '
                           'no high-frequency switching'),
        ('≤ 3.5 %', 'of the time at the ω limit; on R1 this is the in-place ALIGN turn'),
    ]
    cw = (W - 2 * MX - 2 * 0.35) / 3
    for i, (b, l) in enumerate(cards):
        x = MX + i * (cw + 0.35)
        rect(s, x, 4.85, cw, 1.85, CARD)
        stat(s, x + 0.3, 5.0, cw - 0.6, b, l, big_size=30)
    s.notes_slide.notes_text_frame.text = (
        'Surfaces normalised by the boundary-layer width: the grey square is |s/phi| <= 1. '
        'Chattering indicator and saturation fractions are in control_effort.png.')

    # 15 ------------------------------------------------------------- obstacle runs
    s = new()
    title(s, 'Obstacle runs: two clean detours, one unseen box, one orbit')
    picture(s, os.path.join(IMG, 'obstacle_runs.png'), MX, 1.3, W - 2 * MX, 4.3)
    obs = [
        ('R3_try1', 'Closest return stayed above 2.08 m: the box was below or outside the scan '
                    'plane, so the robot drove the line as if it were empty.'),
        ('R2_circle_v2', 'Avoided %.0f %% of the time, REJOIN after a 0.5 m lag, then rejoined '
                         'and finished %.0f mm from the goal.' % (M['R2_circle_v2']['avoidance_frac'] * 100,
                                                                   M['R2_circle_v2']['final_goal_err_m'] * 1e3)),
        ('R2_figure8_v2', 'Two short detours (%.0f %% of the time), closest return %.2f m, '
                          'DONE without contact.' % (M['R2_figure8_v2']['avoidance_frac'] * 100,
                                                      M['R2_figure8_v2']['min_obstacle_dist_m'])),
    ]
    cw = (W - 2 * MX - 2 * 0.35) / 3
    for i, (h, d) in enumerate(obs):
        x = MX + i * (cw + 0.35)
        text(s, x, 5.75, cw, 1.2, [{'t': h, 'size': 15, 'bold': True, 'space': 2},
                                   {'t': d, 'size': 13, 'color': INK2}])
    s.notes_slide.notes_text_frame.text = (
        'Bottom row: closest LiDAR return, governor rate and avoidance intervals over time. '
        'The governor drops to its 0.35 floor while avoiding, as designed.')

    # 16 ------------------------------------------------------------- failure analysis
    s = new()
    title(s, 'Failure case R3_try2: the robot orbits a box at the goal')
    picture(s, os.path.join(IMG, 'runs', 'R3_try2_orbit.png'), MX, 1.35, 7.6, 4.4)
    m = M['R3_try2_orbit']
    rect(s, 8.55, 1.4, 4.18, 5.3, CARD)
    text(s, 8.85, 1.6, 3.6, 5.0, [
        {'t': 'What happened', 'size': 18, 'bold': True, 'space': 6},
        {'t': 'Box detected at about 1 m; avoidance latched after 2 s and never released.',
         'size': 14, 'bullet': True, 'color': INK2},
        {'t': 'TRACK → REJOIN → GOAL at 21 s; the orbit is centred on the goal (1.2, 0), '
              'so the box sits on or next to it.', 'size': 14, 'bullet': True, 'color': INK2},
        {'t': 'Wall-following at a constant %.2f m for 100 s: %.1f m driven for a 1.2 m line.'
              % (m['min_obstacle_dist_m'], m['path_length_m']), 'size': 14, 'bullet': True,
         'color': INK2, 'space': 12},
        {'t': 'Fixes', 'size': 18, 'bold': True, 'space': 6, 'color': ORANGE},
        {'t': 'Detect "goal unreachable" (goal inside obstacle clearance) and stop with a status.',
         'size': 14, 'bullet': True, 'color': INK2},
        {'t': 'Add a progress watchdog: abort or switch side after a full loop without progress.',
         'size': 14, 'bullet': True, 'color': INK2},
    ])
    text(s, MX, 5.95, 7.6, 0.8,
         [{'t': 'Livelock, not a collision: closest LiDAR return never dropped below %.2f m. '
                'In this run avoidance was active %.0f %% of the time.' % (m['min_obstacle_dist_m'],
                                                                   m['avoidance_frac'] * 100),
           'size': 13, 'color': INK2}])
    s.notes_slide.notes_text_frame.text = (
        'The safety filter did its job (no contact), but the mission layer has no notion of an '
        'unreachable goal. The path circles the goal point at a fixed clearance.')

    # 17 ------------------------------------------------------------- full table
    s = new()
    title(s, 'Results summary: every run (TRACK phase, odometry)')
    hdr = ['Run', 'Result', 'Active [s]', 'RMS [mm]', 'Max [mm]', 'Heading RMS [rad]',
           'Goal err [mm]', 'Path / ref', 'Avoiding [%]', 'Closest [m]']
    order = ['R1_A', 'R1_B', 'R1_C', 'R1_D', 'R2_line', 'R2_sine', 'R2_random', 'R2_circle',
             'R2_circle_v2', 'R2_figure8', 'R2_figure8_v2', 'R3_try1_box_not_seen', 'R3_try2_orbit']
    order = [o for o in order if o in M]
    tbl = s.shapes.add_table(len(order) + 1, len(hdr), Inches(MX), Inches(1.3),
                             Inches(W - 2 * MX), Inches(5.6)).table
    widths = [2.6, 0.95, 1.0, 0.95, 0.95, 1.4, 1.15, 1.0, 1.1, 1.033]
    for i, wd in enumerate(widths):
        tbl.columns[i].width = Inches(wd)
    for c, h in enumerate(hdr):
        cell = tbl.cell(0, c)
        cell.text = h
    for r, k in enumerate(order, start=1):
        mm = M[k]
        vals = [k, mm['final_phase'], '%.1f' % mm['active_duration_s'],
                '%.1f' % (mm['rmse_position_m'] * 1e3), '%.1f' % (mm['max_position_err_m'] * 1e3),
                '%.3f' % mm['rmse_heading_rad'], '%.1f' % (mm['final_goal_err_m'] * 1e3),
                '%.2f' % mm['path_ratio'], '%.0f' % (mm['avoidance_frac'] * 100),
                '%.2f' % mm['min_obstacle_dist_m']]
        for c, v in enumerate(vals):
            tbl.cell(r, c).text = v
    for r in range(len(order) + 1):
        for c in range(len(hdr)):
            cell = tbl.cell(r, c)
            p = cell.text_frame.paragraphs[0]
            p.alignment = PP_ALIGN.LEFT if c == 0 else PP_ALIGN.RIGHT
            f = p.runs[0].font
            f.size = Pt(12)
            f.name = FONT
            f.bold = r == 0
            hi = r > 0 and order[r - 1] in ('R2_circle_v2', 'R2_figure8_v2', 'R3_try2_orbit')
            f.color.rgb = WHITE if r == 0 else (ORANGE if hi and c in (0, 1, 8) else INK)
            if r > 0 and hi and c == 0:
                f.bold = True
            cell.fill.solid()
            cell.fill.fore_color.rgb = INK if r == 0 else (CARD if r % 2 else WHITE)
            cell.margin_top = cell.margin_bottom = Inches(0.03)
            cell.vertical_anchor = MSO_ANCHOR.MIDDLE
    s.notes_slide.notes_text_frame.text = (
        'Full numbers, also in docs/real_robot/metrics.md and metrics.json. Orange rows had '
        'avoidance events; their errors include the intentional detours. Active time ends at DONE; '
        'the raw logs keep recording afterwards.')

    # 18 ------------------------------------------------------------- conclusions
    s = new(dark=True)
    title(s, 'Conclusions and next steps', dark=True)
    cw = (W - 2 * MX - 0.5) / 2
    text(s, MX, 1.5, cw, 0.5, [{'t': 'What the logs show', 'size': 20, 'bold': True,
                               'color': AQUA}])
    text(s, MX, 2.1, cw, 4.6, [
        {'t': 'SMC transfers to hardware unchanged: 2.9–8.5 mm RMS on every obstacle-free '
              'shape, 12.5 mm square closure.', 'size': 16, 'bullet': True, 'color': WHITE,
         'space': 10},
        {'t': 'The boundary layer works: smooth ω, states inside |s/φ| ≤ 1 after reaching.',
         'size': 16, 'bullet': True, 'color': WHITE, 'space': 10},
        {'t': 'The safety filter kept clearance ≥ 0.27 m in every run with obstacles; no contact.',
         'size': 16, 'bullet': True, 'color': WHITE, 'space': 10},
        {'t': 'Weak spots: low obstacles below the LiDAR plane, and goals inside an obstacle\'s '
              'clearance (orbit livelock).', 'size': 16, 'bullet': True, 'color': WHITE},
    ])
    x2 = MX + cw + 0.5
    text(s, x2, 1.5, cw, 0.5, [{'t': 'Next steps', 'size': 20, 'bold': True, 'color': ORANGE}])
    nxt = [
        ('1', 'Ground truth', 'Measure final poses with tape or a motion-capture system; odometry '
                              'errors are relative'),
        ('2', 'Progress watchdog', 'Detect orbiting or unreachable goals and stop with a status'),
        ('3', 'Low obstacles', 'Add a depth camera or bumper for objects under the 2D scan'),
        ('4', 'Faster runs', 'Re-tune Q, P, φ for vᵣ = 0.15 m/s and repeat the library'),
    ]
    for i, (k, h, d) in enumerate(nxt):
        y = 2.1 + i * 1.12
        chip(s, x2, y + 0.03, k, fill=ORANGE)
        text(s, x2 + 0.6, y, cw - 0.6, 1.05,
             [{'t': h, 'size': 16, 'bold': True, 'color': WHITE, 'space': 2},
              {'t': d, 'size': 14, 'color': DARK_TXT2}])
    s.notes_slide.notes_text_frame.text = (
        'Summary of findings and the concrete follow-ups suggested by the failure cases.')

    prs.save(out)
    print('saved', out, 'slides:', n[0])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--metrics', default=os.path.join(REPO, 'docs', 'real_robot', 'metrics.json'))
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    with open(a.metrics) as f:
        build(json.load(f), a.out)


if __name__ == '__main__':
    main()
