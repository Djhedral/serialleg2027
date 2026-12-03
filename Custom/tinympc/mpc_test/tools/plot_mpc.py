#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
从 TinyMPC 的运行输出画图（状态 x、控制量 u，有的话再画迭代次数 iter）。

适用输出格式（tiny_main.cpp 里的 std::cout，每行一步）：
    Target: -100, Control Input: -2, state: 200

也支持 CSV（第一行是表头，可含 x0..xN / u0..uN / target / iter / exitflag 多列），
例如：
    step,target,x,u,iter
    0,-100,200,-2,520

用法：
    python plot_mpc.py run.log                  # 生成 run.svg（无需任何第三方库）
    python plot_mpc.py run.log -o mpc.png       # 装了 matplotlib 时直接出 PNG
    python plot_mpc.py - < run.log              # 从标准输入读
    python plot_mpc.py run.log --umin -2 --umax 2   # 画控制量上下限参考线

如果没有 matplotlib，脚本会自动退回为生成 SVG（浏览器 / VS Code 都能直接打开预览）。
"""

import argparse
import math
import os
import re
import sys

# ---------------------------------------------------------------- 解析
NUM = r'[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?'
RE_TARGET = re.compile(r'target\s*[:=]\s*(' + NUM + ')', re.I)
RE_CONTROL = re.compile(r'control\s*input\s*[:=]\s*(' + NUM + ')', re.I)
RE_U = re.compile(r'(?:^|[,;\s])u(?:\[?\d+\]?)?\s*[:=]\s*(' + NUM + ')', re.I)
RE_STATE = re.compile(r'(?<![A-Za-z_])state\s*[:=]\s*(' + NUM + ')', re.I)
RE_ITER = re.compile(r'\biter(?:ation)?s?\s*[:=]\s*(' + NUM + ')', re.I)
RE_EXIT = re.compile(r'exit\s*flag\s*[:=]\s*(' + NUM + ')', re.I)


def parse_text(text):
    """解析 tiny_main.cpp 那种文本输出。返回 [dict]，每个 dict 形如
    {'state': 200.0, 'u': -2.0, 'target': -100.0, 'iter': 520}"""
    rows = []
    for line in text.splitlines():
        m = RE_STATE.search(line)
        if not m:
            continue
        row = {'state': float(m.group(1))}
        for key, rx in (('target', RE_TARGET), ('u', RE_CONTROL), ('u', RE_U),
                        ('iter', RE_ITER), ('exitflag', RE_EXIT)):
            mm = rx.search(line)
            if mm:
                row[key] = float(mm.group(1))
        # 只接受真正的数据行，过滤 banner/说明行（例如 "bound_state=0" 会被 RE_STATE 误命中）
        if 'u' not in row:
            continue
        rows.append(row)
    return rows


def parse_table(text):
    """解析 CSV / TSV：第一行表头。列名 x / x0 / x1 / u / u0 / target / iter / exitflag。"""
    lines = [ln.strip() for ln in text.splitlines() if ln.strip() and not ln.lstrip().startswith('#')]
    if not lines:
        return []
    sep = ',' if ',' in lines[0] else ('\t' if '\t' in lines[0] else None)
    if sep is None:
        return []
    head = [h.strip().lower() for h in lines[0].split(sep)]
    rows = []
    for ln in lines[1:]:
        cells = [c.strip() for c in ln.split(sep)]
        if len(cells) != len(head):
            continue
        row = {}
        ok = True
        for name, cell in zip(head, cells):
            if cell == '':
                continue
            try:
                row[name] = float(cell)
            except ValueError:
                ok = False
                break
        if ok and row:
            rows.append(row)
    return rows


def pick_keys(rows):
    """按出现顺序挑出状态列 / 控制列。"""
    keys = []
    for r in rows:
        for k in r:
            if k not in keys:
                keys.append(k)
    state_cols = [k for k in keys if k == 'state' or re.fullmatch(r'(x|state)\d*', k)]
    control_cols = [k for k in keys if k in ('u', 'control', 'ctrl') or re.fullmatch(r'(u|control)\d+', k)]
    return state_cols, control_cols


def read_text(path):
    """读日志：自动识别 UTF-8 / UTF-8 BOM / UTF-16（PowerShell 5 的 `>` 会输出 UTF-16）/ GBK。"""
    with open(path, 'rb') as f:
        raw = f.read()
    if raw.startswith(b'\xff\xfe') or raw.startswith(b'\xfe\xff'):
        return raw.decode('utf-16')
    if raw.startswith(b'\xef\xbb\xbf'):
        return raw.decode('utf-8-sig')
    for enc in ('utf-8', 'gbk', 'latin-1'):
        try:
            return raw.decode(enc)
        except UnicodeDecodeError:
            pass
    return raw.decode('utf-8', errors='replace')


# ---------------------------------------------------------------- 小工具
def nice_step(span, n=5):
    if span <= 0 or math.isnan(span):
        return 1.0
    raw = span / max(n - 1, 1)
    mag = 10 ** math.floor(math.log10(raw))
    for mult in (1, 2, 2.5, 5, 10):
        if raw <= mult * mag:
            return mult * mag
    return 10 * mag


def fmt_tick(v, step):
    if step >= 1:
        return '%.0f' % v
    return ('%.' + str(max(0, -int(math.floor(math.log10(step))))) + 'f') % v


def esc(s):
    return (str(s).replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
            .replace('"', '&quot;'))


# ---------------------------------------------------------------- SVG 绘图
COLORS = ['#1f77b4', '#d62728', '#2ca02c', '#9467bd', '#ff7f0e', '#8c564b']


def draw_svg(rows, opts):
    state_cols, control_cols = pick_keys(rows)
    has_iter = any('iter' in r for r in rows)
    has_exit = any('exitflag' in r for r in rows)
    n = len(rows)
    k = list(range(n))

    panels = []
    panels.append(('状态 x', 'state', state_cols, 'target'))
    if control_cols:
        panels.append(('控制量 u', 'control', control_cols, None))
    if has_iter:
        panels.append(('求解迭代次数 iter', 'iter', ['iter'], None))

    W = 1000
    ph = 240
    gap = 64
    top = 78
    bottom = 56
    left, right = 78, 36
    H = top + len(panels) * ph + (len(panels) - 1) * gap + bottom
    pw = W - left - right

    def xp(i):
        return left + (pw * i / max(n - 1, 1))

    def panel_tf(y0, y1, lo, hi):
        def f(v):
            return y0 + (y1 - y0) * (hi - v) / (hi - lo if hi != lo else 1.0)
        return f

    out = []
    out.append('<?xml version="1.0" encoding="UTF-8"?>')
    out.append('<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" '
               'font-family="Microsoft YaHei, Segoe UI, sans-serif" font-size="13">' % (W, H))
    out.append('<rect width="100%%" height="100%%" fill="#ffffff"/>')
    title = opts.title or 'TinyMPC 仿真结果'
    tgt = [r.get('target') for r in rows]
    tgt_vals = [v for v in tgt if v is not None]
    tgt_varying = bool(tgt_vals) and (max(tgt_vals) - min(tgt_vals) > 1e-9)
    sub = '%d 步' % n
    if tgt_vals:
        if tgt_varying:
            sub += '，target 在变：[%g, %g]' % (min(tgt_vals), max(tgt_vals))
        else:
            sub += '，target = %g' % tgt_vals[0]
    out.append('<text x="%d" y="28" font-size="19" font-weight="bold" fill="#222">%s</text>' % (left, esc(title)))
    out.append('<text x="%d" y="48" font-size="12" fill="#888">%s</text>' % (left, esc(sub)))


    for idx, (label, kind, cols, ref_key) in enumerate(panels):
        y0 = top + idx * (ph + gap)
        y1 = y0 + ph
        # 数据范围
        vals = []
        for c in cols:
            vals += [r[c] for r in rows if c in r]
        if ref_key == 'target' and tgt_vals:
            vals += tgt_vals
        if kind == 'control':
            if opts.umin is not None:
                vals.append(opts.umin)
            if opts.umax is not None:
                vals.append(opts.umax)
        if not vals:
            vals = [0.0, 1.0]
        lo, hi = min(vals), max(vals)
        pad = (hi - lo) * 0.08 or max(abs(hi) * 0.1, 1.0)
        lo, hi = lo - pad, hi + pad
        tf = panel_tf(y0, y1, lo, hi)

        out.append('<text x="%d" y="%d" font-size="14" font-weight="bold" fill="#333">%s</text>'
                   % (left, y0 - 6, esc(label)))
        # 网格 + y 轴刻度
        step = nice_step(hi - lo, 5)
        v = math.ceil(lo / step) * step
        while v <= hi + 1e-12:
            y = tf(v)
            out.append('<line x1="%d" y1="%.1f" x2="%d" y2="%.1f" stroke="#e8e8e8" stroke-width="1"/>'
                       % (left, y, W - right, y))
            out.append('<text x="%d" y="%.1f" text-anchor="end" fill="#666" font-size="12">%s</text>'
                       % (left - 8, y + 4, fmt_tick(v, step)))
            v += step
        # 参考线 / 参考轨迹（target 每步在变就画成曲线，否则画一条水平虚线）
        if ref_key == 'target' and tgt_vals:
            if tgt_varying:
                pts = ['%.1f,%.1f' % (xp(i), tf(v)) for i, v in enumerate(tgt) if v is not None]
                out.append('<polyline fill="none" stroke="#999" stroke-width="1.4" '
                           'stroke-dasharray="6,4" points="%s"/>' % ' '.join(pts))
                out.append('<text x="%d" y="%d" font-size="12" fill="#777">target</text>'
                           % (W - right - 50, y0 + 14))
            else:
                y = tf(tgt_vals[0])
                out.append('<line x1="%d" y1="%.1f" x2="%d" y2="%.1f" stroke="#999" '
                           'stroke-width="1.2" stroke-dasharray="6,4"/>' % (left, y, W - right, y))
                out.append('<text x="%d" y="%.1f" font-size="12" fill="#777">target=%g</text>'
                           % (W - right - 90, y - 6, tgt_vals[0]))
        if kind == 'control' and opts.umin is not None:
            y = tf(opts.umin)
            out.append('<line x1="%d" y1="%.1f" x2="%d" y2="%.1f" stroke="#e6a0a0" '
                       'stroke-width="1" stroke-dasharray="4,4"/>' % (left, y, W - right, y))
        if kind == 'control' and opts.umax is not None:
            y = tf(opts.umax)
            out.append('<line x1="%d" y1="%.1f" x2="%d" y2="%.1f" stroke="#e6a0a0" '
                       'stroke-width="1" stroke-dasharray="4,4"/>' % (left, y, W - right, y))
        # 曲线
        for ci, c in enumerate(cols):
            color = COLORS[ci % len(COLORS)]
            pts = []
            for i, r in enumerate(rows):
                if c in r:
                    pts.append('%.1f,%.1f' % (xp(i), tf(r[c])))
            if len(pts) >= 2:
                out.append('<polyline fill="none" stroke="%s" stroke-width="2" '
                           'stroke-linejoin="round" points="%s"/>' % (color, ' '.join(pts)))
            elif len(pts) == 1:
                xx, yy = pts[0].split(',')
                out.append('<circle cx="%s" cy="%s" r="2.5" fill="%s"/>' % (xx, yy, color))
            if len(cols) > 1:
                out.append('<text x="%d" y="%d" font-size="12" fill="%s">%s</text>'
                           % (left + 120 + ci * 90, y0 - 8, color, esc(c)))
        # 控制量饱和点（如果有 exitflag，把求解失败的点标出来）
        if kind == 'control' and has_exit and 'u' in cols:
            for i, r in enumerate(rows):
                if r.get('exitflag', 0) != 0 and 'u' in r:
                    out.append('<circle cx="%.1f" cy="%.1f" r="3" fill="#d62728"/>'
                               % (xp(i), tf(r['u'])))
        # 边框 + x 轴
        out.append('<rect x="%d" y="%d" width="%d" height="%d" fill="none" stroke="#bbbbbb"/>'
                   % (left, y0, pw, ph))
        out.append('<text x="%d" y="%d" text-anchor="middle" fill="#666" font-size="12">步数 k</text>'
                   % (left + pw // 2, y1 + 40))
        for i in (0, n // 4, n // 2, 3 * n // 4, n - 1):
            if 0 <= i < n:
                out.append('<text x="%.1f" y="%d" text-anchor="middle" fill="#666" font-size="12">%d</text>'
                           % (xp(i), y1 + 18, i))

    out.append('</svg>')
    return '\n'.join(out)


# ---------------------------------------------------------------- matplotlib 绘图（可选）
def draw_png(rows, opts, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    state_cols, control_cols = pick_keys(rows)
    n = len(rows)
    k = list(range(n))
    panels = 3 if 'iter' in rows[0] else 2
    fig, axes = plt.subplots(panels, 1, figsize=(10, 3.2 * panels), sharex=True)
    if panels == 1:
        axes = [axes]
    ax = axes[0]
    for ci, c in enumerate(state_cols):
        ax.plot(k, [r.get(c) for r in rows], label=c, color=COLORS[ci % len(COLORS)])
    if 'target' in rows[0]:
        ax.axhline(rows[0]['target'], ls='--', lw=1.2, color='#888',
                   label='target=%g' % rows[0]['target'])
    ax.set_ylabel('state x')
    ax.grid(alpha=0.3)
    ax.legend(loc='best', fontsize=8)

    ax = axes[1]
    for ci, c in enumerate(control_cols):
        ax.plot(k, [r.get(c) for r in rows], label=c, color=COLORS[ci % len(COLORS)])
    if opts.umin is not None:
        ax.axhline(opts.umin, ls=':', lw=1, color='#d62728')
    if opts.umax is not None:
        ax.axhline(opts.umax, ls=':', lw=1, color='#d62728')
    ax.set_ylabel('control u')
    ax.grid(alpha=0.3)
    ax.legend(loc='best', fontsize=8)

    if panels == 3:
        ax = axes[2]
        ax.plot(k, [r.get('iter') for r in rows], color='#2ca02c')
        ax.set_ylabel('iter')
        ax.grid(alpha=0.3)
    axes[-1].set_xlabel('step k')
    fig.suptitle(opts.title or 'TinyMPC 仿真结果')
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    print('已保存 PNG: %s' % path)


# ---------------------------------------------------------------- 主程序
def main():
    ap = argparse.ArgumentParser(description='从 TinyMPC 运行输出画状态/控制量曲线')
    ap.add_argument('input', nargs='?', default='-',
                    help='日志文件路径；"-" 表示从标准输入读（默认）')
    ap.add_argument('-o', '--output', default=None,
                    help='输出文件，.png 需要 matplotlib；默认 输入名_plot.svg（或 .png）')
    ap.add_argument('--title', default=None, help='图标题')
    ap.add_argument('--umin', type=float, default=None, help='控制量下限参考线，如 -2')
    ap.add_argument('--umax', type=float, default=None, help='控制量上限参考线，如 2')
    opts = ap.parse_args()

    if opts.input == '-':
        text = sys.stdin.read()
        base = 'stdin'
    else:
        text = read_text(opts.input)
        base = os.path.splitext(os.path.basename(opts.input))[0]

    rows = parse_text(text)
    if not rows:
        rows = parse_table(text)
    if not rows:
        sys.exit('没有解析到数据。请确认输入里含 "state: ..." 与 "Control Input: ..."，或 CSV 表头。')

    # 去掉 target/iter 的整数化问题：这里只做展示
    print('解析到 %d 步数据' % len(rows))
    if 'target' in rows[0]:
        print('目标 target = %g' % rows[0]['target'])
    states = [r['state'] for r in rows if 'state' in r]
    us = [r['u'] for r in rows if 'u' in r]
    if states:
        err = states[-1] - rows[0].get('target', 0.0)
        print('末状态 x = %.6g，末误差 = %.6g' % (states[-1], err))
    if us:
        print('控制量范围 [%.6g, %.6g]，max|u| = %.6g' % (min(us), max(us), max(abs(v) for v in us)))
        if opts.umin is not None and opts.umax is not None:
            sat = sum(1 for v in us if v <= opts.umin + 1e-6 or v >= opts.umax - 1e-6)
            print('顶到上下限的步数 = %d' % sat)
    if 'exitflag' in rows[0]:
        bad = sum(1 for r in rows if r.get('exitflag', 0) != 0)
        print('求解失败的步数 = %d' % bad)

    out = opts.output
    if out is None:
        out = base + '_plot.svg'      # 默认 SVG（无需第三方库）；想 PNG 就 -o xxx.png
    out_dir = os.path.dirname(os.path.abspath(out))
    if out_dir and not os.path.isdir(out_dir):
        os.makedirs(out_dir, exist_ok=True)

    if out.lower().endswith('.png'):
        try:
            draw_png(rows, opts, out)
            return
        except ImportError:
            svg = os.path.splitext(out)[0] + '.svg'
            print('未安装 matplotlib，改为输出 SVG: %s' % svg)
            with open(svg, 'w', encoding='utf-8') as f:
                f.write(draw_svg(rows, opts))
            return
    with open(out, 'w', encoding='utf-8') as f:
        f.write(draw_svg(rows, opts))
    print('已保存 SVG: %s' % out)


if __name__ == '__main__':
    main()
