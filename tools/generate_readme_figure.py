#!/usr/bin/env python3
"""Generate the README safety-ablation SVG from tracked JSON evidence."""

import argparse
import json
from pathlib import Path


ORDER = ("YOPO_54/epoch30", "YOPO_55/epoch10", "YOPO_56/epoch10")
COLORS = ("#94a3b8", "#0f766e", "#f59e0b")


def esc(value):
    return (
        str(value)
        .replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--input",
        type=Path,
        default=Path("results/cruise15/static_safety_wc_summary.json"),
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("docs/assets/yopo55_safety_summary.svg"),
    )
    args = parser.parse_args()

    payload = json.loads(args.input.read_text(encoding="utf-8"))
    experiments = {
        row["candidate"]: row
        for row in payload["experiments"]
        if row["candidate"] in ORDER
    }
    missing = [name for name in ORDER if name not in experiments]
    if missing:
        raise ValueError(f"missing expected experiment rows: {missing}")

    width, height = 960, 520
    plot_left, plot_top, plot_width, plot_height = 100, 110, 760, 300
    bar_width = 140
    centers = (230, 480, 730)
    threshold_y = plot_top + plot_height * (1.0 - 0.95)

    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
        f'viewBox="0 0 {width} {height}" role="img" '
        f'aria-label="YOPO静态安全权重消融结果">',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
        '<style>text{font-family:Arial,"Noto Sans CJK SC",sans-serif;fill:#0f172a}'
        ".title{font-size:24px;font-weight:700}.sub{font-size:14px;fill:#475569}"
        ".axis{font-size:13px;fill:#475569}.label{font-size:15px;font-weight:700}"
        ".value{font-size:18px;font-weight:700}.note{font-size:13px;fill:#334155}"
        "</style>",
        '<text x="480" y="40" text-anchor="middle" class="title">'
        "YOPO_55 静态安全权重单变量消融</text>",
        '<text x="480" y="68" text-anchor="middle" class="sub">'
        "相同静态稀疏柱体协议；柱高为无碰撞率，标签同时给出稳态均速</text>",
    ]

    for tick in range(0, 101, 20):
        y = plot_top + plot_height * (1.0 - tick / 100.0)
        lines.extend(
            [
                f'<line x1="{plot_left}" y1="{y:.1f}" '
                f'x2="{plot_left + plot_width}" y2="{y:.1f}" '
                'stroke="#e2e8f0" stroke-width="1"/>',
                f'<text x="{plot_left - 14}" y="{y + 5:.1f}" '
                f'text-anchor="end" class="axis">{tick}%</text>',
            ]
        )

    lines.extend(
        [
            f'<line x1="{plot_left}" y1="{threshold_y:.1f}" '
            f'x2="{plot_left + plot_width}" y2="{threshold_y:.1f}" '
            'stroke="#dc2626" stroke-width="2" stroke-dasharray="8 6"/>',
            f'<text x="{plot_left + plot_width}" y="{threshold_y - 8:.1f}" '
            'text-anchor="end" class="axis" fill="#dc2626">发布门槛 95%</text>',
        ]
    )

    for center, color, name in zip(centers, COLORS, ORDER):
        row = experiments[name]
        rate = float(row["collision_free_rate"])
        speed = float(row["mean_steady_speed_mps"])
        bar_height = plot_height * rate
        x = center - bar_width / 2
        y = plot_top + plot_height - bar_height
        selected = name == "YOPO_55/epoch10"
        lines.extend(
            [
                f'<rect x="{x:.1f}" y="{y:.1f}" width="{bar_width}" '
                f'height="{bar_height:.1f}" rx="8" fill="{color}" '
                f'opacity="{1.0 if selected else 0.82}"/>',
                f'<text x="{center}" y="{y - 12:.1f}" text-anchor="middle" '
                f'class="value">{rate * 100:.1f}%</text>',
                f'<text x="{center}" y="{plot_top + plot_height + 30}" '
                f'text-anchor="middle" class="label">{esc(name)}</text>',
                f'<text x="{center}" y="{plot_top + plot_height + 54}" '
                f'text-anchor="middle" class="note">wc={row["wc"]:g} · '
                f'{speed:.3f} m/s</text>',
            ]
        )

    lines.extend(
        [
            '<text x="480" y="490" text-anchor="middle" class="note">'
            "YOPO_55/e10 相对父模型明显改善，但90%仍低于95%门槛，未获真机高速批准。"
            "</text>",
            "</svg>",
        ]
    )

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(args.output)


if __name__ == "__main__":
    main()
