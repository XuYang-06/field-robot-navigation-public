#!/usr/bin/env python3
"""Render recorded, isolated ROS kinematic runs; never starts ROS or robot IO."""
import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter
from matplotlib.patches import Circle, Rectangle
import numpy as np

LABELS = {
    "open": ("空旷直行", "验证目标接收、指令链路、前进与到达停车。"),
    "detour": ("箱体绕障", "沿全局路线行进，由局部规划绕开固定箱体。"),
    "near_front_detour": ("前方 60 cm 小障碍", "验证前方有障碍时能转向绕行，而不是一直停车。"),
    "corridor_100cm": ("1 米直通道", "当前 35 cm 圆形模型下的通道闭环通过测试。"),
    "corridor_60cm": ("60 cm 窄通道 / 限制复现", "当前模型直径为 70 cm，预期阻塞；未校准真实机身，不宣称物理上一定能通过。"),
    "rear_start": ("左后方近障 / 限制复现", "合成左后方约 30 cm 障碍，复现起点/近场阻塞；不是现场点云或转向安全证明。"),
    "close_front_stop": ("前方进入碰撞圈 / 停车验证", "障碍进入本配置的硬碰撞圈，预期不前进；停车通过不是导航成功。"),
    "close_front_recovery": ("前方近障 / 恢复验证", "保留近障，核对当前配置下的起点恢复与最终到达，不伪造无碰撞结论。"),
    "rear_blocked_recovery": ("前后夹障 / 禁止恶化验证", "前后都有近障，后退会加深后方侵入，预期停车；停车通过不是导航成功。"),
}


def outcome_label(scene):
    if scene["result"]["navigation_succeeded"]:
        return "到达并停车"
    if scene["result"].get("collision_stop_passed"):
        return "碰撞停车验证通过 / 非导航成功"
    if scene["result"].get("diagnostic_reproduced"):
        return "阻塞复现 / 未到达"
    return "未到达 / 验证失败"


def load_runs(root):
    summary = json.loads((root / "summary.json").read_text())
    scenes = []
    for result in summary:
        scene = json.loads((root / result["case"] / "visualization.json").read_text())
        frames = scene["frames"]
        if not frames or any(frames[i]["t"] > frames[i + 1]["t"] for i in range(len(frames) - 1)):
            raise ValueError("missing or non-monotonic visual frames: " + result["case"])
        scene["title"], scene["description"] = LABELS.get(result["case"], (result["case"], "二维闭环仿真"))
        scene["profile"] = scene.get("profile", result.get("profile", "standard"))
        radius_cm = 100 * scene["collision_circle_radius_m"]
        profile_label = "比赛 / 接受接触风险" if scene["profile"] == "competition" else "标准"
        if scene["profile"] == "competition" and result["case"] in {"corridor_60cm", "rear_start"}:
            scene["title"] = {"corridor_60cm": "60 cm 窄通道 / 比赛通过验证",
                              "rear_start": "左后方近障 / 比赛前进验证"}[result["case"]]
            scene["description"] = ("保留全部障碍，要求到达并停车；采用比赛配置，不把阻塞复现当作导航成功。"
                "圈外后方点不单独禁止纯前进；转向仍单独检查。")
        if result["case"] in {"close_front_stop", "close_front_recovery"} and scene["result"].get("initial_overlap_recovery_expected"):
            scene["title"] = "前方近障 / 比赛受限恢复"
            scene["description"] = ("同一前方障碍保留：初始圆形模型已重叠，用户接受接触风险。"
                "要求受限纯后退不加深已有侵入、退出碰撞圈后绕行到达并停车；初始重叠仍计入结果。")
        elif result["case"] == "close_front_recovery" and scene["profile"] == "standard":
            scene["title"] = "前方近障 / 标准停车复现"
            scene["description"] = "标准配置不执行比赛恢复，复现初始近障阻塞；不是导航成功。"
        if result["case"] == "corridor_100cm":
            scene["description"] = "当前配置下的直通道闭环通过测试。"
        scene["description"] += (" 配置：%s，圆半径 %.0f cm；不是实测机身/腿部轮廓，"
                                  "仿真不能证明实物无接触。" % (profile_label, radius_cm))
        scenes.append(scene)
    if not scenes:
        raise ValueError("no scenes")
    return scenes


def theme_axis(axis, scene):
    axis.set_facecolor("#101e30")
    axis.tick_params(colors="#a7bad3", labelsize=8)
    for spine in axis.spines.values():
        spine.set_color("#33475f")
    axis.grid(color="#34465b", alpha=.35, linewidth=.6)
    axis.set(xlim=(-.65, 3.4), ylim=(-1.25, 1.25), aspect="equal",
             xlabel="map x [m]", ylabel="map y [m]")
    axis.xaxis.label.set_color("#a7bad3")
    axis.yaxis.label.set_color("#a7bad3")
    axis.set_title(scene["title"], color="#e8f0fa", fontsize=12, pad=10)
    for x0, x1, y0, y1 in scene["obstacles"]:
        axis.add_patch(Rectangle((x0, y0), x1-x0, y1-y0,
                       facecolor="#8091a5", edgecolor="#c5d2e0", linewidth=.7))
    goal = scene["result"]["snapped_goal_xyz"] or scene["goal"]
    axis.add_patch(Circle(goal[:2], .3, fill=False, edgecolor="#69dfac", linestyle=":"))
    axis.scatter([goal[0]], [goal[1]], marker="*", s=85, color="#69dfac", zorder=4)
    axis.scatter([0], [0], marker="s", s=28, edgecolor="#a9bed5", facecolor="none")


def render_figures(root, scenes, video):
    # Linux matplotlib indexes the first face of the shared Noto CJK TTC as
    # JP even when fontconfig also exposes its SC face. Both contain Han glyphs.
    plt.rcParams["font.sans-serif"] = ["Noto Sans CJK JP", "Noto Sans CJK SC", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    cols, rows = min(3, len(scenes)), math.ceil(len(scenes)/3)
    fig, axes = plt.subplots(rows, cols, figsize=(14, 4.05*rows), squeeze=False,
                             facecolor="#0b1422", constrained_layout=True)
    artists = []
    for axis, scene in zip(axes.flat, scenes):
        theme_axis(axis, scene)
        trail, = axis.plot([], [], color="#44d9e1", linewidth=2.2)
        local, = axis.plot([], [], color="#ffd078", linewidth=1.4)
        global_path, = axis.plot([], [], "--", color="#6ad6a1", linewidth=1.2, alpha=.8)
        dot, = axis.plot([], [], "o", color="#44d9e1", markersize=5)
        arrow, = axis.plot([], [], color="#d2fbff", linewidth=2)
        circle = Circle((0, 0), scene["collision_circle_radius_m"], fill=False,
                        edgecolor="#f0b963", linewidth=1, linestyle="--")
        axis.add_patch(circle)
        text = axis.text(.025, .965, "", transform=axis.transAxes, va="top",
                         fontsize=9, color="#c8d8e9",
                         bbox=dict(facecolor="#101e30", edgecolor="none", alpha=.8))
        artists.append((scene, trail, local, global_path, dot, arrow, circle, text))
    for axis in list(axes.flat)[len(scenes):]:
        axis.set_visible(False)
    fig.suptitle("Go2 真实导航软件链 · 二维运动学可视化（不连接实机）", color="#edf5ff", fontsize=17)

    def latest(items, t):
        for item in reversed(items):
            if item["t"] <= t:
                return item
        return None

    def draw(t, overview=False):
        for scene, trail, local, global_path, dot, arrow, circle, text in artists:
            frames = scene["frames"]
            chosen = frames if overview else [f for f in frames if f["t"] <= t]
            if not chosen:
                chosen = frames[:1]
            frame = chosen[-1]
            trail.set_data([f["x"] for f in chosen], [f["y"] for f in chosen])
            dot.set_data([frame["x"]], [frame["y"]])
            x, y, yaw = frame["x"], frame["y"], frame["yaw"]
            arrow.set_data([x, x+.22*math.cos(yaw)], [y, y+.22*math.sin(yaw)])
            circle.center = x, y
            for key, artist in (("local", local), ("global", global_path)):
                selected = latest(scene["paths"][key], frame["t"])
                points = selected["points"] if selected else []
                artist.set_data([p[0] for p in points], [p[1] for p in points])
            done = overview or t >= frames[-1]["t"]
            label = outcome_label(scene) if done else "闭环运行中"
            color = "#70e0b0" if done and scene["result"]["navigation_succeeded"] else "#f0c184"
            text.set_text(label + "\n" + "t=%.1f s  v=%.2f m/s" % (frame["t"], frame["v"]) +
                          "\n%s · 圆半径 %.0f cm" %
                          (scene["profile"], 100 * scene["collision_circle_radius_m"]))
            text.set_color(color)

    draw(0, overview=True)
    fig.savefig(root / "overview.png", dpi=140, facecolor=fig.get_facecolor())
    if video:
        duration = max(scene["frames"][-1]["t"] for scene in scenes)
        fps, playback = 10, 3.
        writer = FFMpegWriter(fps=fps, codec="libx264", bitrate=1800,
            extra_args=["-pix_fmt", "yuv420p", "-movflags", "+faststart"],
            metadata={"title": "Go2 isolated 2D navigation simulation"})
        with writer.saving(fig, str(root / "simulation.mp4"), dpi=100):
            for t in np.arange(0, duration+playback/fps, playback/fps):
                draw(float(t))
                writer.grab_frame(facecolor=fig.get_facecolor())
        print("video:", root / "simulation.mp4", flush=True)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result_root", type=Path)
    parser.add_argument("--video", action="store_true")
    args = parser.parse_args()
    root = args.result_root.resolve(strict=True)
    scenes = load_runs(root)
    template = Path(__file__).resolve().parents[1] / "src/navigation/go2_ground_nav/test/navigation_replay.html"
    # Embedded JSON must not be able to close a script element.
    data = json.dumps(scenes, ensure_ascii=False, separators=(",", ":")).replace("<", "\\u003c")
    (root / "index.html").write_text(template.read_text().replace("__DATA__", data))
    print("interactive replay:", root / "index.html", flush=True)
    render_figures(root, scenes, args.video)
    print("overview:", root / "overview.png", flush=True)
    print("navigation successes:", sum(s["result"]["navigation_succeeded"] for s in scenes),
          "/", len(scenes), "(diagnostic reproduction is NOT navigation success)")
    print("collision-stop tests passed:", sum(bool(s["result"].get("collision_stop_passed")) for s in scenes),
          "(STOP is NOT navigation success; physical contact is not simulated)")


if __name__ == "__main__":
    main()
