"""Generate the Dum-E technical overview Word document.

Run with the project virtual environment:

    .\\.venv\\Scripts\\python.exe -m pip install python-docx matplotlib
    .\\.venv\\Scripts\\python.exe docs\\generate_technical_overview.py

The generator is intentionally self-contained: all figures are rendered in
memory with Matplotlib and embedded into the .docx, so no temporary image
files are left behind.
"""

from __future__ import annotations

import io
import math
from datetime import date

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import FancyBboxPatch

from docx import Document
from docx.enum.table import WD_CELL_VERTICAL_ALIGNMENT, WD_TABLE_ALIGNMENT
from docx.enum.style import WD_STYLE_TYPE
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_BREAK
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Inches, Pt, RGBColor

ROOT = __import__("pathlib").Path(__file__).resolve().parent.parent
OUTPUT = ROOT / "docs" / "Dum-E_Technical_Overview.docx"

ACCENT = "1F3B63"
ACCENT_LIGHT = "E8F0FA"
MPL_ACCENT = "#" + ACCENT
MPL_ACCENT_LIGHT = "#" + ACCENT_LIGHT
ROW_ALT = "F2F5F9"
CODE_BG = "F2F2F2"

plt.rcParams.update(
    {
        "font.family": "DejaVu Sans",
        "font.size": 8.5,
        "axes.titlesize": 10,
        "axes.labelsize": 8.5,
        "figure.dpi": 180,
        "savefig.bbox": "tight",
    }
)


# ---------------------------------------------------------------------------
# Low-level Word helpers
# ---------------------------------------------------------------------------


def set_cell_shading(cell, fill: str) -> None:
    tc_pr = cell._tc.get_or_add_tcPr()
    shd = OxmlElement("w:shd")
    shd.set(qn("w:val"), "clear")
    shd.set(qn("w:color"), "auto")
    shd.set(qn("w:fill"), fill)
    tc_pr.append(shd)


def set_paragraph_shading(paragraph, fill: str) -> None:
    p_pr = paragraph._p.get_or_add_pPr()
    shd = OxmlElement("w:shd")
    shd.set(qn("w:val"), "clear")
    shd.set(qn("w:color"), "auto")
    shd.set(qn("w:fill"), fill)
    p_pr.append(shd)


def set_repeat_header(row) -> None:
    tr_pr = row._tr.get_or_add_trPr()
    header = OxmlElement("w:tblHeader")
    header.set(qn("w:val"), "true")
    tr_pr.append(header)


def add_field(run, instruction: str) -> None:
    begin = OxmlElement("w:fldChar")
    begin.set(qn("w:fldCharType"), "begin")
    instr = OxmlElement("w:instrText")
    instr.set(qn("xml:space"), "preserve")
    instr.text = instruction
    separate = OxmlElement("w:fldChar")
    separate.set(qn("w:fldCharType"), "separate")
    placeholder = OxmlElement("w:t")
    placeholder.text = "1"
    end = OxmlElement("w:fldChar")
    end.set(qn("w:fldCharType"), "end")
    for node in (begin, instr, separate, placeholder, end):
        run._r.append(node)


def configure_styles(doc: Document) -> None:
    normal = doc.styles["Normal"]
    normal.font.name = "Calibri"
    normal.font.size = Pt(10.5)
    normal.paragraph_format.space_after = Pt(6)
    normal.paragraph_format.line_spacing = 1.12

    for name, size, color in (
        ("Title", 28, ACCENT),
        ("Subtitle", 13, "46637F"),
        ("Heading 1", 16, ACCENT),
        ("Heading 2", 12.5, "2E5A88"),
        ("Heading 3", 11, "46637F"),
    ):
        style = doc.styles[name]
        style.font.name = "Calibri"
        style.font.size = Pt(size)
        style.font.color.rgb = RGBColor.from_string(color)
        style.font.bold = name != "Subtitle"
        style.paragraph_format.space_before = Pt(14 if name == "Heading 1" else 10)
        style.paragraph_format.space_after = Pt(5)

    caption = doc.styles["Caption"]
    caption.font.name = "Calibri"
    caption.font.size = Pt(8.5)
    caption.font.italic = True
    caption.font.color.rgb = RGBColor.from_string("5A6B7C")
    caption.paragraph_format.space_before = Pt(2)
    caption.paragraph_format.space_after = Pt(10)
    caption.paragraph_format.alignment = WD_ALIGN_PARAGRAPH.CENTER

    code_style = doc.styles.add_style("CodeBlock", WD_STYLE_TYPE.PARAGRAPH)
    code_style.font.name = "Consolas"
    code_style.font.size = Pt(8.5)
    code_style.paragraph_format.left_indent = Inches(0.18)
    code_style.paragraph_format.space_before = Pt(4)
    code_style.paragraph_format.space_after = Pt(8)
    code_style.paragraph_format.line_spacing = 1.0

    for section in doc.sections:
        section.top_margin = Inches(0.8)
        section.bottom_margin = Inches(0.8)
        section.left_margin = Inches(0.85)
        section.right_margin = Inches(0.85)

        header = section.header.paragraphs[0]
        header.alignment = WD_ALIGN_PARAGRAPH.RIGHT
        run = header.add_run("DUM-E  /  TECHNICAL OVERVIEW")
        run.font.name = "Calibri"
        run.font.size = Pt(8)
        run.font.color.rgb = RGBColor.from_string("7A8A99")
        run.font.bold = True

        footer = section.footer.paragraphs[0]
        footer.alignment = WD_ALIGN_PARAGRAPH.CENTER
        run = footer.add_run("Dum-E Technical Overview  |  Page ")
        run.font.size = Pt(8)
        run.font.color.rgb = RGBColor.from_string("7A8A99")
        add_field(run, "PAGE")

    settings = doc.settings.element
    update = OxmlElement("w:updateFields")
    update.set(qn("w:val"), "true")
    settings.append(update)


def h1(doc: Document, text: str) -> None:
    doc.add_heading(text, level=1)


def h2(doc: Document, text: str) -> None:
    doc.add_heading(text, level=2)


def para(doc: Document, text: str) -> None:
    doc.add_paragraph(text)


def bullets(doc: Document, items: list[str], numbered: bool = False) -> None:
    style = "List Number" if numbered else "List Bullet"
    for item in items:
        doc.add_paragraph(item, style=style)


def code(doc: Document, text: str) -> None:
    paragraph = doc.add_paragraph(style="CodeBlock")
    set_paragraph_shading(paragraph, CODE_BG)
    paragraph.add_run(text)


def table(
    doc: Document,
    headers: list[str],
    rows: list[list[str]],
    caption: str | None = None,
    widths: list[float] | None = None,
) -> None:
    tbl = doc.add_table(rows=1, cols=len(headers))
    tbl.style = "Table Grid"
    tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
    tbl.autofit = False

    if widths:
        for idx, width in enumerate(widths):
            tbl.columns[idx].width = Inches(width)

    header_cells = tbl.rows[0].cells
    for idx, label in enumerate(headers):
        cell = header_cells[idx]
        cell.text = ""
        run = cell.paragraphs[0].add_run(label)
        run.bold = True
        run.font.size = Pt(8.5)
        run.font.color.rgb = RGBColor.from_string("FFFFFF")
        cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
        set_cell_shading(cell, ACCENT)
        if widths:
            cell.width = Inches(widths[idx])
    set_repeat_header(tbl.rows[0])

    for row_idx, values in enumerate(rows):
        cells = tbl.add_row().cells
        for col_idx, value in enumerate(values):
            cell = cells[col_idx]
            cell.text = ""
            run = cell.paragraphs[0].add_run(str(value))
            run.font.size = Pt(8.5)
            cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
            if row_idx % 2 == 1:
                set_cell_shading(cell, ROW_ALT)
            if widths:
                cell.width = Inches(widths[col_idx])

    if caption:
        doc.add_paragraph(caption, style="Caption")


def figure(doc: Document, fig, caption: str, width: float = 6.5) -> None:
    stream = io.BytesIO()
    fig.savefig(stream, format="png", dpi=180)
    plt.close(fig)
    stream.seek(0)
    paragraph = doc.add_paragraph()
    paragraph.alignment = WD_ALIGN_PARAGRAPH.CENTER
    paragraph.add_run().add_picture(stream, width=Inches(width))
    doc.add_paragraph(caption, style="Caption")


def add_toc(doc: Document) -> None:
    doc.add_heading("Contents", level=1)
    paragraph = doc.add_paragraph()
    run = paragraph.add_run()
    begin = OxmlElement("w:fldChar")
    begin.set(qn("w:fldCharType"), "begin")
    instr = OxmlElement("w:instrText")
    instr.set(qn("xml:space"), "preserve")
    instr.text = 'TOC \\o "1-2" \\h \\z \\u'
    separate = OxmlElement("w:fldChar")
    separate.set(qn("w:fldCharType"), "separate")
    placeholder = OxmlElement("w:t")
    placeholder.text = "Right-click and choose Update Field to build the contents."
    end = OxmlElement("w:fldChar")
    end.set(qn("w:fldCharType"), "end")
    for node in (begin, instr, separate, placeholder, end):
        run._r.append(node)


# ---------------------------------------------------------------------------
# Figures
# ---------------------------------------------------------------------------


def fig_architecture():
    fig, ax = plt.subplots(figsize=(10, 5.1))
    ax.set_xlim(0, 10)
    ax.set_ylim(0, 10)
    ax.axis("off")

    inputs = [
        ("Natural language", "mind/mind.py parser + local IK + mind/agent.py tool agent"),
        ("Keyboard", "keyboard_control/keyboard_control.py"),
        ("Palm pose", "Dum-E Hand following page; standalone CLI also available"),
        ("Joint / XYZ GUI", "gui/pose.py + movements/robot_arm.py"),
        ("Pick & place GUI", "pick_place_demo/pick_place_gui.py"),
    ]
    for idx, (title, subtitle) in enumerate(inputs):
        y = 8.7 - idx * 1.55
        patch = FancyBboxPatch(
            (0.35, y - 0.5), 3.15, 1.0,
            boxstyle="round,pad=0.04,rounding_size=0.12",
            facecolor=MPL_ACCENT_LIGHT, edgecolor=MPL_ACCENT, linewidth=1.1,
        )
        ax.add_patch(patch)
        ax.text(1.93, y + 0.12, title, ha="center", va="center", fontsize=9, weight="bold")
        ax.text(1.93, y - 0.22, subtitle, ha="center", va="center", fontsize=6.6, color="#40546B")
        ax.annotate(
            "", xy=(4.45, 5.0), xytext=(3.5, y),
            arrowprops=dict(arrowstyle="->", color="#6C86A3", lw=1.0),
        )

    pose = FancyBboxPatch(
        (4.45, 3.9), 1.85, 2.2,
        boxstyle="round,pad=0.06,rounding_size=0.14",
        facecolor="#FFF4D6", edgecolor="#A97A00", linewidth=1.4,
    )
    ax.add_patch(pose)
    ax.text(5.37, 5.55, "Six-value pose contract", ha="center", fontsize=9, weight="bold", color="#6B4E00")
    ax.text(5.37, 5.05, "GUI memory / state / bridge", ha="center", fontsize=7.0, family="monospace")
    ax.text(
        5.37, 4.55,
        "base, joint1..3,\ngripper_roll, gripper",
        ha="center", va="center", fontsize=7.2, color="#6B4E00",
    )

    consumers = [
        ("Tk / Matplotlib", "RobotView renderer"),
        ("Motor bridge", "motor_controller.py -> ESP32/CAN"),
        ("Simscape bridge", "simulation_bridge.json -> MATLAB"),
    ]
    for idx, (title, subtitle) in enumerate(consumers):
        y = 8.0 - idx * 2.7
        patch = FancyBboxPatch(
            (7.05, y - 0.55), 2.6, 1.1,
            boxstyle="round,pad=0.04,rounding_size=0.12",
            facecolor="#E7F4EE", edgecolor="#2E7D5B", linewidth=1.1,
        )
        ax.add_patch(patch)
        ax.text(8.35, y + 0.13, title, ha="center", fontsize=9, weight="bold")
        ax.text(8.35, y - 0.2, subtitle, ha="center", fontsize=6.6, color="#315643")
        ax.annotate(
            "", xy=(7.05, y), xytext=(6.3, 5.0),
            arrowprops=dict(arrowstyle="->", color="#6C86A3", lw=1.0),
        )

    ax.text(5.0, 1.5, "One six-value pose; three consumers. Modules share contracts instead of duplicating math.", ha="center", fontsize=8.2, color="#40546B")
    fig.tight_layout()
    return fig


def fig_kinematics():
    fig, ax = plt.subplots(figsize=(9.5, 5.2))
    ax.set_aspect("equal")
    ax.grid(True, linestyle=":", alpha=0.35)
    ax.axhline(0, color="#8C99A5", lw=0.8)

    j1, j2, j3 = 120.0, -105.0, -75.0
    l0, l1, l2, l3, grip = 1.5, 4.0, 3.0, 3.12, 0.88
    p0 = np.array([0.0, 0.0])
    p1 = np.array([0.0, l0])
    a1 = math.radians(j1)
    p2 = p1 + l1 * np.array([math.cos(a1), math.sin(a1)])
    a2 = a1 + math.radians(j2)
    p3 = p2 + l2 * np.array([math.cos(a2), math.sin(a2)])
    a3 = a2 + math.radians(j3)
    p4 = p3 + (l3 + grip) * np.array([math.cos(a3), math.sin(a3)])

    points = [p0, p1, p2, p3, p4]
    labels = ["base", "joint1", "joint2", "joint3", "grasp point"]
    for idx in range(len(points) - 1):
        ax.plot(
            [points[idx][0], points[idx + 1][0]],
            [points[idx][1], points[idx + 1][1]],
            color=MPL_ACCENT, lw=3.2 if idx in (1, 2) else 2.2,
            solid_capstyle="round",
        )
    for idx, point in enumerate(points):
        ax.scatter(point[0], point[1], s=42, color="#C05621", zorder=5)
        ax.annotate(
            labels[idx], point, textcoords="offset points",
            xytext=(6, 7 if idx != 4 else -14), fontsize=7.6,
        )

    link_labels = [
        ("L0 = 150 mm", (p0 + p1) / 2, (-62, 0)),
        ("L1 = 400 mm", (p1 + p2) / 2, (0, 10)),
        ("L2 = 300 mm", (p2 + p3) / 2, (2, 10)),
        ("L3 + grip depth", (p3 + p4) / 2, (6, -14)),
    ]
    for label, midpoint, offset in link_labels:
        ax.annotate(label, midpoint, textcoords="offset points", xytext=offset, fontsize=7.6, color="#2E5A88")

    ax.annotate(
        "Effective forearm: L2 + (L3 + grip depth) rotated by joint3",
        xy=p3, xytext=(-3.2, 6.2), fontsize=7.8,
        arrowprops=dict(arrowstyle="->", color="#2E7D5B"),
        color="#2E7D5B",
    )
    ax.set_title("Planar kinematic chain (schematic, not to scale)")
    ax.set_xlabel("radial distance (schematic units)")
    ax.set_ylabel("height (schematic units)")
    ax.set_xlim(-5.5, 7.0)
    ax.set_ylim(-1.0, 7.2)
    fig.tight_layout()
    return fig


def fig_reach():
    fig = plt.figure(figsize=(6.4, 5.0))
    ax = plt.subplot(111, projection="polar")
    theta = np.linspace(0, 2 * np.pi, 400)
    inner, outer = 208.58, 1008.58
    ax.fill_between(theta, inner, outer, color="#2E7D5B", alpha=0.14)
    ax.plot(theta, np.full_like(theta, inner), color="#2E7D5B", lw=1.6)
    ax.plot(theta, np.full_like(theta, outer), color="#2E7D5B", lw=1.6)
    ax.plot(theta, np.full_like(theta, 1100.34), color="#C05621", lw=1.4, linestyle="--")
    ax.set_rmax(1150)
    ax.set_rticks([200, 500, 800, 1100])
    ax.set_yticklabels(["200", "500", "800", "1100 mm"])
    ax.set_xticks(np.radians([0, 90, 180, 270]))
    ax.set_xticklabels(["0°", "90°", "180°", "270°"])
    ax.grid(True, linestyle=":", alpha=0.5)
    ax.set_title("Reachable grasp points (joint3 = -60°)", pad=14)
    ax.text(
        np.radians(45), 640,
        "green annulus:\n208.58 - 1008.58 mm\n\ndashed: 1100.34 mm\nmax at joint3 = 0°",
        ha="center", va="center", fontsize=7.4,
        bbox=dict(boxstyle="round,pad=0.35", fc="white", ec="#AAB6C2", alpha=0.9),
    )
    fig.tight_layout()
    return fig


def fig_pick_place():
    fig, ax = plt.subplots(figsize=(10, 4.6))
    ax.set_xlim(0, 11)
    ax.set_ylim(0, 9)
    ax.axis("off")
    labels = [
        "1  Home", "2  Hover-pick", "3  Descend", "4  Close", "5  Lift",
        "6  Hover-drop", "7  Descend", "8  Open", "9  Lift", "10  Home",
    ]
    xs = [0.9, 3.1, 5.3, 7.5, 9.7]
    positions = [(x, 6.6) for x in xs] + [(x, 2.3) for x in reversed(xs)]
    for idx, ((x, y), label) in enumerate(zip(positions, labels)):
        patch = FancyBboxPatch(
            (x - 0.92, y - 0.55), 1.84, 1.1,
            boxstyle="round,pad=0.04,rounding_size=0.1",
            facecolor=MPL_ACCENT_LIGHT if idx not in (3, 7) else "#FFF4D6",
            edgecolor=MPL_ACCENT, linewidth=1.1,
        )
        ax.add_patch(patch)
        ax.text(x, y, label, ha="center", va="center", fontsize=7.8, weight="bold")
    for idx in range(4):
        ax.annotate("", xy=(xs[idx + 1] - 0.92, 6.6), xytext=(xs[idx] + 0.92, 6.6),
                    arrowprops=dict(arrowstyle="->", color="#5B7FA6", lw=1.4))
        ax.annotate("", xy=(xs[idx] + 0.92, 2.3), xytext=(xs[idx + 1] - 0.92, 2.3),
                    arrowprops=dict(arrowstyle="->", color="#5B7FA6", lw=1.4))
    ax.annotate("", xy=(9.7, 2.85), xytext=(9.7, 6.05),
                arrowprops=dict(arrowstyle="->", color="#5B7FA6", lw=1.4))
    ax.text(5.5, 8.5, "Ten-waypoint pick-and-place sequence", ha="center", fontsize=10, weight="bold", color=MPL_ACCENT)
    ax.text(5.5, 4.45, "hover height = max(z_pick, z_drop) + 150 mm = 190 mm for the demo", ha="center", fontsize=7.8, color="#315643")
    ax.text(5.5, 0.7, "Closure stops at first ball contact; GUI sequence targets 5 s with repainting capped near 60 Hz.", ha="center", fontsize=7.6, color="#40546B")
    fig.tight_layout()
    return fig


def fig_motor_bus():
    fig, ax = plt.subplots(figsize=(10, 3.4))
    ax.set_xlim(0, 12)
    ax.set_ylim(0, 5)
    ax.axis("off")

    def box(x, y, w, h, title, subtitle, color=MPL_ACCENT_LIGHT, edge=MPL_ACCENT):
        patch = FancyBboxPatch(
            (x, y - h / 2), w, h,
            boxstyle="round,pad=0.04,rounding_size=0.1",
            facecolor=color, edgecolor=edge, linewidth=1.1,
        )
        ax.add_patch(patch)
        ax.text(x + w / 2, y + 0.18, title, ha="center", va="center", fontsize=8.5, weight="bold")
        ax.text(x + w / 2, y - 0.22, subtitle, ha="center", va="center", fontsize=6.5, color="#40546B")

    def arrow(x1, x2, y=2.5):
        ax.annotate("", xy=(x2, y), xytext=(x1, y),
                    arrowprops=dict(arrowstyle="->", color="#6C86A3", lw=1.3))

    box(0.25, 2.5, 2.0, 1.1, "Pose file", "robot_state.json")
    box(2.75, 2.5, 2.2, 1.1, "Python bridge", "motor_controller.py")
    box(5.45, 2.5, 1.85, 1.1, "USB serial", "115200 baud CSV")
    box(7.8, 3.35, 1.9, 1.1, "ESP32", "TWAI + PWM")
    box(10.15, 3.9, 1.6, 0.9, "5 x AK V3", "native CAN", "#E7F4EE", "#2E7D5B")
    box(10.15, 2.1, 1.6, 0.9, "MG996R", "50 Hz PWM", "#FFF4D6", "#A97A00")

    arrow(2.25, 2.75)
    arrow(4.95, 5.45)
    arrow(7.3, 7.8)
    ax.annotate("", xy=(10.15, 3.9), xytext=(9.7, 3.55),
                arrowprops=dict(arrowstyle="->", color="#6C86A3", lw=1.3))
    ax.annotate("", xy=(10.15, 2.1), xytext=(9.7, 3.15),
                arrowprops=dict(arrowstyle="->", color="#6C86A3", lw=1.3))
    ax.text(6.0, 0.75, "Five arm joints keep their signed degrees; closure 0..1 becomes MG996R degrees 0..180.",
            ha="center", fontsize=8.2, color="#40546B")
    fig.tight_layout()
    return fig


# ---------------------------------------------------------------------------
# Report content
# ---------------------------------------------------------------------------


def build_report() -> None:
    doc = Document()
    configure_styles(doc)

    # Title page
    title = doc.add_paragraph(style="Title")
    title.alignment = WD_ALIGN_PARAGRAPH.CENTER
    title.add_run("Dum-E")
    subtitle = doc.add_paragraph(style="Subtitle")
    subtitle.alignment = WD_ALIGN_PARAGRAPH.CENTER
    subtitle.add_run("Technical Overview of a Layered Desktop Robot-Arm System")
    doc.add_paragraph()
    table(
        doc,
        ["Field", "Value"],
        [
            ["Document", "Technical overview (developers / engineers)"],
            ["Repository", r"D:\Dum-E, branch main"],
            ["Revision covered", "Current source tree: hybrid deterministic parser + Ollama qwen3:8b tool agent; Qwen3-0.6B classifier archived under mind/old_plan/"],
            ["Date", date.today().strftime("%d %B %Y")],
            ["Primary sources", "README.md, Algorithms.md, KINEMATICS_FK_IK.txt, source code, test suites"],
        ],
        widths=[1.5, 4.9],
    )
    para(doc, "All figures in this document were generated from the architecture and constants described in the repository. Reported verification figures are attributed to the repository documentation; locally executed checks are identified explicitly in Section 10.")
    doc.add_paragraph().add_run().add_break(WD_BREAK.PAGE)

    add_toc(doc)
    doc.add_paragraph().add_run().add_break(WD_BREAK.PAGE)

    # 1
    h1(doc, "1. Executive Summary")
    para(
        doc,
        "Dum-E is a desktop robot-arm project that combines natural-language command handling, a deterministic parser with an Ollama tool-calling agent fallback, closed-form kinematics, Tkinter/Matplotlib visualization, keyboard and webcam control, an ESP32 motor bridge, and MATLAB/Simscape simulation. Every mode uses the same six-value pose contract. The Hand following page updates Dum-E's in-memory pose and shared renderer and publishes simulation-only poses to the MATLAB bridge; it does not write hardware state files. The standalone hand-following CLI remains able to write those state files.",
    )
    para(
        doc,
        "The repository is mature in its core layers: deterministic language parsing, resolver validation, FK/IK, reach analysis, pick-and-place planning, and shared GUI mechanics are implemented and covered by tests. Commands the parser abstains on are handled by a qwen3:8b tool loop whose handlers validate every number before deterministic kinematics run. The ESP32 firmware uses native CubeMars servo-mode CAN for five AK V3 actuators and PWM for an MG996R gripper. The most notable constraints remain deployment-related: Ollama and qwen3:8b must be available for ambiguous commands (the parser and local coordinate IK work offline), and the default CAN IDs, GPIOs, direction signs, zero offsets and PWM endpoints still require bench calibration.",
    )
    table(
        doc,
        ["Capability", "Status", "Implementation"],
        [
            ["Natural-language parsing", "Working; known commands resolve locally with no Ollama call", "mind/mind.py"],
            ["Joint resolution and validation", "Working", "mind/mind.py, mind/tools.py, core/robot_contract.py"],
            ["FK / IK / reach", "Working in module API and facade", "movements/robot_arm.py"],
            ["Tkinter GUIs", "Working", "Dum-E.py, gui/, pick_place_demo/"],
            ["Ollama tool agent", "Working with qwen3:8b; needs a local Ollama server", "mind/agent.py, mind/tools.py"],
            ["Motor hardware bridge", "ESP32 + native CubeMars CAN; requires bench calibration", "motor_controller.py, actual_application/motor_control/"],
            ["Hand / vision control", "Embedded GUI page with direct-joint mapping, stem-down joint3, simulation-only bridge output", "Dum-E.py, hand_following/"],
            ["Keyboard control", "Working on Windows", "keyboard_control/"],
            ["Simscape integration", "Four MATLAB runners, URDF/mesh data", "sim_dume.m, MatlabSim/"],
        ],
        caption="Table 1. Capability status as documented in the repository.",
        widths=[1.55, 2.45, 2.4],
    )

    # 2
    h1(doc, "2. Project Scope and Design Principles")
    h2(doc, "2.1 Implemented versus aspirational")
    para(
        doc,
        "The repository name and several documents preserve the intended end state of a fin-ray compliant gripper. The implemented gripper is not compliant: it is a rigid three-finger kinematic talon whose fingers are circular arcs of fixed curvature. Closure swings each whole finger without changing grip depth. The 3D_model folder contains the CAD lineage (OG, v2, v3 STEP assemblies and STL meshes), while the Python and Simscape layers consume the CAD-matched v2/v3 geometry.",
    )
    table(
        doc,
        ["Area", "Implemented", "Not implemented / placeholder"],
        [
            ["Gripper", "Rigid three-finger curled talon; two-finger variant", "Compliant fin-ray tendons/underactuation"],
            ["Language", "Deterministic parser with local coordinate IK + Ollama qwen3:8b tool agent, 13 presets", "Ambiguous requests need Ollama; classifier archived"],
            ["Control inputs", "Text, keyboard, hand following, joint/XYZ GUI, pick-place GUI", "hearing/ and agent/ root directories are empty"],
            ["Simulation", "Simscape v2, v3, and pick-place followers", "Validated CAD inertia model (estimates are preliminary)"],
            ["Deployment", "Python entry points; run from source", "Frozen bundle unsupported; model lives in Ollama"],
        ],
        widths=[1.2, 2.7, 2.5],
    )
    h2(doc, "2.2 Design principles visible in the code")
    bullets(
        doc,
        [
            "Single source of truth: core/robot_contract.py owns joint limits; movements/robot_arm.py owns geometry; mind/mind.py owns language; movements/pick_place.py owns pure sequencing.",
            "Deterministic first: common commands and bare coordinate IK are handled locally, and the Ollama tool agent is consulted only when the parser abstains.",
            "Compositional host: Dum-E.py imports and wires shared modules instead of duplicating kinematics or GUI logic.",
            "Source wins on conflicts: README.md explicitly states that when a sub-document disagrees with code, the code is authoritative.",
            "Separation of pure logic from I/O: pick-place waypoint generation is independent of the Tk controller and of the simulation bridge.",
        ],
    )

    # 3
    h1(doc, "3. System Architecture")
    figure(doc, fig_architecture(), "Figure 1. Input modes, shared pose contract, and consumers.")
    para(
        doc,
        "All input modes produce the same six-key pose shape. Most state-writing modes mirror that pose to robot_state.json; the main GUI also publishes selected poses to simulation_bridge.json. The Hand following page is simulation-only: it updates the shared in-memory GUI pose and publishes changed poses directly to the bridge without writing robot_state.json or mind/robot_state.json. The motor controller watches the root state file; root sim_dume.m watches the bridge for poses and pick-place events.",
    )
    table(
        doc,
        ["Module / path", "Responsibility", "Consumers"],
        [
            ["core/robot_contract.py", "Joint limits, gripper normalization, atomic replace with Windows retry", "mind, movements, GUI, tests"],
            ["core/state_utils.py / state_io.py", "Six-key pose mapping and atomic JSON writes", "All input modes"],
            ["core/simulation_bridge.py", "v1 bridge events and envelope publication", "Dum-E.py, pick-place GUI, MATLAB"],
            ["mind/mind.py", "Parser, resolver, state/command files, CLI and GUI adapter", "Dum-E.py, CLI, tests"],
            ["mind/agent.py / tools.py / ollama_client.py", "Ollama tool loop, validated handlers, server bootstrap", "mind/mind.py fallback, standalone chatbot CLI"],
            ["movements/robot_arm.py", "FK, IK, reach, gripper geometry, interpolation, RobotView", "All GUIs, hand_following, demos"],
            ["movements/pick_place.py", "Pure waypoint and frame generation", "pick_place_demo, tests"],
            ["pick_place_demo/pick_place_gui.py", "Tk controller and simulation event publishing", "Dum-E.py, standalone demo"],
            ["gui/animation.py, view.py, view_limits.py, pose.py, widgets.py", "Zoom, view bounds, absolute-tick pacing, XYZ solving, widgets", "All Tk views"],
            ["keyboard_control/", "Held-key jogging and Tk keyboard simulator", "Dum-E.py, standalone controller"],
            ["hand_following/", "MediaPipe landmarks, direct-joint map, wrist calibration, smoothing and background camera worker", "Dum-E Hand following page and standalone webcam CLI"],
            ["motor_controller.py", "JSON polling, validation, degree CSV, echo verification", "ESP32 motor firmware"],
            ["sim_dume.m and MatlabSim/", "Simscape followers and CAD data", "MATLAB / Simscape runtime"],
        ],
        caption="Table 2. Module ownership boundaries.",
        widths=[2.05, 2.8, 1.55],
    )
    h2(doc, "3.1 Main host composition")
    para(
        doc,
        "Dum-E.py is the main Tk host. Its Hand following page runs camera capture and MediaPipe detection on a worker thread, then performs calibration, in-memory pose updates, shared 3D rendering and bridge publishing on Tk's event loop. Hand-page poses do not reach robot_state.json or the motor controller. Dum-E-2finger.py is a thin launcher that sets RobotConfig(gripper_fingers=2), and dume_compat.py provides legacy adapters over the canonical RobotArm implementation.",
    )

    # 4
    h1(doc, "4. Shared Contracts and State Model")
    h2(doc, "4.1 Joint contract")
    table(
        doc,
        ["Key", "Range", "Meaning"],
        [
            ["base", "-180..180°", "Signed yaw"],
            ["joint1", "0..180°", "Shoulder pitch; 0/180 horizontal, 90 straight up"],
            ["joint2", "-150..150°", "Elbow pitch"],
            ["joint3", "-120..120°", "Wrist pitch"],
            ["gripper_roll / joint4", "-180..180°", "Tool roll"],
            ["gripper", "0..1", "Normalized closure; 0 open, 1 closed"],
        ],
        caption="Table 3. Canonical joint limits from core/robot_contract.py.",
        widths=[1.4, 1.3, 3.7],
    )
    para(doc, "The default home pose is:")
    code(doc, '{\n  "base": 90,\n  "joint1": 120,\n  "joint2": -105,\n  "joint3": -75,\n  "gripper_roll": 0,\n  "gripper": 0.5\n}')
    para(
        doc,
        "normalize_gripper_value() rejects booleans, non-numeric and non-finite values; values greater than 1 are interpreted as legacy opening percentages. replace_with_retry() handles Windows file-lock races by retrying os.replace and then falling back to an in-place byte write. state_io.py rounds persisted values to six decimals.",
    )
    h2(doc, "4.2 Files and bridge protocol")
    table(
        doc,
        ["File", "Role"],
        [
            ["mind/robot_state.json", "Canonical remembered brain/GUI pose"],
            ["mind/robot_command.json", "Full post-command record; always contains all eight keys (action, direction, six joints)"],
            ["robot_state.json (root)", "Motor mirror watched by motor_controller.py"],
            ["robot_command.json (root)", "Legacy orphan with {\"action\": \"status\"}; not read by the current brain"],
            ["simulation_bridge.json", "Unified GUI-to-MATLAB bridge, protocol version 1"],
            ["MatlabSim/pick_place_Matlab/pick_place_bridge.json", "Local simulation-only snapshot; does not mirror hardware"],
        ],
        widths=[2.55, 3.85],
    )
    para(
        doc,
        "Bridge event types are pose, session_ready, sequence_started, waypoint, sequence_completed, and sequence_stopped. Envelopes carry schema, sequence number, timestamps, pose, command, and metadata. Pose envelopes use the same six canonical joint keys.",
    )

    # 5
    h1(doc, "5. Input Subsystems")
    h2(doc, "5.1 Language: parser, resolver, and tool agent")
    code(doc, "input text\n  -> build_local_command()      deterministic parser (fast path)\n       presets / explicit values / control words\n       2 or 3 bare numbers     -> local FK + IK (down, then auto)\n  -> mind/agent.py              only when the parser abstains ('Thinking...')\n  -> mind/tools.py              allow-listed, validated tool handlers\n  -> resolve_command()          validate, clamp, apply to remembered state\n  -> mind/robot_command.json    full post-command pose")
    para(
        doc,
        "The parser deliberately checks rules in a non-intuitive order. Stop phrases (with negation handling) come first, then safe 2/3-number coordinate targets, bare hard turns, bare middle words, direction plus verb, middle-conflict abstention, overrides with no direction, and finally control words home/status/help. Only then does it abstain to the Ollama agent. A plain turn is 45° off middle; hard-turn guard words promote it to 90°. A middle reset changes only base to 90 and leaves other joints untouched.",
    )
    para(
        doc,
        "Coordinate extraction treats three bare numbers as x,y,z in millimetres and two as x,y with z taken from the current grip point via FK. Explicit x/y/z labels are also accepted. Joint, gripper and roll wording stays on the original parser path. The local solver tries wrist='down' first and retries with 'auto' when the down solution is unreachable or limit-invalid; an unsolvable target abstains to the agent.",
    )
    para(
        doc,
        "On abstention, CLI and GUI show 'Thinking...', then mind/ollama_client.py starts Ollama if needed, verifies that qwen3:8b is installed, and chats with think=False, temperature 0, keep_alive=10m and a six-step cap. The current remembered pose is injected into the system context. The model names tools; it never writes state files or computes angles that bypass validation. A successful command is applied without printing the model's normal explanatory text; errors and the no-motion help fallback are still reported.",
    )
    bullets(
        doc,
        [
            "Thirteen direction presets include the common spatial directions plus parser-internal hard-left and hard-right. The agent does not choose from this closed set; it calls tools that either emit a validated preset or solve IK, while the parser solves ordinary bare coordinates locally.",
            "Compound directions up-middle and down-middle are supported by the parser and appear in HELP_TEXT in mind/mind.py.",
            "Tool schemas constrain wrist to auto/down/numeric degrees and move_by direction to the six world axes; the model cannot invent values such as wrist='palm'.",
            "Read-only tools are unrestricted; set_joint, set_gripper, move_to, move_by, home and stop are motions and at most one successful motion is emitted per request.",
            "Every numeric argument is checked against core.robot_contract.JOINT_LIMITS; spatial targets go through is_reachable() and solve_ik_limited(). Rejected values are returned as structured JSON so the model can retry.",
            "No usable motion command emits help and leaves the arm unchanged; Ollama errors are reported instead of crashing the CLI or GUI.",
        ],
    )
    table(
        doc,
        ["Tool group", "Tools and behavior"],
        [
            ["Read-only", "get_state, describe_pose, check_reach, status, help"],
            ["Single joint", "set_joint (aliases accepted), set_gripper (0..1 or legacy 0..100 percent)"],
            ["Spatial", "move_to solves IK; 3 numbers map to x/y/z, 2 numbers to x/y plus current grip Z, and the model is told to prefer wrist='down' then 'auto'. move_by offsets the grip point along up/down/front/back/left/right"],
            ["Control", "home and stop emit validated commands; pick_and_place plans ten waypoints but does not run them"],
        ],
        caption="Table 4. Agent tool surface; every handler is in mind/tools.py.",
        widths=[1.6, 4.8],
    )
    h2(doc, "5.2 Keyboard control")
    para(
        doc,
        "keyboard_control/keyboard_control.py is a continuous jog controller on Windows using GetAsyncKeyState through ctypes. It writes the six state values directly, with virtual-key and jog maps defined near the top of the module. The main GUI embeds the controller as a library rather than opening a second window, and focus handling clears held keys to avoid stuck jogs.",
    )
    h2(doc, "5.3 Vision: direct-joint palm-pose following")
    para(
        doc,
        "The Hand following page in Dum-E.py is a continuous controller, not a gesture launcher. OpenCV and MediaPipe are imported lazily so mapping and controller tests can run without a camera. A background worker captures frames and detects 21 hand landmarks; the Tk event loop displays the embedded preview and applies poses to the shared 3D arm. Features include palm centre, 2D/3D apparent hand size, 3D palm normal, forearm axis, pinch ratio, confidence and hand label. Screen position maps directly to absolute base/joint1 angles, wrist bend and roll offset joint2/gripper_roll from neutral, pinch drives gripper closure, and joint3 is recomputed to keep the L3 stem down (joint1 + joint2 + joint3 == -90 deg). No Cartesian target or IK solve is used.",
    )
    table(
        doc,
        ["Hand feature", "Robot output"],
        [
            ["Palm x in display space (mirrored by default)", "absolute base from --base-min (180 deg, left) to --base-max (-180 deg, right)"],
            ["Palm y in display space", "absolute joint1 from --joint1-min (180 deg, top) to --joint1-max (0 deg, bottom)"],
            ["Palm normal angle about X axis", "joint2 offset from neutral baseline; default --joint2-gain is -1.0, reversing the previous bend response"],
            ["Palm roll about forearm axis", "gripper_roll offset from neutral baseline, scaled by --roll-gain"],
            ["Derived from joint1 and joint2", "joint3 = clamp(-90 - joint1 - joint2), stem down"],
            ["Pinch ratio", "normalized gripper closure; pinch <= 0.08 fully closes"],
        ],
        widths=[2.6, 3.8],
    )
    para(
        doc,
        "Three-second calibration captures neutral wrist/pinch features plus the current arm pose for joint2, gripper_roll and gripper baselines; base and joint1 remain absolute. The default joint2 gain is -1.0, so positive signed palm-normal rotation decreases joint2; roll gain remains +1.0. Hand swaps and returns after the 0.3 s loss grace rebaseline to the current pose. Every output is clamped to JOINT_LIMITS. The GUI applies deadband, EMA and time-based rate limits, redraws at up to 60 Hz and submits bridge poses through a background latest-pose writer without state-file writes. The standalone CLI can atomically write robot_state.json and mind/robot_state.json. Runtime requirements are opencv-python>=4.9 and mediapipe>=1.2.0.",
    )

    # 6
    h1(doc, "6. Kinematics and Geometry")
    h2(doc, "6.1 Link model and forward kinematics")
    table(
        doc,
        ["Symbol", "Value", "Meaning"],
        [
            ["L0", "150 mm", "Fixed vertical base column"],
            ["L1", "400 mm", "Upper arm driven by joint1"],
            ["L2", "300 mm", "Forearm driven by joint2"],
            ["L3", "312.315 mm", "Wrist/tool link driven by joint3"],
            ["FINGER_LENGTH", "91.975 mm", "Rigid finger arc length"],
            ["FINGER_OPENING_DEG", "30°", "Whole-finger swing"],
            ["FINGER_CURL_DEG", "29.288°", "Fixed inward curl"],
            ["GRIP_DEPTH", "≈88.02 mm", "Constant on-axis grasp depth"],
            ["POSITION_TOLERANCE_MM", "0.1 mm", "FK/IK agreement tolerance"],
        ],
        caption="Table 5. CAD-matched constants in movements/robot_arm.py.",
        widths=[1.7, 1.3, 3.4],
    )
    figure(doc, fig_kinematics(), "Figure 2. Planar kinematic chain and the effective-forearm reduction.")
    para(
        doc,
        "FK accumulates in a radial-height plane and applies base yaw only at the end. The returned point is the grasp point, not the wrist mount. Key functions are _fk_parts, _fk_rad, forward_kinematics, and gripper_pose.",
    )
    h2(doc, "6.2 Effective forearm and inverse kinematics")
    code(doc, "z = L2 + (L3 + grip_depth) * exp(i * joint3)\nm = |z|\ndelta = arg(z)")
    para(
        doc,
        "This collapses the three-link forearm/wrist/gripper chain into a two-link problem with links (L1, m). IK then proceeds as follows:",
    )
    bullets(
        doc,
        [
            "theta_base = atan2(y, x).",
            "Reduce the target to the radial/height plane relative to the joint1 pivot.",
            "Apply the law of cosines to obtain joint2 + delta.",
            "Compute the joint1 branch via psi +/- gamma.",
            "Recover physical joint2 by subtracting delta.",
        ],
        numbered=True,
    )
    para(
        doc,
        "Joint limits are applied separately by check_joint_limits() and solve_ik_limited(). Wrist modes are numeric joint3, 'auto' (5° sweep preferring configurations near -60°, trying the requested elbow branch first), and 'down' (pins the tool vertically by enforcing joint1 + joint2 + joint3 = -90° with a closed-form two-link solve).",
    )
    h2(doc, "6.3 Reach and gripper geometry")
    figure(doc, fig_reach(), "Figure 3. Reach envelope at the default wrist angle.", width=5.4)
    para(
        doc,
        "Reach depends on joint3 but not on gripper closure. Maximum reach is 1100.34 mm at joint3 = 0°; at the default joint3 = -60° the reachable band is 208.58 to 1008.58 mm. Helpers include tool_reach(), forearm_for_joint3(), and _reach_bounds_with_joint3().",
    )
    code(doc, "R_arc  = FINGER_LENGTH / radians(FINGER_CURL_DEG)   ~= 179.93 mm\nR_base = R_arc * (1 - cos(FINGER_CURL_DEG))          ~= 23.00 mm\nl_g    = R_arc * sin(FINGER_CURL_DEG)                ~= 88.02 mm")
    para(
        doc,
        "Because closure changes only finger spread, l_g stays constant and gripper opening no longer leaks into FK, IK, or the reach envelope. CAD clearance and contact helpers are implemented alongside the arc geometry. The RobotView renderer draws hardware and drop zones fully opaque and forces the translucent guide grid behind solids; this is the subject of the most recent commit.",
    )

    # 7
    h1(doc, "7. Pick-and-Place Planning")
    figure(doc, fig_pick_place(), "Figure 4. The ten-waypoint sequence used by the shared controller.")
    table(
        doc,
        ["#", "Waypoint", "Purpose"],
        [
            ["1", "Home", "Start from the documented home pose"],
            ["2", "Hover-pick", "Approach above the source ball"],
            ["3", "Descend", "Move to grasp height"],
            ["4", "Close", "Close until first ball contact"],
            ["5", "Lift", "Clear the pick zone"],
            ["6", "Hover-drop", "Approach above the destination"],
            ["7", "Descend", "Move to release height"],
            ["8", "Open", "Release the ball"],
            ["9", "Lift", "Clear the drop zone"],
            ["10", "Home", "Return to the home pose"],
        ],
        caption="Table 6. Waypoint sequence from movements/pick_place.py.",
        widths=[0.45, 1.55, 4.4],
    )
    table(
        doc,
        ["Parameter", "Value"],
        [
            ["Ball radius range", "20-40 mm"],
            ["Collision margin", "5 mm"],
            ["Hover clearance", "150 mm (demo hover height 190 mm)"],
            ["Down-mode hover radius", "500 mm"],
            ["World-aligned roll mode", '"world"'],
            ["Motor dwell", "0.2 s"],
            ["Ball phases", "pick, gripper, drop"],
            ["Map annulus", "95-925 mm in auto mode"],
        ],
        widths=[2.2, 4.2],
    )
    h2(doc, "7.1 Wrist modes and roll policy")
    para(
        doc,
        "In auto mode, the planner tries vertical joint3='down' poses first. If those are invalid, it solves the free wrist and backs hover XY away along the tool axis so open fingers stay clear. In down mode it enforces the vertical tool constraint; the exact grasp limit for a 40 mm ball is about 636.95 mm, but the safe operating map is capped at 550 mm with far hover backoff at 500 mm.",
    )
    para(
        doc,
        "world_aligned_roll() computes a roll that keeps one finger world-aligned despite tool-axis changes. Because fingers are symmetric, candidate rolls are raw + 360k/n and the controller picks the candidate nearest the current roll. Three-finger symmetry is the default; Dum-E-2finger.py uses two-finger symmetry.",
    )
    h2(doc, "7.2 Timing and state writes")
    code(doc, "frames = 1 + 10 * dwell_frames + 9 * (frames_per_move - 1)\n\nThe GUI targets a five-second sequence and repaints at up to about 60 Hz.")
    para(
        doc,
        "build_frames() emits eased samples per move plus dwell frames. The GUI uses a five-second wall-clock schedule; slow redraws skip displayed samples while all ten waypoint events are still sent in order. Live bridge messages and mirrored state writes use background workers. Waypoint frames write mind/robot_state.json; the root robot_state.json is written only when 'Mirror to motors' is enabled. Session events are published to simulation_bridge.json for the MATLAB followers.",
    )

    # 8
    h1(doc, "8. Presentation Layer")
    table(
        doc,
        ["Module", "Responsibility"],
        [
            ["gui/view_limits.py", "Origin-centred 3D bounds, 300 mm grid ticks, aspect-preserving zoom"],
            ["gui/view.py", "Base/zoomed limits, mouse-wheel zoom, fit view, animation-limit synchronization"],
            ["gui/animation.py", "Wall-clock absolute-tick scheduler that skips stale frames rather than stretching runtime"],
            ["gui/pose.py", "Typed XYZ solving through IK, verified with FK before acceptance"],
            ["gui/widgets.py", "Aligned input/target grids, joint panels, lazy Tk/Matplotlib canvas setup"],
            ["movements/robot_arm.py: RobotView", "Shared renderer for every Tk arm view"],
        ],
        widths=[1.9, 4.5],
    )
    para(
        doc,
        "This layer was reorganized in commit 47450e0 to move shared helpers out of the main script. The GUI sandbox entry points (gui/robot_arm_gui.py and the two-finger variant) expose sliders, FK/IK, and the reach envelope without requiring the language model.",
    )

    # 9
    h1(doc, "9. Physical and Simulation Integration")
    h2(doc, "9.1 Motor bridge")
    figure(doc, fig_motor_bus(), "Figure 5. Hardware path from shared pose to AK CAN and MG996R PWM.")
    para(
        doc,
        "motor_controller.py polls robot_state.json using (mtime_ns, size) as a change signature and validates the six canonical joints. The five arm values are passed through in the same engineering degrees consumed by the simulator. Gripper closure 0..1 is converted to MG996R degrees 0..180. The line sent at 115200 baud is:",
    )
    code(doc, "base,joint1,joint2,joint3,gripper_roll,gripper")
    table(
        doc,
        ["Key / joint", "Actuator", "Bus / default", "Commanded range"],
        [
            ["base", "AK45-36 V3", "CAN ID 1, 1 Mbit/s", "-180..180 deg"],
            ["joint1 / shoulder", "AK60-39 V3", "CAN ID 2, 1 Mbit/s", "0..180 deg"],
            ["joint2 / elbow", "AK45-36 V3 (second unit)", "CAN ID 3, 1 Mbit/s", "-150..150 deg"],
            ["joint3 / wrist pitch", "AK45-10 V3", "CAN ID 4, 1 Mbit/s", "-120..120 deg"],
            ["gripper_roll", "AK-10 V3", "CAN ID 5, 1 Mbit/s", "-180..180 deg"],
            ["gripper", "MG996R", "ESP32 PWM GPIO 13", "0..180 deg (0 open, 180 closed)"],
        ],
        caption="Table 7. Actuator map. CAN IDs and GPIOs are configurable defaults, not verified calibration.",
        widths=[1.35, 1.8, 1.5, 1.75],
    )
    para(
        doc,
        "The firmware is a single Arduino IDE sketch folder, actual_application/motor_control/motor_control.ino, with MotorConfig.h and the AKMotorCAN driver beside it. The ESP32 classic TWAI pins default to TX GPIO 5 and RX GPIO 4 through a 3.3 V CAN transceiver; the MG996R uses a level-shifted GPIO 13 PWM signal at 50 Hz with 500..2500 microsecond endpoints. AK drivers must be placed in native CubeMars servo mode with CAN status enabled in CubeMarsTool.",
    )
    para(
        doc,
        "AKMotorCAN implements extended servo frames with arbitration id (packet_id << 8) | motor_id. SET_POS_SPD is packet 6: position is degrees × 10⁴, while speed and acceleration are divided by 10 before being packed as signed/unsigned int16 values. Only 0x29 status frames are decoded as position feedback at 0.1 deg per LSB; the 0x2C servo-mode handshake and 0x09 bootloader frames are ignored. The sketch answers OK,<six applied values> and FB,<six measured or echoed values>, or ERR:<reason>. After 500 ms without a new command it holds the last pose and re-sends it at 20 Hz; a physical e-stop or power disconnect is still required for a hard stop.",
    )
    para(
        doc,
        "This design removes the old 0..180 linear remap of every joint. Because sign, zero offset and mechanical travel are isolated in MotorConfig.h, real actuator calibration does not require changes to the host bridge, GUI labels, Simscape followers or report structure.",
    )
    h2(doc, "9.2 Simscape runners")
    table(
        doc,
        ["Runner", "Role"],
        [
            ["sim_dume.m", "Root integrated v2 follower with pick/place scene, bridge reader, opaque/rebuild helpers"],
            ["MatlabSim/dum_e_v2/follow_dume_v2.m", "Older six-joint v2 state-file follower"],
            ["MatlabSim/dum_e_v3/follow_dume_v3.m", "Two-finger v3 follower using prismatic gripper travel in metres"],
            ["MatlabSim/pick_place_Matlab/follow_dume_pick_place.m", "Local pick-place bridge/session runner"],
        ],
        widths=[2.75, 3.65],
    )
    para(doc, "The GUI-to-MATLAB coordinate conversion is:")
    code(doc, "armPoseDeg = values(1:5) .* [-1 1 1 1 1] + [0 -90 0 0 0];")
    para(
        doc,
        "Generated .slx files are gitignored and rebuilt from URDF on demand. Supporting CAD data includes dum_e_v2_mk16.urdf, loop_constraints.json (three revolute closure loops for the gripper), and the mesh sets under meshes/ and MatlabSim/*/meshes/. cad_inertia_estimates.json carries a PRELIMINARY ONLY warning: unverified 7850 kg/m^3 steel density, excluded non-solids, mesh approximation, and possible double-counted overlaps; its total mass estimate is 164.47 kg.",
    )

    # 10
    h1(doc, "10. Verification and Results")
    h2(doc, "10.1 Reported verification")
    table(
        doc,
        ["Check", "Reported result"],
        [
            ["Resolver suite", "788 checks, 0 failed"],
            ["Tool-layer suite", "57 checks, 0 failed"],
            ["Agent-loop suite", "22 checks, 0 failed (fake client)"],
            ["Root unittest suite", "164 tests, 0 failures, 0 errors (includes Hand following page integration)"],
            ["Pick-place unittest suite", "60 tests, 0 failures, 0 errors"],
            ["Hand-following suite", "25 tests, 0 failures, 0 errors"],
            ["Pyright", "Not rerun for this revision"],
            ["FK -> IK -> FK round trip", "40/40 at 0.000000 mm"],
            ["Parser fast-path smoke", "Known commands and bare coordinate IK emit locally; no agent or Ollama import"],
            ["Agent tool smoke", "Real qwen3:8b call writes a full validated pose"],
            ["GUI / CLI imports", "Clean imports from source with the mind package on sys.path"],
        ],
        caption="Table 8. Figures reported in README.md. Treat these as documented results, not a fresh independent benchmark.",
        widths=[2.8, 3.6],
    )
    h2(doc, "10.2 Locally executed checks")
    para(
        doc,
        "The documented Python checks cover six suites: the deterministic parser, validated tool layer and agent loop with a fake client, plus root, pick-place and hand-following unittest suites. The root suite includes the Hand following page integration tests for lifecycle, camera worker, PNG preview encoding, calibration, pause/resume and simulation-only bridge publishing. The resolver suite includes bare 2/3-number coordinates, labeled x/y/z targets and down-first/auto IK selection. Reported counts are 164 root tests, 60 pick-place tests and 25 hand-following tests.",
    )
    table(
        doc,
        ["Command", "Result"],
        [
            ["python tests/test_resolver.py", "788 checks run, 0 failed"],
            ["python tests/test_mind_tools.py", "57 checks run, 0 failed"],
            ["python tests/test_agent.py", "22 checks run, 0 failed (fake client)"],
            ["python -m compileall -q hand_following mind core gui movements keyboard_control pick_place_demo tests Dum-E.py Dum-E-2finger.py dume_compat.py motor_controller.py", "Clean compile"],
            ["python -m unittest discover -s tests -p 'test_*.py'", "164 tests run, 0 failures, 0 errors"],
            ["python -m unittest discover -s tests/pick_place -p '*_test.py'", "60 tests run, 0 failures, 0 errors"],
            ["Fresh import of mind.agent, mind.tools, mind.models.qwen3_8b and both Dum-E.py hosts", "Clean; mind resolves as a package"],
            ["python hand_following/test_hand_recognition.py", "25 tests, 0 failures, 0 errors"],
            ["arduino-cli compile --fqbn esp32:esp32:esp32 actual_application/motor_control", "Not rerun for this revision; previously succeeded"],
        ],
        caption="Table 9. Fresh verification results on the checked-out tree.",
        widths=[3.6, 2.8],
    )
    para(
        doc,
        "The root and pick-place suites include the current compatibility aliases and CAD-based geometry expectations. The hand_following suite imports core.robot_contract and core.state_io directly and needs no PYTHONPATH setup. The root suite includes tests/test_hand_following_gui.py for the embedded GUI lifecycle and bridge path.",
    )
    h2(doc, "10.3 Reproduction commands")
    code(
        doc,
        "python tests/test_resolver.py\npython tests/test_mind_tools.py\npython tests/test_agent.py\npython -m compileall -q hand_following mind core gui movements keyboard_control pick_place_demo tests Dum-E.py Dum-E-2finger.py dume_compat.py motor_controller.py\npython -m unittest discover -s tests -p 'test_*.py'\npython -m unittest discover -s tests/pick_place -p '*_test.py'\npython hand_following/test_hand_recognition.py\narduino-cli compile --fqbn esp32:esp32:esp32 actual_application/motor_control",
    )
    para(
        doc,
        "Static counts of legacy unittest definitions: test_robot_arm.py 40, test_dume_runtime.py 44, test_robot_contract.py 5, test_motor_controller.py 10, test_view_limits.py 19, test_keyboard_control.py 18, test_keyboard_gui.py 22, pick-place suites 16/14/30, and hand_following 25. The resolver, tool and agent script suites report individual checks rather than unittest methods, so their counts do not map one-to-one onto files. The hand_following suite sits outside the root tests tree.",
    )

    # 11
    h1(doc, "11. Limitations and Maintenance Risks")
    table(
        doc,
        ["Risk", "Impact", "Evidence"],
        [
            ["Ollama dependency", "The parser and local coordinate IK work offline, but ambiguous commands need Ollama and qwen3:8b installed", "mind/ollama_client.py"],
            ["One motion per request", "Multi-step requests must be split into follow-up prompts", "mind/agent.py; agent_system_prompt.txt"],
            ["Six-step tool cap", "A long retry sequence can end with help and no motion", "mind/agent.py:24"],
            ["pick_and_place plans only", "Ten waypoints are returned; the GUI Pick & place mode must run them", "mind/tools.py:pick_and_place"],
            ["Retired classifier archive", "mind/old_plan/ is historical reference only; do not rebuild runtime behavior from it", "mind/old_plan/README.md"],
            ["AK drivers may not be in CubeMars servo mode", "No SET_POS_SPD response or 0x29 feedback until configured in CubeMarsTool", "README.md hardware section; Algorithms.md 10.2"],
            ["Inner reach values inconsistent", "Reach table says 39.21 mm at +/-120°; known issue says 56.93 mm", "README.md reach section"],
            ["Duplicate MATLAB-local Python snapshot", "MatlabSim/pick_place_Matlab copies can drift from root modules", "Directory inventory"],
            ["Hardware calibration defaults", "CAN IDs, GPIOs, sign, zero, travel and PWM endpoints are explicit defaults, not measured values", "MotorConfig.h; README.md hardware section"],
            ["CAD inertia estimates preliminary", "Unverified density and approximation; total 164.47 kg", "cad_inertia_estimates.json:4-5"],
            ["abs(L1-m) hides sign change", "Inner reach reaches zero near joint3 +/-112.07°", "movements/robot_arm.py:1133"],
            ["Placeholder directories", "Root agent/ and hearing/ are empty; the active agent lives in mind/agent.py", "Directory inventory"],
        ],
        caption="Table 10. Open issues and stale documentation identified during the walkthrough.",
        widths=[1.75, 2.65, 2.0],
    )
    h2(doc, "11.1 Resolved historical issues")
    bullets(
        doc,
        [
            "Joint-limit drift between kinematics copies was fixed by centralizing the contract.",
            "Obsolete _reach_bounds was replaced by joint3-aware _reach_bounds_with_joint3.",
            "Sub-documents were corrected to CAD-matched geometry and the five-joint API.",
            "features_macro/ and explain.txt were removed and gitignored.",
            "Gripper opening no longer leaks into FK/IK; GRIP_DEPTH is constant.",
            "RobotArm facade argument forwarding was fixed.",
            "The retired Qwen3-0.6B classifier pipeline was archived under mind/old_plan/ and replaced by the hybrid parser plus Ollama tool agent.",
            "Root and pick-place unittest drift was repaired: legacy aliases are re-exported and stale geometry/fixture expectations follow current CAD-based source behavior.",
            "Bare 2/3-number coordinate commands are now resolved locally with FK/IK, trying down wrist before auto; parser abstentions show only 'Thinking...' while the agent works.",
        ],
    )

    # 12
    h1(doc, "12. Conclusion and Next Steps")
    para(
        doc,
        "Dum-E demonstrates a clean separation between intent acquisition, mathematical motion generation, presentation, and physical/simulation execution. The central lesson is architectural: one canonical six-value pose contract plus shared modules lets five input modes and three consumers interoperate without duplicating kinematics or state logic. The immediate work is operational rather than architectural.",
    )
    bullets(
        doc,
        [
            "Keep qwen3:8b available through Ollama and smoke-test a real tool call on any machine that accepts ambiguous commands.",
            "Wire the agent's pick_and_place plan into an executable GUI sequence if model-driven pick-place is required.",
            "Use CubeMarsTool to put all five AK actuators into servo mode and enable CAN status feedback.",
            "Decide whether MatlabSim/pick_place_Matlab should import root modules or remain a frozen snapshot.",
            "Bench-calibrate CAN IDs, direction signs, zero offsets, travel limits and PWM endpoints, then preserve the degree-for-degree mapping to simulation.",
            "Keep the root and pick-place unittest suites green as kinematics or GUI adapters change.",
            "Do not resume fine-tuning or merging the archived Qwen3-0.6B classifier; improve agent tools or prompts instead.",
        ],
        numbered=True,
    )

    # Appendices
    h1(doc, "Appendix A. Entry Points and Commands")
    table(
        doc,
        ["Command", "Purpose"],
        [
            ["python Dum-E.py", "Main Tk host: Command, Joint angles, XYZ target, Keyboard, Hand following and Pick & place pages"],
            ["python Dum-E-2finger.py", "Main GUI with two-finger gripper configuration"],
            ["python pick_place_demo/ball_pick_place_demo.py", "Standalone ball pick/place window"],
            ["python mind/mind.py", "CLI brain: local parser + coordinate IK fast path with Ollama agent fallback"],
            ["python gui/robot_arm_gui.py", "Kinematics sandbox with sliders, FK/IK, reach envelope"],
            ["python hand_following/hand_recognition.py", "Standalone direct-joint MediaPipe palm-pose CLI; GUI page is in Dum-E.py"],
            ["python keyboard_control/keyboard_control.py", "Windows held-key jog controller"],
            ["python motor_controller.py --port COM3", "Motor watcher / serial bridge"],
            ["ollama pull qwen3:8b", "Install the agent model once; the parser and local coordinate IK need no model"],
            ["sim_dume.m / follow_dume_v2.m / follow_dume_v3.m / follow_dume_pick_place.m", "MATLAB/Simscape followers"],
        ],
        widths=[3.05, 3.35],
    )

    h1(doc, "Appendix B. Directory Map")
    table(
        doc,
        ["Path", "Contents"],
        [
            ["core/", "Joint contract, state mapping, atomic I/O, simulation bridge"],
            ["gui/", "Shared Tk/Matplotlib view helpers and standalone GUIs"],
            ["mind/", "Parser, local coordinate IK, Ollama tool agent, validated tools, CLI (mind/README.md); old_plan/ archives the retired classifier"],
            ["movements/", "Canonical kinematics, pure pick-place planner, renderer"],
            ["pick_place_demo/", "Shared controller, launcher, calculation notes"],
            ["keyboard_control/", "Jog controller, Tk simulator, shared glue"],
            ["hand_following/", "Hand controller modules, landmark model, requirements, tests"],
            ["tests/ and tests/pick_place/", "Resolver, tool, agent, runtime, kinematics, contract, motor, view, keyboard, pick-place suites"],
            ["MatlabSim/dum_e_v2, dum_e_v3, pick_place_Matlab", "Simscape models, runners, URDFs, meshes, local bridge"],
            ["3D_model/ and meshes/", "STEP assemblies and STL mesh sets"],
            ["actual_application/motor_control/", "ESP32 sketch, CubeMars CAN driver, motor configuration"],
            ["docs/", "Existing technical document and this report generator"],
            ["agent/, hearing/", "Empty root placeholders; the active tool agent is mind/agent.py"],
        ],
        widths=[2.55, 3.85],
    )

    h1(doc, "Appendix C. Configuration Artifacts")
    table(
        doc,
        ["Artifact", "Notes"],
        [
            ["mind/agent_system_prompt.txt", "Agent role, safety rules, frame and degree conventions"],
            ["mind/agent_system_prompt.txt + mind/tools.py TOOL_SPECS", "Tool contract sent to qwen3:8b on every request"],
            ["mind/old_plan/", "Archived Qwen3-0.6B classifier: datasets, adapter, training/merge scripts"],
            ["Ollama model store", "qwen3:8b installed locally; no model bundled in the repository"],
            ["hand_following/hand_landmarker.task", "Gitignored; downloaded on first run"],
            ["dum_e_v2_mk16.urdf", "CAD-matched v2 robot description"],
            ["loop_constraints.json", "Three revolute loop closures for gripper fingers"],
            ["cad_inertia_estimates.json", "Preliminary mass/inertia estimates"],
            ["pyrightconfig.json", "Python 3.13 include list and extra paths"],
            [".gitignore / .gitattributes", "Runtime/generated exclusions; Git LFS for large CAD assets"],
        ],
        widths=[2.55, 3.85],
    )

    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    doc.save(OUTPUT)
    print(f"Wrote {OUTPUT}")


if __name__ == "__main__":
    build_report()
