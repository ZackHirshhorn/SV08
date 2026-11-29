"""Matplotlib (Agg) projections of the stock toolhead with the extracted key points."""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.patches import Rectangle
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

import stock_toolhead as st

VIEWS = [("front (X-Z, looking +Y, front = toward viewer)", 0, 2),
         ("side (Y-Z, -Y front on the left)", 1, 2),
         ("top (X-Y, -Y front at the bottom)", 0, 1)]


def triangles(shape, defl=0.5):
    BRepMesh_IncrementalMesh(shape, defl, False, 0.5, True)
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    out = []
    while ex.More():
        f = TopoDS.Face_s(ex.Current())
        loc = TopLoc_Location()
        t = BRep_Tool.Triangulation_s(f, loc)
        if t is not None:
            tr = loc.Transformation()
            P = np.array([[q.X(), q.Y(), q.Z()] for q in (t.Node(i).Transformed(tr) for i in range(1, t.NbNodes() + 1))])
            for i in range(1, t.NbTriangles() + 1):
                a, b, c = t.Triangle(i).Get()
                out.append(P[[a - 1, b - 1, c - 1]])
        ex.Next()
    return np.array(out)


def render(parts, ref, path):
    removed, kept = st.classify(parts)
    fig, axs = plt.subplots(1, 3, figsize=(30, 12))
    skip = ("wire harness", "ptfe tube")
    for p in parts:
        if any(k in p.english for k in skip) and "16mm" not in p.english:
            continue
        removed_ = p in removed
        T = triangles(p.shape)
        if len(T) == 0:
            continue
        col, al = ("tab:red", 0.35) if removed_ else ("gray", 0.15)
        if "5020 turbofan" in p.english:
            col, al = "tab:blue", 0.35
        for ax, (_, i, j) in zip(axs, VIEWS):
            ax.add_collection(PolyCollection(T[:, :, [i, j]], facecolors=col, edgecolors="none", alpha=al))
    nz = ref["nozzle"]
    mouth = ref["fan_5020"]["outlet_mouth"]
    mag = ref["magnets"]
    for (name, i, j), ax in zip(VIEWS, axs):
        ax.set_title(name)
        # nozzle tip
        pt = {0: nz["tip_xy"][0], 1: nz["tip_xy"][1], 2: nz["tip_z"]}
        ax.plot(pt[i], pt[j], "k*", ms=16)
        ax.annotate("nozzle tip", (pt[i], pt[j]), textcoords="offset points", xytext=(8, -14))
        for m in mag:
            c = {0: m["center_x"], 2: m["center_z"], 1: 0.5 * (m["y_min"] + m["y_max"])}
            col = "magenta" if m["set"] == "shroud" else "green"
            if (i, j) == (0, 2):
                ax.plot(c[0], c[2], "o", mfc="none", mec=col, ms=12)
            else:
                ax.plot(c[i], c[j], "s", mfc="none", mec=col, ms=6)
        for sc in ref["fan_5020"]["stock_screws"]:
            c = {0: sc["axis_point_xz"][0], 2: sc["axis_point_xz"][1], 1: 0.5 * (sc["head_y"][1] + sc["tip_y"])}
            ax.plot(c[i], c[j], "x", color="darkorange", ms=12, mew=3)
        # outlet mouth
        def rect(rng, color):
            a0, a1 = rng[i]
            b0, b1 = rng[j]
            ax.plot([a0, a1, a1, a0, a0], [b0, b0, b1, b1, b0], color=color, lw=3)

        rect({0: mouth["x_range"], 1: mouth["y_range"], 2: [mouth["plane_z"]] * 2}, "cyan")
        f25 = ref["fan_2515"]
        rect({0: [f25["intake_face_x"]] * 2, 1: f25["face_rect_y"], 2: f25["face_rect_z"]}, "gold")
        # plate front face
        yf = ref["mating"]["plate_front_face_y"]
        if 1 in (i, j):
            if i == 1:
                ax.axvline(yf, color="green", ls="--", lw=1)
            else:
                ax.axhline(yf, color="green", ls="--", lw=1)
        ax.autoscale()
        ax.set_aspect("equal")
        ax.grid(True)
    axs[0].legend(handles=[
        plt.Line2D([], [], color="tab:red", lw=6, alpha=0.4, label="removed (duct, cover plate, shroud magnets)"),
        plt.Line2D([], [], color="tab:blue", lw=6, alpha=0.4, label="5020 fan (kept)"),
        plt.Line2D([], [], marker="o", mfc="none", mec="magenta", ls="", label="shroud-side magnets"),
        plt.Line2D([], [], marker="o", mfc="none", mec="green", ls="", label="toolhead magnets"),
        plt.Line2D([], [], marker="x", color="darkorange", ls="", label="stock fan screw axes"),
        plt.Line2D([], [], color="cyan", lw=3, label="5020 outlet mouth"),
        plt.Line2D([], [], color="gold", lw=3, label="2515 intake face (+X)"),
        plt.Line2D([], [], marker="*", color="k", ls="", label="nozzle tip"),
    ], loc="upper left")
    fig.savefig(path, dpi=55, bbox_inches="tight")
    plt.close(fig)
