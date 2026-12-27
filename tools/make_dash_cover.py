#!/usr/bin/env python3
# /// script
# dependencies = ["manifold3d", "numpy"]
# ///
"""
make_dash_cover.py - cover for the Alfa 145's 1-DIN storage compartment, with
the CYD, the ISO 9141 Click and a MAX9814 microphone on its back.

    uv run tools/make_dash_cover.py       # writes hardware/dash_*

It covers the left two thirds (driver's side); the rest stays open for storage,
with a divider so nothing in there reaches the electronics. The CYD (50 mm) is
higher than the opening (47 mm), so it sits in a shallow box in FRONT of the
compartment's frame. The Click fits through the opening and hangs behind.

Board dimensions, the Click holder and the mesh builder come from make_case.py.
Positions below are as seen from the driver's seat: x to the right and y up,
from the lower left corner of the opening. z runs from the front face into the
dash. The part is generated front face down, the way it is printed, which turns
it round: that is what px() does.
"""
import argparse

import manifold3d
import numpy as np

import make_case as mc

# ---------------------------------------------------------------------------
# PARAMETERS - mm
# ---------------------------------------------------------------------------
OPEN_W, OPEN_H = 185.0, 47.0     # the opening, measured on the compartment
# How far the cover reaches over the frame. ESTIMATED from photos (frame about
# 6 mm at the side, 8 above, 15 below): dash_fitcheck.stl shows if it is right.
OVER_LEFT, OVER_Y = 4.5, 7.9

FACE_T = 2.5                     # front plate
WALL = mc.WALL
GLASS_GAP = 1.0                  # glass to the inside of the front plate
BACK_CLEAR = 6.0                 # behind the CYD board, before the frame: room
                                 # for its connectors and for the wires to turn
CYD_X = 6.3                      # left edge of the CYD board
CLICK_X = CYD_X + mc.CYD_W + 4.0 # left edge of the Click board
DIV_DEPTH = 40.0                 # divider, from the frame into the compartment
DIV_H0, DIV_H1 = 44.0, 38.0      # its height at the frame and at the far end:
                                 # the compartment gets narrower towards the back
CLIP_T, CLIP_GAP, CLIP_BITE = 1.6, 1.0, 0.8   # Click clips: arm thickness, room
                                 # to bend, and how far the hook covers the board
SCREW_HOLE, BOSS_OD = 3.3, 7.0   # M3 x 20 from the front, into the frame
SCREW_OUT = 4.0                  # screw centre above / below the opening

# MAX9814 microphone module, capsule towards the front plate. Sellers list 25 to
# 26 x 14 mm and 9 mm over the capsule; nobody lists the mounting holes, so it is
# held by its long edges. MEASURE YOURS, the capsule position most of all.
MIC_L, MIC_W, MIC_T = 26.0, 14.0, 1.6
MIC_CAPS_H = 7.5                 # capsule height above the board
MIC_CAPS_X = 6.5                 # capsule centre from that end of the board
MIC_HOLE, MIC_PITCH = 2.0, 3.2   # sound holes: one with six around it
BADGE_DEPTH = 1.4                # colour depth from the front face, 7 layers. Less
                                 # than the case lid's 3.0: face down the badge is
                                 # printed first, so no darker filament bleeds in
BADGE_MARGIN = 2.5               # to the window and to the edge

# ---------------------------------------------------------------------------
# Derived
# ---------------------------------------------------------------------------
X0 = -OVER_LEFT
X1 = CLICK_X + mc.CLICK_W + mc.CLICK_RAIL_T + 0.6 + WALL
Y0, Y1 = -OVER_Y, OPEN_H + OVER_Y
POST_H = mc.CYD_STACK_H + GLASS_GAP
BOX_H = FACE_T + POST_H + mc.CYD_T + BACK_CLEAR      # front face to the frame
CYD_Y = (OPEN_H - mc.CYD_D) / 2
CLICK_Y = CLIP_GAP + CLIP_T      # as low as the opening allows, the mic goes above
CLICK_TOP = CLICK_Y + mc.CLICK_D + mc.CLICK_RAIL_T   # upper side of its holder
MIC_X1 = X1 - WALL - 0.3         # capsule end, against the storage-side wall
MIC_Y = CLICK_TOP + 0.3
MIC_Z = FACE_T + MIC_CAPS_H + 0.6                    # front side of the mic board
MIC_CX, MIC_CY = MIC_X1 - MIC_CAPS_X, MIC_Y + MIC_W / 2
SPLIT_X = CYD_X + mc.CYD_W       # the plate is built in two parts, left and right
SCREWS = [(x, y) for x in (X0 + WALL + 3.0, X1 - WALL - 3.0)
          for y in (-SCREW_OUT, OPEN_H + SCREW_OUT)]


def px(x):
    """Driver's view to print position (front face down)."""
    return X1 - x


class Solids(mc.Mesh):
    """make_case's mesh builder, which writes overlapping blocks, but remembering
    each block so that fused() can join them into one clean solid. Blocks that
    merely share an edge are "non-manifold" to a slicer."""

    def __init__(self):
        super().__init__()
        self.blocks = []

    def _block(self, add, *args):
        start = len(self.tris)
        add(*args)
        if len(self.tris) > start:                    # box() skips empty ones
            self.blocks.append(self.tris[start:])

    def box(self, *args):
        self._block(super().box, *args)

    def wedge(self, *args):
        self._block(super().wedge, *args)

    def tube(self, *args):
        self._block(super().tube, *args)

    def prism(self, *args):
        self._block(super().prism, *args)

    def taper(self, p, q):
        """Block between a lower and an upper rectangle of four corners each."""
        def add():
            self.quad(p[0], p[3], p[2], p[1])
            self.quad(*q)
            for i in range(4):
                j = (i + 1) % 4
                self.quad(p[i], p[j], q[j], q[i])
        self._block(add)

    def fused(self):
        if sum(map(len, self.blocks)) != len(self.tris):
            raise ValueError("some faces belong to no block and would be lost")
        solids = []
        for tris in self.blocks:
            verts, index = np.unique(np.round(np.array(tris, float), 5).reshape(-1, 3),
                                     axis=0, return_inverse=True)
            faces = index.reshape(-1, 3)
            keep = [len(set(f)) == 3 for f in faces.tolist()]
            solid = manifold3d.Manifold(manifold3d.Mesh64(verts, faces[keep].astype(np.uint64)))
            if solid.status() != manifold3d.Error.NoError or solid.volume() <= 0:
                raise ValueError("block is not a proper solid: %s" % solid.status())
            solids.append(solid)
        # Then drop slivers that would collapse when written with 4 decimals.
        whole = manifold3d.Manifold.batch_boolean(solids, manifold3d.OpType.Add).simplify(0.0005)
        if len(whole.decompose()) != 1:
            raise ValueError("the part falls apart into loose pieces")
        out = whole.to_mesh64()
        mesh = mc.Mesh()
        mesh.tris = [tuple(tuple(v) for v in tri)
                     for tri in out.vert_properties[:, :3][out.tri_verts].tolist()]
        return mesh


def right_plate(m, x0, lo, hi, t):
    """The plate right of the screen, with the sound holes in front of the
    microphone: rows of square holes, each rounded by a short tube."""
    x1, dy, s = px(SPLIT_X), MIC_PITCH * 0.866, MIC_HOLE / 2 + 0.05
    y = lo
    for row, xs in ((-1, (-0.5, 0.5)), (0, (-1, 0, 1)), (1, (-0.5, 0.5))):
        cy = MIC_CY + row * dy
        top = hi if row == 1 else cy + dy / 2
        holes = [px(MIC_CX) + k * MIC_PITCH for k in xs]
        m.plate_with_windows(x0, y, x1, top, 0, t, [(x - s, cy - s, x + s, cy + s) for x in holes])
        for x in holes:
            m.tube(x, cy, 0, t, MIC_HOLE + 1.2, MIC_HOLE)
        y = top


def face(m, t):
    """Front plate with the screen window and the four screw holes. The holes
    are square here and rounded by the bosses, which overlap their corners."""
    s = BOSS_OD / 2 * 0.7
    holes = [(px(x) - s, y - s, px(x) + s, y + s) for x, y in SCREWS]
    sx = CYD_X + mc.CYD_W / 2 + mc.CYD_SCREEN_OFF_X
    sy = CYD_Y + mc.CYD_D / 2 + mc.CYD_SCREEN_OFF_Y
    w, h = mc.CYD_SCREEN_W + mc.SCREEN_MARGIN, mc.CYD_SCREEN_D + mc.SCREEN_MARGIN
    lo, hi = 0.0, OPEN_H                       # screws outside this band, window in it
    m.plate_with_windows(0, Y0, X1 - X0, lo, 0, t, [b for b in holes if b[3] < lo])
    right_plate(m, 0, lo, hi, t)
    m.plate_with_window(px(SPLIT_X), lo, X1 - X0, hi, 0, t,
                        px(sx) - w / 2, sy - h / 2, px(sx) + w / 2, sy + h / 2)
    m.plate_with_windows(0, hi, X1 - X0, Y1, 0, t, [b for b in holes if b[1] > hi])


def cyd_posts(m, z):
    """Posts on the front plate; the board goes on glass first and is screwed
    from behind with M3 self-tapping screws."""
    for dx in (mc.CYD_HOLE_INSET_X, mc.CYD_W - mc.CYD_HOLE_INSET_X):
        for dy in (mc.CYD_HOLE_INSET_Y, mc.CYD_D - mc.CYD_HOLE_INSET_Y):
            m.tube(px(CYD_X + dx), CYD_Y + dy, z - 0.2, z + POST_H, mc.POST_OD, mc.POST_ID)


def click_mount(m):
    """make_case's holder, but with bending clips instead of its snap nubs. On
    the dash the board hangs upright with the pocket at the top, so without a
    real catch at the lower edge it would slide out."""
    ox, bz = px(CLICK_X + mc.CLICK_W), mc.CLICK_BOARD_Z + FACE_T
    mc.click_holder(m, board_z=bz - 2.0, ox=ox, oy=CLICK_Y, nubs=False)
    y1 = CLICK_Y - CLIP_GAP
    z = bz + mc.CLICK_T + 0.3                         # just above the board
    for x0, x1 in ((ox, ox + mc.CLICK_TERM_X0 - 1.0),
                   (ox + mc.CLICK_TERM_X1 + 1.0, ox + mc.CLICK_W)):
        m.box(x0, y1 - CLIP_T, FACE_T - 0.2, x1, y1, z + 0.2)
        m.wedge(x0, y1 - CLIP_T, x1, CLICK_Y + CLIP_BITE, z, z + 2.2, z + 0.6)


def mic_mount(m):
    """The mic board's lower edge goes under a fixed lip on the Click holder's
    back wall, its upper edge snaps behind two bending clips."""
    base, back = FACE_T - 0.2, MIC_Z + MIC_T + 0.3
    x0, y1 = MIC_X1 - MIC_L, MIC_Y + MIC_W
    for a, b in ((x0 + 1.0, x0 + 6.0), (x0 + 12.0, x0 + 17.0)):   # clear of the capsule
        l, r = px(b), px(a)
        m.box(l, CLICK_TOP - 0.2, base, r, MIC_Y + 1.0, MIC_Z)               # lower ledge
        m.box(l, CLICK_TOP - 0.2, back, r, MIC_Y + 1.0, back + 1.2)          # lip over it
        m.box(l, y1 - 1.0, base, r, y1 + 0.1, MIC_Z)                         # upper ledge
        arm = y1 + 0.7
        m.box(l, arm, base, r, arm + 1.2, back + 0.2)                        # clip
        # hook: slopes down towards the board, so the board pushes it aside
        m.wedge(l, y1 - 0.8, r, arm + 1.2, back, back + 0.6, back + 2.0)
    m.box(px(x0 - 0.3), CLICK_TOP - 0.2, base, px(x0 - 1.8), MIC_Y + 2.5, back + 1.2)  # end stop


def build_cover():
    m = Solids()
    w = X1 - X0
    face(m, FACE_T)
    m.box(0, Y0, 0, w, Y0 + WALL, BOX_H)
    m.box(0, Y1 - WALL, 0, w, Y1, BOX_H)
    m.box(w - WALL, Y0, 0, w, Y1, BOX_H)              # driver's side
    m.box(0, Y0, 0, WALL, Y1, BOX_H)                  # storage side
    for x, y in SCREWS:
        m.tube(px(x), y, 0, BOX_H, BOSS_OD, SCREW_HOLE)
    cyd_posts(m, FACE_T)
    click_mount(m)
    mic_mount(m)
    # Divider: carries on from the storage-side wall, tapered, 1 mm overlap.
    c, a, b = OPEN_H / 2, DIV_H0 / 2, DIV_H1 / 2
    z0, z1 = BOX_H - 1.0, BOX_H + DIV_DEPTH
    p = [(0, c - a, z0), (WALL, c - a, z0), (WALL, c + a, z0), (0, c + a, z0)]
    q = [(0, c - b, z1), (WALL, c - b, z1), (WALL, c + b, z1), (0, c + b, z1)]
    m.taper(p, q)
    return m


def badge(polys):
    """Badge outlines flush in the front face, right of the screen, as a mesh of
    its own for a second filament. Same size for every layer of the badge."""
    pts = [p for poly in mc.BADGE_FRONT + mc.BADGE_BACK for p in poly]
    bx0, bx1 = min(p[0] for p in pts), max(p[0] for p in pts)
    by0, by1 = min(p[1] for p in pts), max(p[1] for p in pts)
    window = (CYD_X + mc.CYD_W / 2 + mc.CYD_SCREEN_OFF_X
              + (mc.CYD_SCREEN_W + mc.SCREEN_MARGIN) / 2)
    x0, x1 = window + BADGE_MARGIN, X1 - BADGE_MARGIN
    scale = min((x1 - x0) / (bx1 - bx0), OPEN_H / (by1 - by0))   # clear of the screws
    m = Solids()
    for poly in polys:
        out = [(px((x0 + x1) / 2 + (x - (bx0 + bx1) / 2) * scale),
                OPEN_H / 2 + (y - (by0 + by1) / 2) * scale) for x, y in poly]
        if mc._area(out) < 0:                 # px() turns the outline round
            out.reverse()
        m.prism(out, 0, BADGE_DEPTH)
    return m


def build_fitcheck():
    """Thin front plate only: checks the outline on the frame, the window, the
    CYD's holes and glass height, and serves as the drilling template."""
    m = Solids()
    t = 1.2
    face(m, t)
    for x, y in SCREWS:
        m.tube(px(x), y, 0, t + 1.0, BOSS_OD, SCREW_HOLE)
    cyd_posts(m, t)
    return m


def build_holderfit():
    """Just the Click and microphone corner of the cover, to try both clips and
    the position of the sound holes."""
    m = Solids()
    lo, hi = CLICK_Y - CLIP_GAP - CLIP_T - 1.0, MIC_Y + MIC_W + 3.0
    right_plate(m, 0, lo, hi, FACE_T)
    m.box(0, lo, 0, WALL, hi, BOX_H)
    click_mount(m)
    mic_mount(m)
    return m


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out-dir", default="hardware")
    args = ap.parse_args()
    cover = build_cover().fused()
    if mc.BADGE_FRONT and mc.BADGE_BACK:
        # The badge lies inside the cover's plate; slicers give an overlap to the
        # part listed last, so triangle after cover and clover after triangle.
        n = mc.write_3mf("%s/dash_cover.3mf" % args.out_dir,
                         [("cover", cover, "#303236"),
                          ("badge triangle", badge(mc.BADGE_BACK).fused(), "#F2F2F2"),
                          ("badge clover", badge(mc.BADGE_FRONT).fused(), "#0F7A32")],
                         name="Dash cover")
        print("%-14s %5d triangles  cover + triangle + clover" % ("dash_cover.3mf", n))
    else:
        print("no tools/badge_data.py, so no dash_cover.3mf: run tools/trace_badge.py")
    for name, mesh in (("dash_cover", cover), ("dash_fitcheck", build_fitcheck().fused()),
                       ("dash_holderfit", build_holderfit().fused())):
        mesh.save("%s/%s.stl" % (args.out_dir, name), name)
        lo, hi = mesh.bounds()
        print("%-14s %5d triangles  %.1f x %.1f x %.1f mm"
              % (name, len(mesh.tris), *(hi[i] - lo[i] for i in range(3))))
    print("stands %.1f mm in front of the frame, %.1f mm of the opening stays open (%.0f%%)"
          % (BOX_H, OPEN_W - X1, 100 * (OPEN_W - X1) / OPEN_W))


if __name__ == "__main__":
    main()
