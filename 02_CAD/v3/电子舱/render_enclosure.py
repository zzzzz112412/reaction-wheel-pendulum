"""Preview renders for the enclosure. Needs VTK with an X display:  xvfb-run -a python render_enclosure.py"""
import os, tempfile, math
import numpy as np
import cadquery as cq
import trimesh
import vtk
import enclosure_v3 as E

HERE = os.path.dirname(os.path.abspath(__file__))
V3STL = os.path.join(HERE, "..", "STL")
V2STL = os.path.join(HERE, "..", "..", "v2", "STL")
TMP = tempfile.mkdtemp()


def g2c(m):
    """SolidWorks global (x, y up, z to arm) -> this file's frame (x, -z, y)."""
    T = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]], float)
    return m.apply_transform(T)


def sw_part(path, gmin):
    m = trimesh.load(path)
    m.apply_translation(np.array(gmin) - m.bounds[0])
    return g2c(m)


def cq_mesh(shape, tol=0.05):
    p = os.path.join(TMP, "p%d.stl" % id(shape))
    cq.exporters.export(shape, p, tolerance=tol, angularTolerance=0.1)
    return trimesh.load(p)


def cyl(p0, p1, r, n=48):
    p0, p1 = np.array(p0, float), np.array(p1, float)
    h = np.linalg.norm(p1 - p0)
    m = trimesh.creation.cylinder(radius=r, height=h, sections=n)
    z = (p1 - p0) / h
    T = trimesh.geometry.align_vectors([0, 0, 1], z)
    m.apply_transform(T)
    m.apply_translation((p0 + p1) / 2)
    return m


def actor(mesh, color, opacity=1.0, spec=0.3, emissive=False, smooth=True):
    pts = vtk.vtkPoints()
    for v in mesh.vertices:
        pts.InsertNextPoint(*v)
    polys = vtk.vtkCellArray()
    for f in mesh.faces:
        polys.InsertNextCell(3)
        for i in f:
            polys.InsertCellPoint(int(i))
    pd = vtk.vtkPolyData(); pd.SetPoints(pts); pd.SetPolys(polys)
    if smooth:
        nm = vtk.vtkPolyDataNormals(); nm.SetInputData(pd); nm.SetFeatureAngle(35); nm.SplittingOn(); nm.Update()
        pd = nm.GetOutput()
    mp = vtk.vtkPolyDataMapper(); mp.SetInputData(pd)
    a = vtk.vtkActor(); a.SetMapper(mp)
    pr = a.GetProperty(); pr.SetColor(*color); pr.SetOpacity(opacity)
    pr.SetSpecular(spec); pr.SetSpecularPower(40); pr.SetDiffuse(0.85); pr.SetAmbient(0.15)
    if emissive:
        pr.SetAmbient(1.0); pr.SetDiffuse(0.0); pr.SetAmbientColor(*color)
    return a


def edges_actor(mesh, color=(0.0, 0.85, 1.0), angle=40, width=1.2):
    """feature edges, used as a thin neon outline on the shell (render only)."""
    pts = vtk.vtkPoints()
    for v in mesh.vertices:
        pts.InsertNextPoint(*v)
    polys = vtk.vtkCellArray()
    for f in mesh.faces:
        polys.InsertNextCell(3)
        for i in f:
            polys.InsertCellPoint(int(i))
    pd = vtk.vtkPolyData(); pd.SetPoints(pts); pd.SetPolys(polys)
    fe = vtk.vtkFeatureEdges(); fe.SetInputData(pd); fe.BoundaryEdgesOff(); fe.ManifoldEdgesOff(); fe.NonManifoldEdgesOff()
    fe.FeatureEdgesOn(); fe.SetFeatureAngle(angle); fe.ColoringOff(); fe.Update()
    mp = vtk.vtkPolyDataMapper(); mp.SetInputConnection(fe.GetOutputPort()); mp.ScalarVisibilityOff()
    a = vtk.vtkActor(); a.SetMapper(mp)
    a.GetProperty().SetColor(*color); a.GetProperty().SetLineWidth(width); a.GetProperty().SetOpacity(0.35)
    return a


def build(explode=0.0, arm_angle_deg=0.0, with_context=True):
    acts = []
    GRAPHITE = (0.17, 0.175, 0.19)
    base = cq_mesh(E.make_base())
    lid = cq_mesh(E.make_lid()); lid.apply_translation([0, 0, explode])
    win = cq_mesh(E.make_window()); win.apply_translation([0, 0, explode * 1.6])
    acts += [actor(base, GRAPHITE, spec=0.25), actor(lid, (0.2, 0.205, 0.22), spec=0.35)]
    acts += [actor(win, (0.10, 0.12, 0.15), opacity=0.38, spec=1.0)]
    # board
    pcb = trimesh.creation.box(extents=[50, 50, 1.6]); pcb.apply_translation([E.BX, E.BY, (E.PCB_Z0 + E.PCB_Z1) / 2])
    acts.append(actor(pcb, (0.05, 0.32, 0.16), spec=0.5))
    env = cq_mesh(E.make_board_env().cut(E.rect(E.BX0, E.BX1, E.BY0, E.BY1, E.PCB_Z0 - 1, E.PCB_Z1)))
    acts.append(actor(env, (0.12, 0.14, 0.13), spec=0.4))
    esp = trimesh.creation.box(extents=[17.2, 21, 3.2]); esp.apply_translation([E.BX0 + 33.2, E.BY1 - 4.5, E.PCB_Z1 + 1.6])
    acts.append(actor(esp, (0.55, 0.57, 0.6), spec=0.8))
    for x in (E.M0_X, E.M1_X):
        t = trimesh.creation.box(extents=[x[1] - x[0], 8, 10]); t.apply_translation([(x[0] + x[1]) / 2, E.BY0 + 4, E.PCB_Z1 + 5])
        acts.append(actor(t, (0.1, 0.55, 0.3)))
    # LED strip + light pipes (glowing)
    strip = trimesh.creation.box(extents=[5 * E.LED_PITCH, 12, 0.4]); strip.apply_translation([E.BX, E.LED_Y, E.LID0 + 1.0 + explode])
    acts.append(actor(strip, (0.9, 0.9, 0.9)))
    for i, x in enumerate(E.LED_X):
        col = [(0.0, 0.9, 1.0), (0.0, 0.9, 1.0), (0.1, 1.0, 0.5), (0.0, 0.9, 1.0), (0.0, 0.9, 1.0)][i]
        acts.append(actor(cyl([x, E.LED_Y, E.LID0 + 1.2 + explode], [x, E.LED_Y, E.LID1 + 0.02 + explode], 1.5), col, emissive=True))
    # rear panel: 16 mm button with ring LED + DC jack
    Y = E.MAIN[3] + E.T
    bx, bz = E.BTN_XZ
    acts.append(actor(cyl([bx, Y, bz], [bx, Y + 2.2, bz], 9.5), (0.75, 0.76, 0.78), spec=0.9))
    acts.append(actor(cyl([bx, Y + 2.2, bz], [bx, Y + 2.4, bz], 8.6), (0.1, 0.55, 1.0), emissive=True))
    acts.append(actor(cyl([bx, Y + 2.2, bz], [bx, Y + 2.5, bz], 7.6), (0.7, 0.71, 0.73), spec=0.9))
    acts.append(actor(cyl([bx, Y - 31.5, bz], [bx, Y - E.T, bz], 8), (0.6, 0.6, 0.6)))
    gx, gz = E.GX12_XZ
    acts.append(actor(cyl([gx, Y, gz], [gx, Y + 3.0, gz], 8.5), (0.7, 0.7, 0.72), spec=0.9))
    acts.append(actor(cyl([gx, Y + 2.9, gz], [gx, Y + 3.1, gz], 5.2), (0.05, 0.05, 0.05)))
    if with_context:
        # cart version context (Rail_Interface.md): 2020 x 180 on an MGN12H carriage, MGN12 rail on a 2040 base (approximate)
        prof = E.rect(-135, 45, E.PROFILE_Y[0], E.PROFILE_Y[1], -43, -23)
        acts.append(actor(cq_mesh(prof), (0.62, 0.64, 0.67), spec=0.6))
        plate = trimesh.creation.box(extents=[60, 60, 6]); plate.apply_translation([-45, 42, -46])
        acts.append(actor(plate, (0.17, 0.175, 0.19), spec=0.25))
        car = trimesh.creation.box(extents=[45.4, 27, 10]); car.apply_translation([-45, 42, -54])
        acts.append(actor(car, (0.7, 0.72, 0.75), spec=0.8))
        rail = trimesh.creation.box(extents=[400, 12, 8]); rail.apply_translation([-45, 42, -63])
        acts.append(actor(rail, (0.75, 0.77, 0.8), spec=0.9))
        base2040 = trimesh.creation.box(extents=[420, 40, 20]); base2040.apply_translation([-45, 42, -77])
        acts.append(actor(base2040, (0.62, 0.64, 0.67), spec=0.6))
        seatm = sw_part(os.path.join(V3STL, "轴承座_v3_D16.05.STL"), (-26, -38, -58.5))
        acts.append(actor(seatm, GRAPHITE, spec=0.25))
        # rotating group: arm, motor, flywheel, about the shaft (global Z axis = this frame's -Y)
        arm = sw_part(os.path.join(V3STL, "摆臂_v3.STL"), (-21, -20, -0.5))
        motor = g2c(cyl([0, 120, 8.5], [0, 120, 34.5], 14))
        fw = trimesh.load(os.path.join(V2STL, "飞轮_v2.STL"))
        fw.apply_translation(-fw.bounds[0] - [60, 0, 60])           # centre, y 0..12
        fw.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))  # y -> z
        fw.apply_translation([0, 120, 26.5 - fw.bounds[0][2]])
        fw = g2c(fw)
        R = trimesh.transformations.rotation_matrix(math.radians(arm_angle_deg), [0, 1, 0])
        for m, c, s in ((arm, GRAPHITE, 0.25), (motor, (0.08, 0.08, 0.08), 0.6), (fw, (0.12, 0.12, 0.13), 0.35)):
            m.apply_transform(R)
            acts.append(actor(m, c, spec=s))
        acts.append(actor(cyl([0, -16, 0], [0, 60, 0], 4), (0.7, 0.7, 0.72), spec=0.9))
    return acts


def render(acts, cam_pos, focal, fname, size=(1600, 1100), view_up=(0, 0, 1), zoom=1.0, ortho=False):
    ren = vtk.vtkRenderer(); ren.SetBackground(0.035, 0.04, 0.05); ren.SetBackground2(0.16, 0.18, 0.22); ren.GradientBackgroundOn()
    for a in acts:
        ren.AddActor(a)
    ren.SetUseFXAA(True)
    lk = vtk.vtkLightKit(); lk.SetKeyLightIntensity(0.85); lk.AddLightsToRenderer(ren)
    cam = ren.GetActiveCamera(); cam.SetPosition(*cam_pos); cam.SetFocalPoint(*focal); cam.SetViewUp(*view_up)
    if ortho:
        cam.ParallelProjectionOn()
    ren.ResetCamera(); cam.Zoom(zoom)
    rw = vtk.vtkRenderWindow(); rw.SetMultiSamples(0); rw.AddRenderer(ren); rw.SetSize(*size); rw.Render()
    w2i = vtk.vtkWindowToImageFilter(); w2i.SetInput(rw); w2i.SetScale(1); w2i.ReadFrontBufferOff(); w2i.Update()
    wr = vtk.vtkPNGWriter(); wr.SetFileName(fname); wr.SetInputConnection(w2i.GetOutputPort()); wr.Write()
    print("wrote", fname)


if __name__ == "__main__":
    out = os.path.join(HERE, "预览")
    os.makedirs(out, exist_ok=True)
    c = (E.BX, E.BY, -10)
    full = build(arm_angle_deg=-25)
    render(full, (-300, -230, 170), (-45, 45, 10), os.path.join(out, "电子舱_v3_整体.png"), zoom=1.9)
    render(full, (-170, 330, 210), (-45, 45, 10), os.path.join(out, "电子舱_v3_整体_后方.png"), zoom=1.9)
    box = build(with_context=False)
    render(box, (E.BX - 160, E.BY - 170, 150), c, os.path.join(out, "电子舱_v3_前视.png"), zoom=1.35)
    render(box, (E.BX - 140, E.BY + 190, 90), c, os.path.join(out, "电子舱_v3_后面板.png"), zoom=1.35)
    render(build(explode=35, with_context=False), (E.BX - 160, E.BY - 170, 170), (E.BX, E.BY, 5), os.path.join(out, "电子舱_v3_爆炸.png"), zoom=1.3)
    render(box, (E.BX, E.BY, 400), c, os.path.join(out, "电子舱_v3_俯视.png"), view_up=(0, -1, 0), zoom=1.4, ortho=True)
