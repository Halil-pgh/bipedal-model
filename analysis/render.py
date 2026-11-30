"""Headless VTK renderer for build123d shapes (PNG output).

render(items, path, view="iso") where items = [(shape, (r,g,b)), ...].
Views: iso, front (looking along -x... i.e. from +x toward the robot),
side (from +y, robot facing right), back, top, or a custom (azimuth, elevation).
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray


def _polydata(shape, tol=0.08, ang=0.25):
    verts, tris = shape.tessellate(tol, ang)
    if not tris:
        return None
    pts = np.array([(v.X, v.Y, v.Z) for v in verts], dtype=float)
    tri = np.asarray(tris, dtype=np.int64)
    cells = np.hstack([np.full((len(tri), 1), 3, dtype=np.int64), tri]).ravel()
    pd = vtk.vtkPolyData()
    p = vtk.vtkPoints()
    p.SetData(numpy_to_vtk(pts, deep=True))
    pd.SetPoints(p)
    ca = vtk.vtkCellArray()
    ca.SetCells(len(tri), numpy_to_vtkIdTypeArray(cells, deep=True))
    pd.SetPolys(ca)
    return pd


VIEWS = {
    "iso": (35.0, 22.0),
    "iso_back": (215.0, 22.0),
    "front": (0.0, 0.0),
    "side": (90.0, 0.0),
    "back": (180.0, 0.0),
    "top": (0.0, 89.0),
}


def render(items, path, view="iso", size=(1400, 1400), title=None, edges=True, parallel=None,
           zoom=1.0, focus=None):
    ren = vtk.vtkRenderer()
    ren.SetBackground(1.0, 1.0, 1.0)
    ren.SetBackground2(0.86, 0.89, 0.93)
    ren.GradientBackgroundOn()
    for shape, color in items:
        pd = _polydata(shape)
        if pd is None:
            continue
        nrm = vtk.vtkPolyDataNormals()
        nrm.SetInputData(pd)
        nrm.SetFeatureAngle(35)
        nrm.SplittingOn()
        nrm.ConsistencyOn()
        nrm.Update()
        m = vtk.vtkPolyDataMapper()
        m.SetInputConnection(nrm.GetOutputPort())
        a = vtk.vtkActor()
        a.SetMapper(m)
        pr = a.GetProperty()
        pr.SetColor(*color[:3])
        if len(color) > 3:
            pr.SetOpacity(color[3])
        pr.SetAmbient(0.18)
        pr.SetDiffuse(0.75)
        pr.SetSpecular(0.25)
        pr.SetSpecularPower(25)
        ren.AddActor(a)
        if edges:
            fe = vtk.vtkFeatureEdges()
            fe.SetInputData(pd)
            fe.BoundaryEdgesOn()
            fe.FeatureEdgesOn()
            fe.SetFeatureAngle(40)
            fe.ManifoldEdgesOff()
            fe.NonManifoldEdgesOff()
            fe.ColoringOff()
            em = vtk.vtkPolyDataMapper()
            em.SetInputConnection(fe.GetOutputPort())
            em.SetResolveCoincidentTopologyToPolygonOffset()
            ea = vtk.vtkActor()
            ea.SetMapper(em)
            ea.GetProperty().SetColor(0.12, 0.12, 0.14)
            ea.GetProperty().SetLineWidth(1.0)
            ea.GetProperty().SetOpacity(0.55)
            ren.AddActor(ea)
    lk = vtk.vtkLightKit()
    lk.SetKeyLightIntensity(0.85)
    lk.AddLightsToRenderer(ren)

    cam = ren.GetActiveCamera()
    if isinstance(view, str):
        az, el = VIEWS[view]
    else:
        az, el = view
    ren.ResetCamera()
    b = ren.ComputeVisiblePropBounds()
    c = np.array(focus) if focus is not None else np.array([(b[0] + b[1]) / 2, (b[2] + b[3]) / 2, (b[4] + b[5]) / 2])
    diag = np.linalg.norm([b[1] - b[0], b[3] - b[2], b[5] - b[4]])
    az_r, el_r = np.radians(az), np.radians(el)
    d = np.array([np.cos(el_r) * np.cos(az_r), np.cos(el_r) * np.sin(az_r), np.sin(el_r)])
    cam.SetFocalPoint(*c)
    cam.SetPosition(*(c + d * diag * 3.0))
    cam.SetViewUp(0, 0, 1) if abs(el) < 85 else cam.SetViewUp(-1, 0, 0)
    use_par = parallel if parallel is not None else (view in ("front", "side", "back", "top"))
    if use_par:
        cam.ParallelProjectionOn()
        ren.ResetCamera()
        cam.SetParallelScale(cam.GetParallelScale() / zoom)
    else:
        cam.SetViewAngle(18)
        ren.ResetCamera()
        cam.Zoom(zoom * 1.05)
    ren.ResetCameraClippingRange()

    if title:
        t = vtk.vtkTextActor()
        t.SetInput(title)
        tp = t.GetTextProperty()
        tp.SetFontSize(26)
        tp.SetColor(0.1, 0.1, 0.15)
        tp.SetFontFamilyToArial()
        t.SetPosition(20, size[1] - 50)
        ren.AddViewProp(t)

    rw = vtk.vtkRenderWindow()
    rw.SetOffScreenRendering(1)
    rw.SetMultiSamples(8)
    rw.AddRenderer(ren)
    rw.SetSize(*size)
    rw.Render()
    w2i = vtk.vtkWindowToImageFilter()
    w2i.SetInput(rw)
    w2i.ReadFrontBufferOff()
    w2i.Update()
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    wr = vtk.vtkPNGWriter()
    wr.SetFileName(str(path))
    wr.SetInputConnection(w2i.GetOutputPort())
    wr.Write()
    rw.Finalize()
    return path
