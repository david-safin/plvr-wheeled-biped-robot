import vtk, cadquery as cq, numpy as np
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray

def shape_to_polydata(shape, tol=0.2, ang=0.3):
    verts, tris = shape.tessellate(tol, ang)
    pts = np.array([[v.x, v.y, v.z] for v in verts], dtype=np.float64)
    tr = np.array(tris, dtype=np.int64)
    pd = vtk.vtkPolyData()
    vp = vtk.vtkPoints(); vp.SetData(numpy_to_vtk(pts, deep=True)); pd.SetPoints(vp)
    cells = np.hstack([np.full((len(tr),1),3,dtype=np.int64), tr]).ravel()
    ca = vtk.vtkCellArray(); ca.SetCells(len(tr), numpy_to_vtkIdTypeArray(cells, deep=True))
    pd.SetPolys(ca)
    n = vtk.vtkPolyDataNormals(); n.SetInputData(pd); n.SetFeatureAngle(35); n.SplittingOn(); n.Update()
    return n.GetOutput()

def render(items, views, fname, size=(700,560), labels=None, cols=2, edges=True):
    """items: list of (shape, (r,g,b), opacity); views: list of (azimuth_dir vector from target to camera, up vector, title)"""
    pds = [(shape_to_polydata(s), c, o) for s,c,o in items]
    imgs=[]
    allb = None
    for s,_,_ in items:
        b=s.BoundingBox()
        bb=np.array([b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax])
        allb = bb if allb is None else np.array([min(allb[0],bb[0]),max(allb[1],bb[1]),min(allb[2],bb[2]),max(allb[3],bb[3]),min(allb[4],bb[4]),max(allb[5],bb[5])])
    ctr = np.array([(allb[0]+allb[1])/2,(allb[2]+allb[3])/2,(allb[4]+allb[5])/2])
    diag = np.linalg.norm([allb[1]-allb[0],allb[3]-allb[2],allb[5]-allb[4]])
    for vdir, up, title in views:
        rw = vtk.vtkRenderWindow(); rw.SetOffScreenRendering(1); rw.SetSize(*size); rw.SetMultiSamples(4)
        r = vtk.vtkRenderer(); r.SetBackground(1,1,1); rw.AddRenderer(r)
        for pd,c,o in pds:
            m=vtk.vtkPolyDataMapper(); m.SetInputData(pd)
            a=vtk.vtkActor(); a.SetMapper(m); a.GetProperty().SetColor(*c); a.GetProperty().SetOpacity(o)
            a.GetProperty().SetSpecular(0.2); a.GetProperty().SetDiffuse(0.85); a.GetProperty().SetAmbient(0.15)
            r.AddActor(a)
            if edges and o>0.5:
                fe=vtk.vtkFeatureEdges(); fe.SetInputData(pd); fe.BoundaryEdgesOn(); fe.FeatureEdgesOn(); fe.SetFeatureAngle(35); fe.ManifoldEdgesOff(); fe.NonManifoldEdgesOff()
                em=vtk.vtkPolyDataMapper(); em.SetInputConnection(fe.GetOutputPort()); em.ScalarVisibilityOff()
                ea=vtk.vtkActor(); ea.SetMapper(em); ea.GetProperty().SetColor(0.15,0.15,0.15); ea.GetProperty().SetLineWidth(1.2)
                r.AddActor(ea)
        # axes
        ax = vtk.vtkAxesActor(); ax.SetTotalLength(diag*0.12,diag*0.12,diag*0.12); ax.SetShaftTypeToLine()
        ax.AxisLabelsOn()
        for t in (ax.GetXAxisCaptionActor2D(),ax.GetYAxisCaptionActor2D(),ax.GetZAxisCaptionActor2D()):
            t.GetCaptionTextProperty().SetFontSize(10); t.GetCaptionTextProperty().SetColor(0,0,0)
        ax.SetPosition(0,0,0)
        r.AddActor(ax)
        cam=r.GetActiveCamera(); vd=np.array(vdir,float); vd/=np.linalg.norm(vd)
        cam.SetFocalPoint(*ctr); cam.SetPosition(*(ctr+vd*diag*3)); cam.SetViewUp(*up)
        cam.SetParallelProjection(1); r.ResetCamera(); cam.SetParallelScale(cam.GetParallelScale()*0.92)
        txt=vtk.vtkTextActor(); txt.SetInput(title); txt.GetTextProperty().SetFontSize(18); txt.GetTextProperty().SetColor(0,0,0); txt.SetPosition(10,size[1]-28); r.AddActor2D(txt)
        rw.Render()
        w=vtk.vtkWindowToImageFilter(); w.SetInput(rw); w.Update()
        from vtk.util.numpy_support import vtk_to_numpy
        im=w.GetOutput(); dims=im.GetDimensions()
        arr=vtk_to_numpy(im.GetPointData().GetScalars()).reshape(dims[1],dims[0],-1)[::-1,:,:3]
        imgs.append(arr)
    rows=[]
    for i in range(0,len(imgs),cols):
        row=imgs[i:i+cols]
        while len(row)<cols: row.append(np.full_like(imgs[0],255))
        rows.append(np.hstack(row))
    grid=np.vstack(rows)
    import PIL.Image as I
    I.fromarray(grid.astype(np.uint8)).save(fname)

ISO=[((1,-1,1),(0,0,1),"iso +x-y+z"),((-1,1,1),(0,0,1),"iso -x+y+z"),((0,0,1),(0,1,0),"top (+z)"),((0,0,-1),(0,1,0),"bottom (-z)")]
