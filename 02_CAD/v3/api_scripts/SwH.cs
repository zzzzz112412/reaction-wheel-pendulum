using System;
using System.IO;
using System.Text;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

public static class SwH
{
    public static SldWorks App;
    public static StringBuilder Log = new StringBuilder();
    public static void P(string s) { Log.AppendLine(s); }

    public static SldWorks Connect()
    {
        if (App != null) return App;
        try { App = (SldWorks)Marshal.GetActiveObject("SldWorks.Application"); }
        catch { App = null; }
        if (App == null)
        {
            Type t = Type.GetTypeFromProgID("SldWorks.Application");
            App = (SldWorks)Activator.CreateInstance(t);
            App.Visible = false;
        }
        App.UserControl = false;
        return App;
    }

    public static ModelDoc2 Open(string path)
    {
        Connect();
        int type = (int)swDocumentTypes_e.swDocPART;
        string ext = Path.GetExtension(path).ToUpper();
        if (ext == ".SLDASM") type = (int)swDocumentTypes_e.swDocASSEMBLY;
        if (ext == ".SLDDRW") type = (int)swDocumentTypes_e.swDocDRAWING;
        int err = 0, warn = 0;
        ModelDoc2 m = (ModelDoc2)App.OpenDoc6(path, type, (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref err, ref warn);
        if (m == null) P("OPEN FAIL " + path + " err=" + err + " warn=" + warn);
        return m;
    }

    public static void Close(ModelDoc2 m)
    {
        if (m != null) App.CloseDoc(m.GetTitle());
    }

    public static string F(double v) { return (v * 1000).ToString("0.###"); }

    public static void Mass(ModelDoc2 m)
    {
        MassProperty mp = (MassProperty)m.Extension.CreateMassProperty();
        if (mp == null) { P("  mass: n/a"); return; }
        double[] c = (double[])mp.CenterOfMass;
        P("  mass(kg)=" + mp.Mass.ToString("0.#####") + " vol(cm3)=" + (mp.Volume * 1e6).ToString("0.###") + " density=" + mp.Density.ToString("0.#") +
          " CoM(mm)=(" + F(c[0]) + "," + F(c[1]) + "," + F(c[2]) + ")");
        double[] mi = (double[])mp.GetMomentOfInertia(0); // about CoM, output coord system
        P("  I@CoM (kg m2) xx=" + mi[0].ToString("E3") + " yy=" + mi[4].ToString("E3") + " zz=" + mi[8].ToString("E3"));
    }

    public static void PartInfo(string path, bool feats)
    {
        ModelDoc2 m = Open(path);
        if (m == null) return;
        P("== " + Path.GetFileName(path));
        if (m.GetType() == (int)swDocumentTypes_e.swDocPART)
        {
            PartDoc pd = (PartDoc)m;
            double[] b = (double[])pd.GetPartBox(true);
            P("  box(mm) x[" + F(b[0]) + "," + F(b[3]) + "] y[" + F(b[1]) + "," + F(b[4]) + "] z[" + F(b[2]) + "," + F(b[5]) + "]");
            string db;
            string mat = pd.GetMaterialPropertyName2("", out db);
            P("  material=" + mat);
        }
        Mass(m);
        if (feats)
        {
            Feature f = (Feature)m.FirstFeature();
            while (f != null)
            {
                string tn = f.GetTypeName2();
                if (tn != "MaterialFolder" && tn != "HistoryFolder" && tn != "SensorFolder" && tn != "DocsFolder" && tn != "DetailCabinet" && tn != "SurfaceBodyFolder" && tn != "SolidBodyFolder" && tn != "CommentsFolder" && tn != "FavoriteFolder" && tn != "SelectionSetFolder" && tn != "EnvFolder" && tn != "InkMarkupFolder" && tn != "EqnFolder" && tn != "AmbientLight" && tn != "DirectionLight" && tn != "MateGroup")
                {
                    StringBuilder ds = new StringBuilder();
                    DisplayDimension dd = (DisplayDimension)f.GetFirstDisplayDimension();
                    while (dd != null)
                    {
                        Dimension d = (Dimension)dd.GetDimension2(0);
                        ds.Append(d.Name + "=" + (d.GetSystemValue3(1, null) is double[] ? ((double[])d.GetSystemValue3(1, null))[0] * 1000 : 0).ToString("0.###") + " ");
                        dd = (DisplayDimension)f.GetNextDisplayDimension(dd);
                    }
                    P("  feat " + f.Name + " [" + tn + "] " + ds.ToString());
                }
                f = (Feature)f.GetNextFeature();
            }
        }
    }

    public static void AsmInfo(string path)
    {
        ModelDoc2 m = Open(path);
        if (m == null) return;
        P("== ASM " + Path.GetFileName(path));
        Mass(m);
        AssemblyDoc a = (AssemblyDoc)m;
        object[] comps = (object[])a.GetComponents(false);
        foreach (object o in comps)
        {
            Component2 c = (Component2)o;
            MathTransform t = c.Transform2;
            double[] d = (double[])t.ArrayData;
            object bo = c.GetBox(false, false);
            string bs = "";
            if (bo != null) { double[] b = (double[])bo; bs = " box x[" + F(b[0]) + "," + F(b[3]) + "] y[" + F(b[1]) + "," + F(b[4]) + "] z[" + F(b[2]) + "," + F(b[5]) + "]"; }
            P("  comp " + c.Name2 + " file=" + Path.GetFileName(c.GetPathName()) + " fixed=" + c.IsFixed() + " supp=" + c.GetSuppression() +
              " R=[" + d[0].ToString("0.###") + "," + d[1].ToString("0.###") + "," + d[2].ToString("0.###") + "; " + d[3].ToString("0.###") + "," + d[4].ToString("0.###") + "," + d[5].ToString("0.###") + "; " + d[6].ToString("0.###") + "," + d[7].ToString("0.###") + "," + d[8].ToString("0.###") + "] T=(" + F(d[9]) + "," + F(d[10]) + "," + F(d[11]) + ")" + bs);
        }
    }

    // ---------------- builder ----------------
    public static ModelDoc2 M;
    public static SketchManager SM;
    public static MathUtility MU;
    public static Sketch CurSk;
    public static MathTransform CurT;
    public const string FRONT = "前视基准面", TOP = "上视基准面", RIGHT = "右视基准面";

    public static ModelDoc2 NewPart()
    {
        Connect();
        MU = (MathUtility)App.GetMathUtility();
        string tpl = App.GetUserPreferenceStringValue((int)swUserPreferenceStringValue_e.swDefaultTemplatePart);
        M = (ModelDoc2)App.NewDocument(tpl, 0, 0, 0);
        SM = M.SketchManager;
        SM.AddToDB = true;
        SM.DisplayWhenAdded = false;
        return M;
    }

    public static void SetDensity(double kgm3)
    {
        M.Extension.SetUserPreferenceDouble((int)swUserPreferenceDoubleValue_e.swMaterialPropertyDensity, 0, kgm3);
    }

    public static void Sk(string plane)
    {
        M.ClearSelection2(true);
        bool ok = M.Extension.SelectByID2(plane, "PLANE", 0, 0, 0, false, 0, null, 0);
        if (!ok) P("SELECT PLANE FAIL " + plane);
        SM.InsertSketch(true);
        CurSk = (Sketch)SM.ActiveSketch;
        CurT = (MathTransform)CurSk.ModelToSketchTransform;
    }

    static double[] T(double x, double y, double z)
    {
        MathPoint p = (MathPoint)MU.CreatePoint(new double[] { x / 1000.0, y / 1000.0, z / 1000.0 });
        p = (MathPoint)p.MultiplyTransform(CurT);
        return (double[])p.ArrayData;
    }

    public static void Line(double x1, double y1, double z1, double x2, double y2, double z2)
    {
        double[] a = T(x1, y1, z1), b = T(x2, y2, z2);
        SM.CreateLine(a[0], a[1], 0, b[0], b[1], 0);
    }

    public static void CLine(double x1, double y1, double z1, double x2, double y2, double z2)
    {
        double[] a = T(x1, y1, z1), b = T(x2, y2, z2);
        SM.CreateCenterLine(a[0], a[1], 0, b[0], b[1], 0);
    }

    // closed polygon, flat list of x,y,z triples in model mm
    public static void Poly(params double[] p)
    {
        int n = p.Length / 3;
        for (int i = 0; i < n; i++)
        {
            int j = (i + 1) % n;
            Line(p[3 * i], p[3 * i + 1], p[3 * i + 2], p[3 * j], p[3 * j + 1], p[3 * j + 2]);
        }
    }

    public static void Circle(double cx, double cy, double cz, double r)
    {
        double[] c = T(cx, cy, cz);
        SM.CreateCircleByRadius(c[0], c[1], 0, r / 1000.0);
    }

    // arc by center, start, end (model mm), dir +1 ccw (sketch sense) / -1 cw
    public static void Arc(double cx, double cy, double cz, double x1, double y1, double z1, double x2, double y2, double z2, short dir)
    {
        double[] c = T(cx, cy, cz), a = T(x1, y1, z1), b = T(x2, y2, z2);
        SM.CreateArc(c[0], c[1], 0, a[0], a[1], 0, b[0], b[1], 0, dir);
    }

    // hexagon (flat-to-flat s) centered at model point, in the active sketch plane
    public static void Hex(double cx, double cy, double cz, double s)
    {
        double[] c = T(cx, cy, cz);
        double r = s / 2.0 / Math.Cos(Math.PI / 6) / 1000.0;
        double[] px = new double[6], py = new double[6];
        for (int i = 0; i < 6; i++) { double a = Math.PI / 6 + i * Math.PI / 3; px[i] = c[0] + r * Math.Cos(a); py[i] = c[1] + r * Math.Sin(a); }
        for (int i = 0; i < 6; i++) { int j = (i + 1) % 6; SM.CreateLine(px[i], py[i], 0, px[j], py[j], 0); }
    }

    public static Feature EndSk()
    {
        Feature f = (Feature)CurSk;
        SM.InsertSketch(true);
        M.ClearSelection2(true);
        f.Select2(false, 0);
        return f;
    }

    // extrude the just-closed sketch between normal-coordinates a0..a1 (mm) along the plane normal
    public static Feature Ext(double a0, double a1, bool cut)
    {
        FeatureManager fm = M.FeatureManager;
        double d = (a1 - a0) / 1000.0;
        int t0 = 0; double so = 0; bool flipSo = false;
        if (Math.Abs(a0) > 1e-9) { t0 = 3; so = Math.Abs(a0) / 1000.0; flipSo = a0 < 0; }
        Feature f;
        if (!cut)
            f = (Feature)fm.FeatureExtrusion2(true, false, false, 0, 0, d, 0, false, false, false, false, 0, 0, false, false, false, false, true, true, true, t0, so, flipSo);
        else
            f = (Feature)fm.FeatureCut4(true, false, true, 0, 0, d, 0, false, false, false, false, 0, 0, false, false, false, false, false, true, true, false, false, false, t0, so, flipSo, false);
        if (f == null) P("EXTRUDE FAIL a0=" + a0 + " a1=" + a1 + " cut=" + cut);
        return f;
    }

    public static Feature FeatureManager_Cut(double a0, double a1, bool dirFlip)
    {
        FeatureManager fm = M.FeatureManager;
        double d = (a1 - a0) / 1000.0;
        int t0 = 0; double so = 0; bool flipSo = false;
        if (Math.Abs(a0) > 1e-9) { t0 = 3; so = Math.Abs(a0) / 1000.0; flipSo = a0 < 0; }
        Feature f = (Feature)fm.FeatureCut4(true, false, dirFlip, 0, 0, d, 0, false, false, false, false, 0, 0, false, false, false, false, false, true, true, false, false, false, t0, so, flipSo, false);
        if (f == null) P("CUT FAIL");
        return f;
    }

    public static Feature Rev(bool cut)
    {
        Feature f = (Feature)M.FeatureManager.FeatureRevolve2(true, true, false, cut, false, false, 0, 0, 2 * Math.PI, 0, false, false, 0, 0, 0, 0, 0, true, true, true);
        if (f == null) P("REVOLVE FAIL cut=" + cut);
        return f;
    }

    // revolve profile about the Z axis: list of (r, z) pairs, closed polygon in the XZ half plane
    public static Feature RevZ(bool cut, params double[] rz)
    {
        Sk(TOP);
        CLine(0, 0, -200, 0, 0, 200);
        int n = rz.Length / 2;
        for (int i = 0; i < n; i++)
        {
            int j = (i + 1) % n;
            Line(rz[2 * i], 0, rz[2 * i + 1], rz[2 * j], 0, rz[2 * j + 1]);
        }
        EndSk();
        return Rev(cut);
    }

    public static Feature RingZ(bool cut, double ri, double ro, double z0, double z1)
    {
        return RevZ(cut, ri, z0, ro, z0, ro, z1, ri, z1);
    }

    public static double[] Box()
    {
        double[] b = (double[])((PartDoc)M).GetPartBox(true);
        for (int i = 0; i < 6; i++) b[i] *= 1000;
        return b;
    }

    public static void Report(string name)
    {
        M.ForceRebuild3(false);
        double[] b = Box();
        P("== " + name + " box x[" + b[0].ToString("0.##") + "," + b[3].ToString("0.##") + "] y[" + b[1].ToString("0.##") + "," + b[4].ToString("0.##") + "] z[" + b[2].ToString("0.##") + "," + b[5].ToString("0.##") + "]");
        Mass(M);
        object[] bodies = (object[])((PartDoc)M).GetBodies2((int)swBodyType_e.swSolidBody, true);
        P("  bodies=" + (bodies == null ? 0 : bodies.Length));
        // list failed features
        Feature f = (Feature)M.FirstFeature();
        while (f != null)
        {
            bool w;
            int e = f.GetErrorCode2(out w);
            if (e != 0) P("  FEATURE ERROR " + f.Name + " code=" + e);
            f = (Feature)f.GetNextFeature();
        }
    }

    public static void SavePart(string path)
    {
        int err = 0, warn = 0;
        bool ok = M.Extension.SaveAs(path, 0, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref err, ref warn);
        P("  saved " + Path.GetFileName(path) + " ok=" + ok + " err=" + err);
        App.CloseDoc(M.GetTitle());
    }

    public static void Flush(string file)
    {
        File.WriteAllText(file, Log.ToString(), Encoding.UTF8);
    }
}
