public static class Job
{
    public static string V3 = @"C:\Users\33505\Documents\Codex\2026-05-26\一维动量倒立摆\02_CAD\v3\";

    static object[] Interf(AssemblyDoc a, bool coinc)
    {
        InterferenceDetectionMgr idm = a.InterferenceDetectionManager;
        idm.TreatCoincidenceAsInterference = coinc;
        idm.TreatSubAssembliesAsComponents = false;
        idm.IncludeMultibodyPartInterferences = false;
        idm.MakeInterferingPartsTransparent = false;
        idm.CreateFastenersFolder = false;
        idm.IgnoreHiddenBodies = true;
        idm.ShowIgnoredInterferences = false;
        idm.UseTransform = true;
        object[] ints = (object[])idm.GetInterferences();
        System.Collections.Generic.List<object> res = new System.Collections.Generic.List<object>();
        if (ints != null) foreach (object io in ints)
            {
                IInterference itf = (IInterference)io; object[] cs = (object[])itf.Components;
                res.Add(((Component2)cs[0]).Name2 + " x " + ((Component2)cs[1]).Name2 + " " + (itf.Volume * 1e9).ToString("0.###") + "mm3");
            }
        idm.Done();
        return ints == null ? null : res.ToArray();
    }

    public static void Run()
    {
        SwH.Connect();
        SwH.MU = (MathUtility)SwH.App.GetMathUtility();
        ModelDoc2 m = SwH.Open(V3 + "整体_v3.SLDASM");
        int aerr = 0;
        SwH.App.ActivateDoc3(m.GetTitle(), false, 0, ref aerr);
        AssemblyDoc a = (AssemblyDoc)m;
        Component2 sub = null;
        var stat = new System.Collections.Generic.List<Component2>();
        foreach (object o in (object[])a.GetComponents(true))
        {
            Component2 c = (Component2)o;
            if (c.Name2.StartsWith("转动组件")) sub = c; else stat.Add(c);
        }
        var rot = new System.Collections.Generic.List<Component2>();
        foreach (object o in (object[])sub.GetChildren()) rot.Add((Component2)o);

        // 1) validate the interference manager: with coincidence counted, designed contacts must show up
        object[] v = Interf(a, true);
        SwH.P("VALIDATION (coincidence counted as interference): " + (v == null ? "NULL - manager not working" : v.Length + " hits"));
        if (v != null) foreach (object s in v) SwH.P("   " + s);

        var minD = new System.Collections.Generic.Dictionary<string, double>();
        var minA = new System.Collections.Generic.Dictionary<string, int>();
        int bad = 0;
        System.DateTime t0 = System.DateTime.Now;
        for (int deg = -180; deg <= 180; deg += 10)
        {
            double t = deg * System.Math.PI / 180;
            double c0 = System.Math.Cos(t), s0 = System.Math.Sin(t);
            double[] arr = { c0, s0, 0, -s0, c0, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0 };
            sub.Transform2 = (MathTransform)SwH.MU.CreateTransform(arr);
            m.EditRebuild3();
            double[] ab = (double[])((Component2)rot[8]).GetBox(false, false); // arm
            object[] iv = Interf(a, false);
            int rs = 0;
            string ivs = "";
            if (iv != null) foreach (object s in iv) { string ss = (string)s; bool r1 = ss.StartsWith("转动组件"); bool r2 = ss.Contains(" x 转动组件"); if (r1 != r2) rs++; ivs += " [" + ss + "]"; }
            double dmin = 1e9; string pmin = "";
            foreach (Component2 r in rot)
                foreach (Component2 c in stat)
                {
                    object p1, p2;
                    double d = m.ClosestDistance(r, c, out p1, out p2) * 1000;
                    string key = r.Name2.Substring(r.Name2.IndexOf('/') + 1) + "  ↔  " + c.Name2;
                    if (!minD.ContainsKey(key) || d < minD[key]) { minD[key] = d; minA[key] = deg; }
                    if (d < dmin) { dmin = d; pmin = key; }
                }
            if (dmin < 0.2 || rs > 0) bad++;
            SwH.P("θ=" + deg.ToString().PadLeft(4) + "  arm box x[" + SwH.F(ab[0] / 1000 * 1000) + "..] interf(rot-static)=" + (iv == null ? "NULL" : rs.ToString()) + "  closest=" + dmin.ToString("0.00") + " mm (" + pmin + ")" + ivs);
        }
        SwH.P("angles with clearance<0.2 mm or interference: " + bad + "   elapsed " + (System.DateTime.Now - t0).TotalSeconds.ToString("0") + " s");
        SwH.P("Minimum clearance per pair over the sweep (pairs under 40 mm):");
        var keys = new System.Collections.Generic.List<string>(minD.Keys);
        keys.Sort((x, y) => minD[x].CompareTo(minD[y]));
        foreach (string k in keys) if (minD[k] < 40) SwH.P("  " + minD[k].ToString("0.00").PadLeft(7) + " mm @ " + minA[k].ToString().PadLeft(4) + "°   " + k);
        double[] id = { 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0 };
        sub.Transform2 = (MathTransform)SwH.MU.CreateTransform(id);
        m.EditRebuild3();
        int err = 0, warn = 0;
        m.Save3(1, ref err, ref warn);
        SwH.P("saved err=" + err);
    }
}
