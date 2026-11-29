public static class Job
{
    public static string V3 = @"C:\Users\33505\Documents\Codex\2026-05-26\一维动量倒立摆\02_CAD\v3\";

    static void TrimRing(string file, double ri, double ro, double z0, double z1, string tag)
    {
        ModelDoc2 m = SwH.Open(V3 + file);
        int ae = 0; m = (ModelDoc2)SwH.App.ActivateDoc3(m.GetTitle(), false, 0, ref ae);
        SwH.M = m; SwH.SM = m.SketchManager; SwH.SM.AddToDB = true; SwH.SM.DisplayWhenAdded = false;
        // only add once
        bool has = false;
        Feature f = (Feature)m.FirstFeature();
        while (f != null) { if (f.Name == tag) has = true; f = (Feature)f.GetNextFeature(); }
        if (!has)
        {
            Feature nf = SwH.RingZ(true, ri, ro, z0, z1);
            if (nf != null) nf.Name = tag;
        }
        SwH.Report(file + " after trim");
        int err = 0, warn = 0;
        m.Save3(1, ref err, ref warn);
        SwH.P("  saved err=" + err);
        SwH.App.CloseDoc(m.GetTitle());
    }

    public static void Run()
    {
        SwH.Connect();
        SwH.MU = (MathUtility)SwH.App.GetMathUtility();
        TrimRing("摆臂_v3.SLDPRT", 4.9, 5.4, -0.7, 0.0, "凸台改Ø9.8");
        foreach (string t in new string[] { "0.8", "1.0", "1.2" })
            TrimRing("内圈垫片_v3_T" + t + ".SLDPRT", 4.9, 5.4, -1, 1, "外径改Ø9.8");

        ModelDoc2 m = SwH.Open(V3 + "整体_v3.SLDASM");
        int aerr = 0; SwH.App.ActivateDoc3(m.GetTitle(), false, 0, ref aerr);
        m.ForceRebuild3(false);
        AssemblyDoc a = (AssemblyDoc)m;
        Component2 sub = null;
        var stat = new System.Collections.Generic.List<Component2>();
        foreach (object o in (object[])a.GetComponents(true)) { Component2 c = (Component2)o; if (c.Name2.StartsWith("转动组件")) sub = c; else stat.Add(c); }
        var rot = new System.Collections.Generic.List<Component2>();
        foreach (object o in (object[])sub.GetChildren()) rot.Add((Component2)o);

        // --- validation of ClosestDistance on contact pairs (expect 0) and re-check of trimmed parts ---
        System.Func<string, Component2> F = delegate (string n)
        {
            foreach (Component2 c in rot) if (c.Name2.Contains(n)) return c;
            foreach (Component2 c in stat) if (c.Name2.Contains(n)) return c;
            return null;
        };
        object p1, p2;
        SwH.P("CHECK contact pairs (should be 0):");
        SwH.P("  2020型材 ↔ 桌面 = " + (m.ClosestDistance(F("2020型材"), F("桌面"), out p1, out p2) * 1000).ToString("0.###"));
        SwH.P("  G字夹-1 ↔ 2020型材 = " + (m.ClosestDistance(F("G字夹包络-1"), F("2020型材"), out p1, out p2) * 1000).ToString("0.###"));
        SwH.P("  转轴 ↔ 夹紧轴环 = " + (m.ClosestDistance(F("转轴"), F("夹紧轴环"), out p1, out p2) * 1000).ToString("0.###"));
        SwH.P("  飞轮 ↔ 电机包络 = " + (m.ClosestDistance(F("飞轮"), F("2208电机包络"), out p1, out p2) * 1000).ToString("0.###"));
        SwH.P("  轴承座 ↔ 2020型材 = " + (m.ClosestDistance(F("轴承座"), F("2020型材"), out p1, out p2) * 1000).ToString("0.###"));
        SwH.P("AFTER TRIM:");
        SwH.P("  摆臂 ↔ 688ZZ_外圈-1 = " + (m.ClosestDistance(F("摆臂"), F("688ZZ_外圈-1"), out p1, out p2) * 1000).ToString("0.###"));
        SwH.P("  内圈垫片 ↔ 688ZZ_外圈-2 = " + (m.ClosestDistance(F("内圈垫片"), F("688ZZ_外圈-2"), out p1, out p2) * 1000).ToString("0.###"));
        SwH.P("  摆臂 ↔ 688ZZ_内圈-1 = " + (m.ClosestDistance(F("摆臂"), F("688ZZ_内圈-1"), out p1, out p2) * 1000).ToString("0.###"));

        // --- mass properties of the rotating group, densities / overrides ---
        double M = 0, Mx = 0, My = 0, Mz = 0, Jz = 0;
        SwH.P("ROTATING GROUP (upright, global frame, mm / g):");
        SwH.P("  part | mass g | CoM x y z | Izz_cm kg m2 | Iyy_part kg m2");
        foreach (Component2 c in rot)
        {
            ModelDoc2 pm = (ModelDoc2)c.GetModelDoc2();
            MassProperty mp = (MassProperty)pm.Extension.CreateMassProperty();
            double mass = mp.Mass;
            double[] com = (double[])mp.CenterOfMass;
            double[] It = (double[])mp.GetMomentOfInertia(0);
            string fn = System.IO.Path.GetFileName(c.GetPathName());
            double scale = 1;
            if (fn.StartsWith("2208电机包络")) scale = 0.040 / mass;
            if (fn.StartsWith("飞轮_v2")) scale = 1.2;
            if (fn.StartsWith("AS5600板包络")) scale = 0.003 / mass;
            mass *= scale;
            for (int i = 0; i < 9; i++) It[i] *= scale;
            double[] arr = (double[])c.Transform2.ArrayData;
            // global = p * R + T with rows of R = images of part axes
            double gx = com[0] * arr[0] + com[1] * arr[3] + com[2] * arr[6] + arr[9];
            double gy = com[0] * arr[1] + com[1] * arr[4] + com[2] * arr[7] + arr[10];
            double gz = com[0] * arr[2] + com[1] * arr[5] + com[2] * arr[8] + arr[11];
            // Izz in global = e_z^T (Rc I Rc^T) e_z, Rc columns = images: global z component of part axis j is arr[3j+2]
            double izz = 0;
            for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) izz += arr[3 * i + 2] * It[3 * i + j] * arr[3 * j + 2];
            M += mass; Mx += mass * gx; My += mass * gy; Mz += mass * gz;
            Jz += izz + mass * (gx * gx + gy * gy);
            SwH.P("  " + c.Name2.Substring(c.Name2.IndexOf('/') + 1) + " | " + (mass * 1000).ToString("0.00") + " | " + (gx * 1000).ToString("0.0") + " " + (gy * 1000).ToString("0.0") + " " + (gz * 1000).ToString("0.0") + " | " + izz.ToString("E3") + " | " + It[4].ToString("E3"));
        }
        // point masses (A): screws, cable
        double[,] pts = {
            { 0.004, 0, 120, -2 },   // 4 x M3x12 motor screws
            { 0.0006, 0, 120, 37 },  // 3 x M2 flywheel screws
            { 0.0013, 0, -14, 7 },   // M3x12 + nut, arm clamp
            { 0.004, 0, 60, 6 } };   // cables tied to the arm (A)
        string[] pn = { "电机 M3x12 x4", "飞轮 M2 x3", "臂夹紧 M3+螺母", "臂上的线 (A)" };
        for (int k = 0; k < 4; k++)
        {
            double mass = pts[k, 0], gx = pts[k, 1] / 1000, gy = pts[k, 2] / 1000, gz = pts[k, 3] / 1000;
            M += mass; Mx += mass * gx; My += mass * gy; Mz += mass * gz; Jz += mass * (gx * gx + gy * gy);
            SwH.P("  " + pn[k] + " | " + (mass * 1000).ToString("0.00") + " | " + (gx * 1000).ToString("0.0") + " " + (gy * 1000).ToString("0.0") + " " + (gz * 1000).ToString("0.0") + " | point");
        }
        double cx = Mx / M, cy = My / M, cz = Mz / M;
        SwH.P(string.Format("TOTAL rotating m = {0:0.0} g, CoM = ({1:0.00}, {2:0.00}, {3:0.00}) mm", M * 1000, cx * 1000, cy * 1000, cz * 1000));
        SwH.P(string.Format("  m*l = {0:0.000} kg mm ; mgl = {1:0.0000} N m/rad ; J_p(about pivot, incl. wheel as body) = {2:E4} kg m2", M * cy * 1000, M * 9.81 * cy, Jz));
        double W = M * 9.81, z1 = -0.003, z2 = -0.033;
        double R1 = W * (cz - z2) / (z1 - z2), R2 = W - R1;
        SwH.P(string.Format("  bearing loads (static, gravity only): outer (Z=-3) {0:0.000} N, inner (Z=-33) {1:0.000} N ; tilt moment about bearing mid-plane (Z=-18) = {2:0.0000} N m ; CoM to mid-plane = {3:0.0} mm", R1, R2, W * (cz + 0.018), (cz + 0.018) * 1000));
        m.SetSaveFlag();
        int e2 = 0, w2 = 0;
        m.Save3(1, ref e2, ref w2);
        // preview image
        m.ShowNamedView2("", 7);
        m.ViewZoomtofit2();
        int e3 = 0, w3 = 0;
        bool img = m.Extension.SaveAs(V3 + "整体_v3_预览.png", 0, 1, null, ref e3, ref w3);
        SwH.P("preview png ok=" + img + " err=" + e3);
    }
}
