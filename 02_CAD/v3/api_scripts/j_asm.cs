public static class Job
{
    public static string V3 = @"C:\Users\33505\Documents\Codex\2026-05-26\一维动量倒立摆\02_CAD\v3\";
    public static string V2 = @"C:\Users\33505\Documents\Codex\2026-05-26\一维动量倒立摆\02_CAD\v2\";

    static double[] Tr(double[] r, double x, double y, double z)
    {
        double[] a = new double[16];
        for (int i = 0; i < 9; i++) a[i] = r[i];
        a[9] = x / 1000; a[10] = y / 1000; a[11] = z / 1000; a[12] = 1;
        return a;
    }
    static double[] I3 = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };

    static Component2 Add(AssemblyDoc a, string path, double[] t)
    {
        SwH.Open(path);
        Component2 c = (Component2)a.AddComponent5(path, 0, "", false, "", 0, 0, 0);
        if (c == null) { SwH.P("ADD FAIL " + path); return null; }
        MathTransform mt = (MathTransform)SwH.MU.CreateTransform(t);
        c.Transform2 = mt;
        return c;
    }

    static string Bx(Component2 c)
    {
        double[] b = (double[])c.GetBox(false, false);
        return "x[" + SwH.F(b[0]) + "," + SwH.F(b[3]) + "] y[" + SwH.F(b[1]) + "," + SwH.F(b[4]) + "] z[" + SwH.F(b[2]) + "," + SwH.F(b[5]) + "]";
    }

    static ModelDoc2 NewAsm()
    {
        string tpl = SwH.App.GetUserPreferenceStringValue((int)swUserPreferenceStringValue_e.swDefaultTemplateAssembly);
        return (ModelDoc2)SwH.App.NewDocument(tpl, 0, 0, 0);
    }

    static void Save(ModelDoc2 m, string path)
    {
        int err = 0, warn = 0;
        bool ok = m.Extension.SaveAs(path, 0, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref err, ref warn);
        SwH.P("  saved " + System.IO.Path.GetFileName(path) + " ok=" + ok + " err=" + err + " warn=" + warn);
    }

    public static void Run()
    {
        SwH.Connect();
        SwH.MU = (MathUtility)SwH.App.GetMathUtility();

        // ---------- rotating sub-assembly ----------
        ModelDoc2 sm = NewAsm();
        AssemblyDoc sa = (AssemblyDoc)sm;
        // motor envelope: part Y -> global +Z, part Z -> global -Y ; rows = images of part axes
        double[] Rmot = { 1, 0, 0, 0, 0, 1, 0, -1, 0 };
        // flywheel: part Y -> global -Z, part Z -> global +Y
        double[] Rfw = { 1, 0, 0, 0, 0, -1, 0, 1, 0 };
        List<Component2> rot = new List<Component2>();
        rot.Add(Add(sa, V3 + "转轴_D8x65.SLDPRT", Tr(I3, 0, 0, 0)));
        rot.Add(Add(sa, V3 + "688ZZ_内圈.SLDPRT", Tr(I3, 0, 0, -3)));
        rot.Add(Add(sa, V3 + "688ZZ_内圈.SLDPRT", Tr(I3, 0, 0, -33)));
        rot.Add(Add(sa, V3 + "内圈垫片_v3_T1.0.SLDPRT", Tr(I3, 0, 0, -36)));
        rot.Add(Add(sa, V3 + "波形垫圈_8.SLDPRT", Tr(I3, 0, 0, -36.75)));
        rot.Add(Add(sa, V3 + "夹紧轴环_8x18x9.SLDPRT", Tr(I3, 0, 0, -41.5)));
        rot.Add(Add(sa, V3 + "磁铁帽_v3.SLDPRT", Tr(I3, 0, 0, 0)));
        rot.Add(Add(sa, V3 + "磁铁_D6x2.5.SLDPRT", Tr(I3, 0, 0, 0)));
        rot.Add(Add(sa, V3 + "摆臂_v3.SLDPRT", Tr(I3, 0, 0, 0)));
        rot.Add(Add(sa, V3 + "AS5600板包络.SLDPRT", Tr(I3, 0, 120, 1)));
        rot.Add(Add(sa, V2 + "2208电机包络.SLDPRT", Tr(Rmot, 0, 120, 8)));
        rot.Add(Add(sa, V2 + "飞轮_v2.SLDPRT", Tr(Rfw, 0, 120, 38)));
        sm.ForceRebuild3(false);
        foreach (Component2 c in rot) { if (c != null) SwH.P("  rot " + c.Name2 + " " + Bx(c)); }
        // fix every part inside the sub-assembly
        sm.ClearSelection2(true);
        foreach (Component2 c in rot) c.Select4(true, null, false);
        sa.FixComponent();
        Save(sm, V3 + "转动组件_v3.SLDASM");

        // ---------- top assembly ----------
        ModelDoc2 tm = NewAsm();
        AssemblyDoc ta = (AssemblyDoc)tm;
        List<Component2> stat = new List<Component2>();
        stat.Add(Add(ta, V3 + "轴承座_v3_D16.05.SLDPRT", Tr(I3, 0, 0, 0)));
        stat.Add(Add(ta, V3 + "688ZZ_外圈.SLDPRT", Tr(I3, 0, 0, -3)));
        stat.Add(Add(ta, V3 + "688ZZ_外圈.SLDPRT", Tr(I3, 0, 0, -33)));
        stat.Add(Add(ta, V3 + "AS5600板包络.SLDPRT", Tr(I3, 0, 0, -58.5)));
        stat.Add(Add(ta, V3 + "2020型材_300.SLDPRT", Tr(I3, 0, 0, 0)));
        stat.Add(Add(ta, V3 + "V4托板_v3.SLDPRT", Tr(I3, 0, 0, 0)));
        stat.Add(Add(ta, V3 + "V4板包络.SLDPRT", Tr(I3, 0, 0, 0)));
        stat.Add(Add(ta, V3 + "G字夹包络.SLDPRT", Tr(I3, -130, 0, 0)));
        stat.Add(Add(ta, V3 + "G字夹包络.SLDPRT", Tr(I3, 130, 0, 0)));
        stat.Add(Add(ta, V3 + "桌面_参考.SLDPRT", Tr(I3, 0, 0, 0)));
        tm.ClearSelection2(true);
        foreach (Component2 c in stat) c.Select4(true, null, false);
        ta.FixComponent();
        Component2 sub = Add(ta, V3 + "转动组件_v3.SLDASM", Tr(I3, 0, 0, 0));
        tm.ForceRebuild3(false);
        foreach (Component2 c in stat) SwH.P("  stat " + c.Name2 + " " + Bx(c));
        SwH.P("  sub " + sub.Name2 + " " + Bx(sub));

        // mates: sub front plane // top front plane, origins coincident -> only rotation about Z left
        string topName = tm.GetTitle().Replace(".SLDASM", "");
        tm.ClearSelection2(true);
        bool s1 = tm.Extension.SelectByID2("前视基准面@" + sub.Name2 + "@" + topName, "PLANE", 0, 0, 0, false, 1, null, 0);
        bool s2 = tm.Extension.SelectByID2("前视基准面", "PLANE", 0, 0, 0, true, 1, null, 0);
        int me;
        object mate1 = ta.AddMate5(0, 0, false, 0, 0, 0, 0, 0, 0, 0, 0, false, false, 0, out me);
        SwH.P("  mate plane sel=" + s1 + "," + s2 + " ok=" + (mate1 != null) + " err=" + me);
        tm.ClearSelection2(true);
        bool s3 = tm.Extension.SelectByID2("Point1@原点@" + sub.Name2 + "@" + topName, "EXTSKETCHPOINT", 0, 0, 0, false, 1, null, 0);
        bool s4 = tm.Extension.SelectByID2("Point1@原点", "EXTSKETCHPOINT", 0, 0, 0, true, 1, null, 0);
        object mate2 = ta.AddMate5(0, 0, false, 0, 0, 0, 0, 0, 0, 0, 0, false, false, 0, out me);
        SwH.P("  mate origin sel=" + s3 + "," + s4 + " ok=" + (mate2 != null) + " err=" + me);
        tm.ClearSelection2(true);
        tm.ForceRebuild3(false);
        SwH.P("  sub after mates " + Bx(sub));
        Save(tm, V3 + "整体_v3.SLDASM");
    }
}
