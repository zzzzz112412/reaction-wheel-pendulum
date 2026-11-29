public static class Job
{
    public static string V3 = @"C:\Users\33505\Documents\Codex\2026-05-26\一维动量倒立摆\02_CAD\v3\";

    public static void Run()
    {
        SwH.Connect();
        SldWorks app = SwH.App;
        int iQ = (int)swUserPreferenceIntegerValue_e.swSTLQuality;
        int dDev = (int)swUserPreferenceDoubleValue_e.swSTLDeviation;
        int dAng = (int)swUserPreferenceDoubleValue_e.swSTLAngleTolerance;
        int iUnits = (int)swUserPreferenceIntegerValue_e.swExportStlUnits;
        int tBin = (int)swUserPreferenceToggle_e.swSTLBinaryFormat;
        int q0 = app.GetUserPreferenceIntegerValue(iQ);
        double dev0 = app.GetUserPreferenceDoubleValue(dDev);
        double ang0 = app.GetUserPreferenceDoubleValue(dAng);
        int u0 = app.GetUserPreferenceIntegerValue(iUnits);
        bool bin0 = app.GetUserPreferenceToggle(tBin);
        SwH.P("ORIGINAL STL settings: quality=" + q0 + " deviation=" + dev0 + " m angle=" + ang0 + " rad units=" + u0 + " binary=" + bin0);
        System.IO.File.WriteAllText(@"C:\Users\33505\AppData\Local\Temp\claude\3512b19a772911e6\d7c0974f-517f-49e7-bfd1-f0094a4b0e6a\scratchpad\sw\stl_settings_backup.txt", q0 + " " + dev0 + " " + ang0 + " " + u0 + " " + bin0);
        foreach (string n in System.Enum.GetNames(typeof(swSTLQuality_e))) SwH.P("  enum " + n + "=" + (int)System.Enum.Parse(typeof(swSTLQuality_e), n));
        try
        {
            app.SetUserPreferenceIntegerValue(iQ, (int)swSTLQuality_e.swSTLQuality_Custom);
            app.SetUserPreferenceDoubleValue(dDev, 0.01e-3);
            app.SetUserPreferenceDoubleValue(dAng, 2.0 * System.Math.PI / 180.0);
            app.SetUserPreferenceIntegerValue(iUnits, (int)swLengthUnit_e.swMM);
            SwH.P("SET: quality=" + app.GetUserPreferenceIntegerValue(iQ) + " deviation=" + app.GetUserPreferenceDoubleValue(dDev) + " angle(deg)=" + (app.GetUserPreferenceDoubleValue(dAng) * 180 / System.Math.PI).ToString("0.###") + " units=" + app.GetUserPreferenceIntegerValue(iUnits));
            string outDir = V3 + "STL\\";
            System.IO.Directory.CreateDirectory(outDir);
            string[] parts = { "摆臂_v3", "轴承座_v3_D16.05", "轴承座_v3_D16.20", "磁铁帽_v3", "内圈垫片_v3_T0.8", "内圈垫片_v3_T1.0", "内圈垫片_v3_T1.2", "KP08转接座_v3", "V4托板_v3" };
            foreach (string p in parts)
            {
                ModelDoc2 m = SwH.Open(V3 + p + ".SLDPRT");
                int ae = 0; m = (ModelDoc2)app.ActivateDoc3(m.GetTitle(), false, 0, ref ae);
                int err = 0, warn = 0;
                string f = outDir + p + ".STL";
                bool ok = m.Extension.SaveAs(f, 0, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref err, ref warn);
                long sz = System.IO.File.Exists(f) ? new System.IO.FileInfo(f).Length : -1;
                SwH.P("  " + p + ".STL ok=" + ok + " err=" + err + " size=" + (sz / 1024) + " KB (~" + ((sz - 84) / 50) + " triangles)");
                app.CloseDoc(m.GetTitle());
            }
        }
        finally
        {
            app.SetUserPreferenceIntegerValue(iQ, q0);
            app.SetUserPreferenceDoubleValue(dDev, dev0);
            app.SetUserPreferenceDoubleValue(dAng, ang0);
            app.SetUserPreferenceIntegerValue(iUnits, u0);
            app.SetUserPreferenceToggle(tBin, bin0);
            SwH.P("RESTORED: quality=" + app.GetUserPreferenceIntegerValue(iQ) + " deviation=" + app.GetUserPreferenceDoubleValue(dDev) + " angle=" + app.GetUserPreferenceDoubleValue(dAng) + " units=" + app.GetUserPreferenceIntegerValue(iUnits) + " binary=" + app.GetUserPreferenceToggle(tBin));
        }
    }
}
