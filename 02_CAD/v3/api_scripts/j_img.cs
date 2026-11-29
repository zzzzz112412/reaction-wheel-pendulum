public static class Job
{
    public static string V3 = @"C:\Users\33505\Documents\Codex\2026-05-26\一维动量倒立摆\02_CAD\v3\";
    public static void Run()
    {
        SwH.Connect();
        ModelDoc2 m = SwH.Open(V3 + "整体_v3.SLDASM");
        int ae = 0; m = (ModelDoc2)SwH.App.ActivateDoc3(m.GetTitle(), false, 0, ref ae);
        AssemblyDoc a = (AssemblyDoc)m;
        foreach (object o in (object[])a.GetComponents(true))
        {
            Component2 c = (Component2)o;
            if (c.Name2.StartsWith("桌面")) c.Visible = 0;
        }
        int[] views = { 7, 8, 9 };
        string[] names = { "整体_v3_预览_等轴测.png", "整体_v3_预览_三轴测.png", "整体_v3_预览_二轴测.png" };
        for (int i = 0; i < views.Length; i++)
        {
            m.ShowNamedView2("", views[i]);
            m.ViewZoomtofit2();
            int e = 0, w = 0;
            bool ok = m.Extension.SaveAs(V3 + names[i], 0, 1, null, ref e, ref w);
            SwH.P(names[i] + " ok=" + ok);
        }
        System.IO.File.Delete(V3 + "整体_v3_预览.png");
        SwH.App.CloseDoc(m.GetTitle()); // close without saving the hidden state
    }
}
