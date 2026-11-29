// V3 part builder. Global frame: Z = shaft axis (+Z toward arm/motor), Y up, X along the table edge.
// Origin on the shaft axis at the arm hub inner face. Units mm.
public static class Job
{
    public static string OUT = @"C:\Users\33505\Documents\Codex\2026-05-26\一维动量倒立摆\02_CAD\v3\";

    // ---- shared dimensions ----
    const double HC = 23;          // shaft axis height above profile top
    const double YP = -HC;         // profile top
    const double PZF = -32, PZB = -52;   // profile front / back face (front face = table edge)
    const double ZB1 = -3, ZB2 = -33;    // bearing centres (span 30)
    const double RPZ0 = -58.5, RPZ1 = -54.5; // AS5600 rear plate

    static void Shaft()
    {
        SwH.NewPart(); SwH.SetDensity(7850);
        // Ø8 x 65, Z -52..13, 0.5 chamfers
        SwH.RevZ(false, 0, -52, 3.5, -52, 4, -51.5, 4, 12.5, 3.5, 13, 0, 13);
        SwH.Report("转轴_D8x65"); SwH.SavePart(OUT + "转轴_D8x65.SLDPRT");
    }

    static void BearingRings()
    {
        // 688ZZ 8x16x5 split into rotating inner ring and static outer ring (with shields), centred at Z=0
        SwH.NewPart(); SwH.SetDensity(7850);
        SwH.RingZ(false, 4, 5.3, -2.5, 2.5);
        SwH.Report("688ZZ_内圈"); SwH.SavePart(OUT + "688ZZ_内圈.SLDPRT");
        SwH.NewPart(); SwH.SetDensity(7850);
        SwH.RingZ(false, 5.5, 8, -2.5, 2.5);
        SwH.Report("688ZZ_外圈"); SwH.SavePart(OUT + "688ZZ_外圈.SLDPRT");
    }

    static void Collar()
    {
        // Ø8 split clamp collar 8x18x9 (bought), centred at Z=0, slit on +Y
        SwH.NewPart(); SwH.SetDensity(7850);
        SwH.RingZ(false, 4, 9, -4.5, 4.5);
        SwH.Sk(SwH.FRONT); SwH.Poly(-0.5, 3.5, 0, 0.5, 3.5, 0, 0.5, 9.5, 0, -0.5, 9.5, 0); SwH.EndSk();
        SwH.Ext(-5, 5, true);
        SwH.Report("夹紧轴环_8x18x9"); SwH.SavePart(OUT + "夹紧轴环_8x18x9.SLDPRT");
    }

    static void Washers()
    {
        SwH.NewPart(); SwH.SetDensity(7850);
        SwH.RingZ(false, 4.1, 6, -0.25, 0.25);
        SwH.Report("波形垫圈_8"); SwH.SavePart(OUT + "波形垫圈_8.SLDPRT");
        foreach (double t in new double[] { 0.8, 1.0, 1.2 })
        {
            SwH.NewPart(); SwH.SetDensity(1200);
            SwH.RingZ(false, 4.1, 4.9, -t / 2, t / 2);
            string n = "内圈垫片_v3_T" + t.ToString("0.0");
            SwH.Report(n); SwH.SavePart(OUT + n + ".SLDPRT");
        }
    }

    static void Cap()
    {
        // magnet cap on the inner shaft end: Z -55.5..-46.5, Ø14; Ø8.05 bore to Z=-52; Ø6.1 x 2.6 magnet pocket
        SwH.NewPart(); SwH.SetDensity(1200);
        SwH.RevZ(false, 3.05, -52.9, 3.05, -55.5, 7, -55.5, 7, -46.5, 4.525, -46.5, 4.025, -47.0, 4.025, -52, 0, -52, 0, -52.9);
        // radial air vent Ø1.2 at Z=-51 along Y
        SwH.Sk(SwH.TOP); SwH.Circle(0, 0, -51.0, 0.6); SwH.EndSk();
        SwH.Ext(0, 8, true);
        SwH.Report("磁铁帽_v3"); SwH.SavePart(OUT + "磁铁帽_v3.SLDPRT");
        // magnet Ø6 x 2.5, Z -55.4..-52.9
        SwH.NewPart(); SwH.SetDensity(7500);
        SwH.RevZ(false, 0, -55.4, 3, -55.4, 3, -52.9, 0, -52.9);
        SwH.Report("磁铁_D6x2.5"); SwH.SavePart(OUT + "磁铁_D6x2.5.SLDPRT");
    }

    static void Arm()
    {
        SwH.NewPart(); SwH.SetDensity(1200);
        double L = 120;
        // hub Ø22, Z 0..14
        SwH.Sk(SwH.FRONT); SwH.Circle(0, 0, 0, 11); SwH.EndSk(); SwH.Ext(0, 14, false);
        // clamp lugs (tail, -Y)
        SwH.Sk(SwH.FRONT); SwH.Poly(-8, -20, 0, 8, -20, 0, 8, -6, 0, -8, -6, 0); SwH.EndSk(); SwH.Ext(0, 14, false);
        // beam 16 wide, Z 0..8
        SwH.Sk(SwH.FRONT); SwH.Poly(-8, 5, 0, 8, 5, 0, 8, L - 10, 0, -8, L - 10, 0); SwH.EndSk(); SwH.Ext(0, 8, false);
        // tip disk R21, Z -1..8
        SwH.Sk(SwH.FRONT); SwH.Circle(0, L, 0, 21); SwH.EndSk(); SwH.Ext(-1, 8, false);
        // boss on the inner face, touches only the 688 inner ring: Ø8.1/Ø9.8 x 0.5
        SwH.Sk(SwH.FRONT); SwH.Circle(0, 0, 0, 4.9); SwH.EndSk(); SwH.Ext(-0.5, 0, false);
        // shaft bore Ø8.1 (clamped), through
        SwH.Sk(SwH.FRONT); SwH.Circle(0, 0, 0, 4.05); SwH.EndSk(); SwH.Ext(-1, 15, true);
        // clamp slit 1.0 wide toward the tail
        SwH.Sk(SwH.FRONT); SwH.Poly(-0.5, -21, 0, 0.5, -21, 0, 0.5, -3, 0, -0.5, -3, 0); SwH.EndSk(); SwH.Ext(-1, 15, true);
        // clamp screw M3 along X at y=-14, z=7: Ø3.4 through, Ø6.2 counterbore on +X, M3 nut trap on -X
        SwH.Sk(SwH.RIGHT); SwH.Circle(0, -14, 7, 1.7); SwH.EndSk(); SwH.Ext(-9, 9, true);
        SwH.Sk(SwH.RIGHT); SwH.Circle(0, -14, 7, 3.1); SwH.EndSk(); SwH.Ext(5, 9, true);
        SwH.Sk(SwH.RIGHT); SwH.Hex(0, -14, 7, 5.7); SwH.EndSk(); SwH.Ext(-9, -5.4, true);
        // cable channel on the outer face (U section), y 16..96, x +-4.5, z 3..8
        SwH.Sk(SwH.FRONT); SwH.Poly(-4.5, 16, 0, 4.5, 16, 0, 4.5, 96, 0, -4.5, 96, 0); SwH.EndSk(); SwH.Ext(3, 9, true);
        // zip-tie slot pairs in the channel floor at y=30 and y=80
        foreach (double yt in new double[] { 30, 80 })
        {
            SwH.Sk(SwH.FRONT);
            SwH.Poly(-4.0, yt - 0.9, 0, -1.5, yt - 0.9, 0, -1.5, yt + 0.9, 0, -4.0, yt + 0.9, 0);
            SwH.Poly(1.5, yt - 0.9, 0, 4.0, yt - 0.9, 0, 4.0, yt + 0.9, 0, 1.5, yt + 0.9, 0);
            SwH.EndSk(); SwH.Ext(-1, 9, true);
        }
        // motor end: centre hole Ø12, 4 x Ø3.4 (19 along Y, 16 along X)
        SwH.Sk(SwH.FRONT);
        SwH.Circle(0, L, 0, 6);
        SwH.Circle(0, L + 9.5, 0, 1.7); SwH.Circle(0, L - 9.5, 0, 1.7);
        SwH.Circle(8, L, 0, 1.7); SwH.Circle(-8, L, 0, 1.7);
        SwH.EndSk(); SwH.Ext(-2, 9, true);
        // AS5600 board recess on the inner face Ø36.5 x 2 (floor at Z=1) + connector notches both sides
        SwH.Sk(SwH.FRONT); SwH.Circle(0, L, 0, 18.25); SwH.EndSk(); SwH.Ext(-2, 1, true);
        SwH.Sk(SwH.FRONT);
        SwH.Poly(14, L - 7, 0, 22, L - 7, 0, 22, L + 7, 0, 14, L + 7, 0);
        SwH.Poly(-22, L - 7, 0, -14, L - 7, 0, -14, L + 7, 0, -22, L + 7, 0);
        SwH.EndSk(); SwH.Ext(-2, 1, true);
        SwH.Report("摆臂_v3"); SwH.SavePart(OUT + "摆臂_v3.SLDPRT");
    }

    static void Saddle(double halfW, double flangeHalfW, bool topBoltsAtX, double topBoltX, double topBoltZ)
    {
        // legs: front Z -31.85..-26.85, back Z -57.15..-52.15, y -38..-23, x +-halfW
        SwH.Sk(SwH.FRONT); SwH.Poly(-halfW, -38, 0, halfW, -38, 0, halfW, YP, 0, -halfW, YP, 0); SwH.EndSk(); SwH.Ext(-31.85, -26.85, false);
        SwH.Sk(SwH.FRONT); SwH.Poly(-halfW, -38, 0, halfW, -38, 0, halfW, YP, 0, -halfW, YP, 0); SwH.EndSk(); SwH.Ext(-57.15, -52.15, false);
        // leg bolts M5 along Z at (0,-33): Ø5.5
        SwH.Sk(SwH.FRONT); SwH.Circle(0, -33, 0, 2.75); SwH.EndSk(); SwH.Ext(-58, -26, true);
        if (flangeHalfW > 0)
        {
            SwH.Sk(SwH.FRONT); SwH.Poly(-flangeHalfW, YP, 0, flangeHalfW, YP, 0, flangeHalfW, YP + 6, 0, -flangeHalfW, YP + 6, 0); SwH.EndSk(); SwH.Ext(-52.15, -31.85, false);
        }
        if (topBoltsAtX)
        {
            // vertical M5 holes into the top slot, Ø5.5, with Ø10 counterbore from the top of the flange
            SwH.Sk(SwH.TOP); SwH.Circle(topBoltX, 0, topBoltZ, 2.75); SwH.Circle(-topBoltX, 0, topBoltZ, 2.75); SwH.EndSk(); SwH.Ext(YP - 1, YP + 40, true);
        }
    }

    static void RearPlate()
    {
        // AS5600 rear plate Z -58.5..-54.5, x +-20, y -23..20; Ø18 window; 4 x Ø2.5 (M3 self-tap) on R15 at 45 deg
        SwH.Sk(SwH.FRONT); SwH.Poly(-20, YP, 0, 20, YP, 0, 20, 20, 0, -20, 20, 0); SwH.EndSk(); SwH.Ext(RPZ0, RPZ1, false);
        SwH.Sk(SwH.FRONT);
        SwH.Circle(0, 0, 0, 9);
        double a = 15 / System.Math.Sqrt(2);
        SwH.Circle(a, a, 0, 1.25); SwH.Circle(-a, a, 0, 1.25); SwH.Circle(a, -a, 0, 1.25); SwH.Circle(-a, -a, 0, 1.25);
        SwH.EndSk(); SwH.Ext(RPZ0 - 1, RPZ1 + 1, true);
    }

    static void Seat(double boreD, int marks)
    {
        SwH.NewPart(); SwH.SetDensity(1200);
        double Rb = boreD / 2;
        // bearing block: x+-15, y -23..0 + R15 arch, Z -35..-1
        SwH.Sk(SwH.FRONT);
        SwH.Line(-15, YP, 0, 15, YP, 0); SwH.Line(15, YP, 0, 15, 0, 0);
        SwH.Arc(0, 0, 0, 15, 0, 0, -15, 0, 0, 1);
        SwH.Line(-15, 0, 0, -15, YP, 0);
        SwH.EndSk(); SwH.Ext(-35, -1, false);
        // open-top cavity section (collar + magnet cap), Z -54.5..-35
        SwH.Sk(SwH.FRONT); SwH.Poly(-15, YP, 0, 15, YP, 0, 15, 0, 0, 12, 0, 0, 12, -12, 0, -12, -12, 0, -12, 0, 0, -15, 0, 0); SwH.EndSk();
        SwH.Ext(RPZ1, -35, false);
        RearPlate();
        Saddle(15, 26, true, 21, -42);
        // bearing bores: two 688 pockets 4.5 deep with shoulders, Ø12 between, 0.5 entry chamfers
        SwH.RevZ(true, 0, -36, Rb + 0.5, -36, Rb + 0.5, -35, Rb, -34.5, Rb, -30.5, 6, -30.5, 6, -5.5, Rb, -5.5, Rb, -1.5, Rb + 0.5, -1, Rb + 0.5, 0, 0, 0);
        // lightening pocket under the cantilever, open to the bottom
        SwH.Sk(SwH.FRONT); SwH.Poly(-10, YP - 1, 0, 10, YP - 1, 0, 10, -11, 0, -10, -11, 0); SwH.EndSk(); SwH.Ext(-26, -8, true);
        // grade marks: notches on the rear plate top edge
        for (int k = 0; k < marks; k++)
        {
            double x0 = 12 + 3 * k;
            SwH.Sk(SwH.FRONT); SwH.Poly(x0, 18.5, 0, x0 + 1.5, 18.5, 0, x0 + 1.5, 21, 0, x0, 21, 0); SwH.EndSk(); SwH.Ext(RPZ0 - 1, RPZ1 + 1, true);
        }
        string n = "轴承座_v3_D" + boreD.ToString("0.00");
        SwH.Report(n); SwH.SavePart(OUT + n + ".SLDPRT");
    }

    static void KP08Adapter()
    {
        SwH.NewPart(); SwH.SetDensity(1200);
        // flat plate y -23..-15 (KP08 centre height 15 -> shaft at y=0), x +-32, Z -58.5..-1
        SwH.Sk(SwH.FRONT); SwH.Poly(-32, YP, 0, 32, YP, 0, 32, -15, 0, -32, -15, 0); SwH.EndSk(); SwH.Ext(RPZ0, -1, false);
        RearPlate();
        Saddle(15, 0, true, 27, -44);
        // KP08 bolt holes M4 Ø4.5 at x=+-21, Z=-7.5 (outer) and Z=-33 (inner), M4 nut traps (7.2 AF x 3.2) underneath
        SwH.Sk(SwH.TOP);
        foreach (double z in new double[] { -7.5, -33 }) { SwH.Circle(21, 0, z, 2.25); SwH.Circle(-21, 0, z, 2.25); }
        SwH.EndSk(); SwH.Ext(YP - 1, -14, true);
        SwH.Sk(SwH.TOP);
        foreach (double z in new double[] { -7.5, -33 }) { SwH.Hex(21, 0, z, 7.2); SwH.Hex(-21, 0, z, 7.2); }
        SwH.EndSk(); SwH.Ext(YP - 1, YP + 3.2, true);
        // counterbores for the two top M5 bolts (head Ø8.5 sits on the plate top) - plate is thin enough, no counterbore
        SwH.Report("KP08转接座_v3"); SwH.SavePart(OUT + "KP08转接座_v3.SLDPRT");
    }

    static void V4Tray()
    {
        SwH.NewPart(); SwH.SetDensity(1200);
        double cx = -80, cz = -55;
        // board plate 56 x 56, y -23..-20
        SwH.Sk(SwH.FRONT); SwH.Poly(cx - 28, YP, 0, cx + 28, YP, 0, cx + 28, YP + 3, 0, cx - 28, YP + 3, 0); SwH.EndSk(); SwH.Ext(cz - 28, cz + 28, false);
        // flange strip over the profile for the two bolts x cx-36..cx+36
        SwH.Sk(SwH.FRONT); SwH.Poly(cx - 36, YP, 0, cx + 36, YP, 0, cx + 36, YP + 3, 0, cx - 36, YP + 3, 0); SwH.EndSk(); SwH.Ext(-52.15, -31.85, false);
        // locating legs front/back (no bolts)
        SwH.Sk(SwH.FRONT); SwH.Poly(cx - 28, YP - 8, 0, cx + 28, YP - 8, 0, cx + 28, YP, 0, cx - 28, YP, 0); SwH.EndSk(); SwH.Ext(-31.85, -28.85, false);
        SwH.Sk(SwH.FRONT); SwH.Poly(cx - 28, YP - 8, 0, cx + 28, YP - 8, 0, cx + 28, YP, 0, cx - 28, YP, 0); SwH.EndSk(); SwH.Ext(-55.15, -52.15, false);
        // standoffs Ø6 x 5 for M2.5 (pilot Ø2.1), 46 x 46
        SwH.Sk(SwH.TOP);
        foreach (double dx in new double[] { -23, 23 }) foreach (double dz in new double[] { -23, 23 }) SwH.Circle(cx + dx, 0, cz + dz, 3);
        SwH.EndSk(); SwH.Ext(YP + 3, YP + 8, false);
        SwH.Sk(SwH.TOP);
        foreach (double dx in new double[] { -23, 23 }) foreach (double dz in new double[] { -23, 23 }) SwH.Circle(cx + dx, 0, cz + dz, 1.05);
        SwH.EndSk(); SwH.Ext(YP + 1, YP + 9, true);
        // two M5 bolts into the top slot
        SwH.Sk(SwH.TOP); SwH.Circle(cx - 32, 0, -42, 2.75); SwH.Circle(cx + 32, 0, -42, 2.75); SwH.EndSk(); SwH.Ext(YP - 1, YP + 4, true);
        // lightening window in the middle of the plate (under the board)
        SwH.Sk(SwH.FRONT); SwH.Poly(cx - 15, YP - 1, 0, cx + 15, YP - 1, 0, cx + 15, YP + 4, 0, cx - 15, YP + 4, 0); SwH.EndSk(); SwH.Ext(cz - 22, -56, true);
        SwH.Report("V4托板_v3"); SwH.SavePart(OUT + "V4托板_v3.SLDPRT");
    }

    // ----- bought / reference envelopes -----
    static void Profile()
    {
        SwH.NewPart(); SwH.SetDensity(2700 * 0.42); // 2020 ~0.5 kg/m
        double yc = YP - 10, zc = (PZF + PZB) / 2;
        SwH.Sk(SwH.RIGHT);
        // square with 4 slot grooves (6 wide, 6 deep) drawn as one closed outline; RIGHT plane: (x=0, y, z)
        double h = 10, s = 3, d = 6;
        double[] p = {
            0, yc - h, zc - h,  0, yc - h, zc - s,  0, yc - h + d, zc - s,  0, yc - h + d, zc + s,  0, yc - h, zc + s,
            0, yc - h, zc + h,  0, yc - s, zc + h,  0, yc - s, zc + h - d,  0, yc + s, zc + h - d,  0, yc + s, zc + h,
            0, yc + h, zc + h,  0, yc + h, zc + s,  0, yc + h - d, zc + s,  0, yc + h - d, zc - s,  0, yc + h, zc - s,
            0, yc + h, zc - h,  0, yc + s, zc - h,  0, yc + s, zc - h + d,  0, yc - s, zc - h + d,  0, yc - s, zc - h };
        SwH.Poly(p);
        SwH.EndSk(); SwH.Ext(-150, 150, false);
        SwH.Report("2020型材_300"); SwH.SavePart(OUT + "2020型材_300.SLDPRT");
    }

    static void AS5600Board()
    {
        // local frame: board in XY, chip side +Z; board Z -1.6..0, chip Z 0..1.5, connector on the back at +X edge
        SwH.NewPart(); SwH.SetDensity(1850);
        SwH.Sk(SwH.FRONT); SwH.Circle(0, 0, 0, 17.5); SwH.EndSk(); SwH.Ext(-1.6, 0, false);
        SwH.Sk(SwH.FRONT); SwH.Poly(-2.5, -3, 0, 2.5, -3, 0, 2.5, 3, 0, -2.5, 3, 0); SwH.EndSk(); SwH.Ext(0, 1.5, false);
        SwH.Sk(SwH.FRONT); SwH.Poly(14, -6.5, 0, 20.5, -6.5, 0, 20.5, 6.5, 0, 14, 6.5, 0); SwH.EndSk(); SwH.Ext(-6.6, -1.6, false);
        SwH.Report("AS5600板包络"); SwH.SavePart(OUT + "AS5600板包络.SLDPRT");
    }

    static void V4Board()
    {
        // 50x50 PCB on the tray standoffs; envelope: PCB y -15..-13.4, parts above to -0.4 (470uF cap), below 2 mm
        SwH.NewPart(); SwH.SetDensity(500);
        double cx = -80, cz = -55;
        SwH.Sk(SwH.FRONT); SwH.Poly(cx - 25, -17, 0, cx + 25, -17, 0, cx + 25, -0.4, 0, cx - 25, -0.4, 0); SwH.EndSk(); SwH.Ext(cz - 25, cz + 25, false);
        // keep the standoff zones free below the PCB (corner notches)
        SwH.Sk(SwH.TOP);
        foreach (double dx in new double[] { -23, 23 }) foreach (double dz in new double[] { -23, 23 }) SwH.Circle(cx + dx, 0, cz + dz, 3.2);
        SwH.EndSk(); SwH.Ext(-17.5, -15, true);
        SwH.Report("V4板包络"); SwH.SavePart(OUT + "V4板包络.SLDPRT");
    }

    static void Clamp()
    {
        // G-clamp envelope around the table front edge, centred at x=0 (instances moved to x=+-130)
        SwH.NewPart(); SwH.SetDensity(7850);
        double w = 12;
        // jaw + screw pad on the profile top
        SwH.Sk(SwH.FRONT); SwH.Poly(-w, YP, 0, w, YP, 0, w, YP + 10, 0, -w, YP + 10, 0); SwH.EndSk(); SwH.Ext(-48, -36, false);
        // top bar from the jaw to the front frame
        SwH.Sk(SwH.FRONT); SwH.Poly(-w, YP + 10, 0, w, YP + 10, 0, w, YP + 22, 0, -w, YP + 22, 0); SwH.EndSk(); SwH.Ext(-50, -17, false);
        // front frame in front of the table face (12 mm)
        SwH.Sk(SwH.FRONT); SwH.Poly(-w, -95, 0, w, -95, 0, w, YP + 10, 0, -w, YP + 10, 0); SwH.EndSk(); SwH.Ext(-29, -17, false);
        // bottom bar under the table (table 30 thick: y -73..-43)
        SwH.Sk(SwH.FRONT); SwH.Poly(-w, -95, 0, w, -95, 0, w, -73, 0, -w, -73, 0); SwH.EndSk(); SwH.Ext(-60, -29, false);
        SwH.Report("G字夹包络"); SwH.SavePart(OUT + "G字夹包络.SLDPRT");
    }

    static void Table()
    {
        SwH.NewPart(); SwH.SetDensity(600);
        SwH.Sk(SwH.FRONT); SwH.Poly(-400, -73, 0, 400, -73, 0, 400, -43, 0, -400, -43, 0); SwH.EndSk(); SwH.Ext(-400, PZF, false);
        SwH.Report("桌面_参考"); SwH.SavePart(OUT + "桌面_参考.SLDPRT");
    }

    public static void Run()
    {
        System.IO.Directory.CreateDirectory(OUT);
        Shaft(); BearingRings(); Collar(); Washers(); Cap(); Arm();
        Seat(16.05, 1); Seat(16.20, 2);
        KP08Adapter(); V4Tray(); Profile(); AS5600Board(); V4Board(); Clamp(); Table();
    }
}
