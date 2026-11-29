Attribute VB_Name = "Add_Outboard_Bearing_Support"
' SolidWorks VBA macro for Project_Hubless_Pendulum
' Purpose:
'   Create reference sketch geometry for an outboard bearing support:
'   box-section cantilever bridge + lower triangular brace.
'
' Workflow:
'   1. Open the base part in SolidWorks.
'   2. Save a copy before running this macro.
'   3. Select a side plane or planar side face where the bridge profile should be sketched.
'   4. Run this macro.
'   5. Use the generated sketch as the profile/reference for Boss-Extrude/Rib features.
'
' Notes:
'   This macro intentionally creates robust 2D construction/profile geometry instead of
'   blindly cutting your model. It is safer for an in-progress hand-modeled part.

Option Explicit

Dim swApp As SldWorks.SldWorks
Dim swModel As SldWorks.ModelDoc2
Dim swSketchMgr As SldWorks.SketchManager
Dim swFeatMgr As SldWorks.FeatureManager

Const MM As Double = 0.001

' Main tunable dimensions, in millimeters.
Const OUTBOARD_OFFSET As Double = 60#
Const BRIDGE_HEIGHT As Double = 26#
Const BRIDGE_THICKNESS As Double = 7#
Const BEARING_BLOCK_SIZE As Double = 54#
Const BEARING_CENTER_Z As Double = 72#
Const ROOT_BACKSET As Double = 18#
Const LOWER_BRACE_DROP As Double = 48#

Sub main()
    Set swApp = Application.SldWorks
    Set swModel = swApp.ActiveDoc

    If swModel Is Nothing Then
        MsgBox "Open a SolidWorks part first.", vbExclamation, "Project Hubless Macro"
        Exit Sub
    End If

    If swModel.GetType <> swDocPART Then
        MsgBox "This macro expects an open part document.", vbExclamation, "Project Hubless Macro"
        Exit Sub
    End If

    Set swSketchMgr = swModel.SketchManager
    Set swFeatMgr = swModel.FeatureManager

    If swModel.SelectionManager.GetSelectedObjectCount2(-1) = 0 Then
        MsgBox "Select a side plane or planar side face first, then run the macro again.", vbInformation, "Project Hubless Macro"
        Exit Sub
    End If

    swModel.InsertSketch2 True
    swSketchMgr.AddToDB = True

    DrawOutboardSupportProfile

    swSketchMgr.AddToDB = False
    swModel.InsertSketch2 True

    swModel.ClearSelection2 True
    swModel.ViewZoomtofit2

    MsgBox "Created outboard support reference sketch." & vbCrLf & _
           "Next: use Boss-Extrude/Rib from this sketch, then add large fillets at the root.", _
           vbInformation, "Project Hubless Macro"
End Sub

Private Sub DrawOutboardSupportProfile()
    ' Coordinate convention on selected sketch plane:
    '   X = outward from table edge / cantilever direction
    '   Y = vertical in the sketch.
    '
    ' Origin should be near the clamp top/front corner. If it lands elsewhere,
    ' just edit/move the sketch in SolidWorks after macro creation.

    Dim x0 As Double
    Dim x1 As Double
    Dim yTop As Double
    Dim yBot As Double
    Dim yBearing As Double
    Dim halfBlock As Double
    Dim xRoot As Double
    Dim yBraceRoot As Double

    x0 = 0#
    x1 = OUTBOARD_OFFSET * MM
    yTop = BEARING_CENTER_Z * MM
    yBot = (BEARING_CENTER_Z - BRIDGE_HEIGHT) * MM
    yBearing = BEARING_CENTER_Z * MM
    halfBlock = (BEARING_BLOCK_SIZE / 2#) * MM
    xRoot = -ROOT_BACKSET * MM
    yBraceRoot = (BEARING_CENTER_Z - LOWER_BRACE_DROP) * MM

    ' Box-section bridge side profile.
    Line x0, yTop, x1, yTop
    Line x1, yTop, x1, yBot
    Line x1, yBot, x0, yBot
    Line x0, yBot, x0, yTop

    ' Outboard square bearing block envelope.
    Rect x1 - halfBlock, yBearing - halfBlock, x1 + halfBlock, yBearing + halfBlock

    ' Bearing hole reference circles.
    Circle x1, yBearing, 25# * MM
    Circle x1, yBearing, 17# * MM

    ' Lower triangular brace from outboard bearing tower back into clamp body.
    Line x1 - halfBlock, yBearing - halfBlock, xRoot, yBraceRoot
    Line xRoot, yBraceRoot, x0, yBot

    ' Root gusset hint.
    Line x0, yBot, xRoot, yBraceRoot
    Line xRoot, yBraceRoot, x0, yTop

    ' Add centerline through bearing.
    swSketchMgr.CreateCenterLine x1, yBearing - 35# * MM, 0#, x1, yBearing + 35# * MM, 0#
    swSketchMgr.CreateCenterLine x1 - 35# * MM, yBearing, 0#, x1 + 35# * MM, yBearing, 0#
End Sub

Private Sub Line(ByVal xA As Double, ByVal yA As Double, ByVal xB As Double, ByVal yB As Double)
    swSketchMgr.CreateLine xA, yA, 0#, xB, yB, 0#
End Sub

Private Sub Circle(ByVal x As Double, ByVal y As Double, ByVal r As Double)
    swSketchMgr.CreateCircleByRadius x, y, 0#, r
End Sub

Private Sub Rect(ByVal xA As Double, ByVal yA As Double, ByVal xB As Double, ByVal yB As Double)
    Line xA, yA, xB, yA
    Line xB, yA, xB, yB
    Line xB, yB, xA, yB
    Line xA, yB, xA, yA
End Sub
