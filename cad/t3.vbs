Option Explicit
Dim fso, logf
Set fso = CreateObject("Scripting.FileSystemObject")
Set logf = fso.OpenTextFile("D:\MyProg\DOGBOT\cad\t3.log", 2, True)
Sub L(s)
  logf.WriteLine s : logf.Close
  Set logf = fso.OpenTextFile("D:\MyProg\DOGBOT\cad\t3.log", 8, True)
End Sub

Dim sw, doc, skm, fm, fe, mp
Set sw = GetObject("", "SldWorks.Application")
If Err.Number <> 0 Then Set sw = CreateObject("SldWorks.Application")
Err.Clear
Dim tmpl : tmpl = "C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2026\templates\gb_part.prtdot"

' ---------- test A: blind extrude of a stadium ----------
Set doc = sw.NewDocument(tmpl, 0, 0, 0)
Set skm = doc.SketchManager
Set fm = doc.FeatureManager
skm.InsertSketch True
Dim pi : pi = 3.14159265358979
Dim ax, ay, bx, by, r, dx, dy, LL, ux, uy, nx, ny, a0, i, n, a, px, py, prevx, prevy, fx, fy
ax = -0.03829 : ay = -0.00518
bx = -0.01809 : by = -0.06815
r = 0.009
dx = bx - ax : dy = by - ay
LL = Sqr(dx * dx + dy * dy)
ux = dx / LL : uy = dy / LL
nx = -uy : ny = ux
a0 = Atan2(ny, nx)
n = 16
For i = 0 To n
  a = a0 - pi * i / n
  px = bx + r * Cos(a) : py = by + r * Sin(a)
  If i = 0 Then
    fx = px : fy = py
  Else
    skm.CreateLine prevx, prevy, 0, px, py, 0
  End If
  prevx = px : prevy = py
Next
For i = 1 To n
  a = a0 + pi - pi * i / n
  px = ax + r * Cos(a) : py = ay + r * Sin(a)
  skm.CreateLine prevx, prevy, 0, px, py, 0
  prevx = px : prevy = py
Next
skm.CreateLine prevx, prevy, 0, fx, fy, 0
L "A: sketch built"
skm.InsertSketch True
Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, 0.006, 0.006, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)
L "A blind extrude nothing=" & (fe Is Nothing) & " err=" & Err.Number & " " & Err.Description
Err.Clear
doc.EditRebuild3
Set mp = doc.Extension.CreateMassProperty
L "A vol=" & Round(mp.Volume * 1000000000, 2)
sw.CloseDoc doc.GetTitle()

' ---------- test B: same sketch, offset start ----------
Set doc = sw.NewDocument(tmpl, 0, 0, 0)
Set skm = doc.SketchManager
Set fm = doc.FeatureManager
skm.InsertSketch True
skm.CreateCircle 0, 0, 0, 0.02, 0, 0
skm.InsertSketch True
Set fe = fm.FeatureExtrusion2(True, False, False, 3, 0, 0.006, 0.006, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0.01735, 0, False)
L "B offset extrude nothing=" & (fe Is Nothing) & " err=" & Err.Number & " " & Err.Description
Err.Clear
doc.EditRebuild3
Set mp = doc.Extension.CreateMassProperty
L "B vol=" & Round(mp.Volume * 1000000000, 2)
L "B save=" & doc.SaveAs3("D:\MyProg\DOGBOT\cad\?????t3B.SLDPRT", 0, 2)
sw.CloseDoc doc.GetTitle()
L "END"

Function Atan2(y, x)
  If x > 0 Then
    Atan2 = Atn(y / x)
  ElseIf x < 0 Then
    If y >= 0 Then Atan2 = Atn(y / x) + 3.14159265358979 Else Atan2 = Atn(y / x) - 3.14159265358979
  Else
    If y >= 0 Then Atan2 = 1.5707963267949 Else Atan2 = -1.5707963267949
  End If
End Function

