Option Explicit
Dim fso, logf
Set fso = CreateObject("Scripting.FileSystemObject")
Set logf = fso.OpenTextFile("D:\MyProg\DOGBOT\cad\cap_test2.log", 2, True)
Sub L(s)
  logf.WriteLine Now & "  " & s : logf.Close
  Set logf = fso.OpenTextFile("D:\MyProg\DOGBOT\cad\cap_test2.log", 8, True)
End Sub

Dim sw, doc, skm, fm, fe, mp
Set sw = GetObject("", "SldWorks.Application")
If Err.Number <> 0 Then Set sw = CreateObject("SldWorks.Application")
Err.Clear
Dim tmpl : tmpl = "C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2026\templates\gb_part.prtdot"
Set doc = sw.NewDocument(tmpl, 0, 0, 0)
L "newdoc " & (Not (doc Is Nothing))
Set skm = doc.SketchManager
Set fm = doc.FeatureManager
skm.InsertSketch True

Dim i, n, a, a0, r, pi, cx, cy, px, py
pi = 3.14159265358979
Dim c1(1), c2(1)
c1(0) = -0.03829 : c1(1) = -0.00518
c2(0) = -0.01809 : c2(1) = -0.06815
r = 0.009
Dim dx, dy, Lg, ux, uy
dx = c2(0) - c1(0) : dy = c2(1) - c1(1)
Lg = Sqr(dx * dx + dy * dy)
ux = dx / Lg : uy = dy / Lg
Dim nx, ny : nx = -uy : ny = ux
a0 = Atn2(ny, nx)

Dim px1, py1, px2, py2
n = 24
Dim tot : tot = 0
Dim prevx, prevy, firstx, firsty
For i = 0 To n
  a = a0 - pi * i / n
  px = c2(0) + r * Cos(a) : py = c2(1) + r * Sin(a)
  If i = 0 Then
    firstx = px : firsty = py
  Else
    If skm.CreateLine(prevx, prevy, 0, px, py, 0) Is Nothing Then tot = tot + 1
  End If
  prevx = px : prevy = py
Next
For i = 1 To n
  a = a0 + pi - pi * i / n
  px = c1(0) + r * Cos(a) : py = c1(1) + r * Sin(a)
  If skm.CreateLine(prevx, prevy, 0, px, py, 0) Is Nothing Then tot = tot + 1
  prevx = px : prevy = py
Next
skm.CreateLine prevx, prevy, 0, firstx, firsty, 0
L "failed lines=" & tot
Dim sk
Set sk = skm.ActiveSketch
L "activesketch nothing=" & (sk Is Nothing)
If Not (sk Is Nothing) Then L "segments=" & sk.GetSketchSegments().Count
skm.InsertSketch True
L "closed"
Set fe = fm.FeatureExtrusion2(True, False, False, 3, 0, 0.006, 0.006, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0.01735, 0, False)
L "extrude nothing=" & (fe Is Nothing) & " err=" & Err.Number & " " & Err.Description
Err.Clear
doc.EditRebuild3
Set mp = doc.Extension.CreateMassProperty
L "vol=" & Round(mp.Volume * 1000000000, 2)
If Not fso.FolderExists("D:\MyProg\DOGBOT\cad\优化版") Then fso.CreateFolder("D:\MyProg\DOGBOT\cad\优化版")
L "save=" & doc.SaveAs3("D:\MyProg\DOGBOT\cad\优化版\test_coupler.SLDPRT", 0, 2) & " err=" & Err.Number
L "done"

Function Atn2(y, x)
  If x > 0 Then
    Atn2 = Atn(y / x)
  ElseIf x < 0 Then
    Atn2 = Atn(y / x) + 3.14159265358979 * Sgn(y)
  Else
    Atn2 = 1.5707963267949 * Sgn(y)
  End If
End Function
