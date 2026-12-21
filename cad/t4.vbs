Option Explicit
Dim fso, logf
Set fso = CreateObject("Scripting.FileSystemObject")
Set logf = fso.OpenTextFile("D:\MyProg\DOGBOT\cad\t4.log", 2, True)
Sub L(s)
  logf.WriteLine s : logf.Close
  Set logf = fso.OpenTextFile("D:\MyProg\DOGBOT\cad\t4.log", 8, True)
End Sub

Dim sw, doc, skm, fm, fe, mp
Set sw = GetObject("", "SldWorks.Application")
If Err.Number <> 0 Then Set sw = CreateObject("SldWorks.Application")
Err.Clear
Dim tmpl : tmpl = "C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2026\templates\gb_part.prtdot"
Set doc = sw.NewDocument(tmpl, 0, 0, 0)
Set skm = doc.SketchManager
Set fm = doc.FeatureManager

skm.Insert3DSketch True
skm.AddToDB = True
Dim z0 : z0 = 0.0055
Dim r : r = 0.02
Dim n : n = 36
Dim i, a, px, py, prevx, prevy, fx, fy
For i = 0 To n - 1
  a = 2 * 3.14159265358979 * i / n
  px = r * Cos(a) : py = r * Sin(a)
  If i = 0 Then
    fx = px : fy = py
  Else
    skm.CreateLine prevx, prevy, z0, px, py, z0
  End If
  prevx = px : prevy = py
Next
skm.CreateLine prevx, prevy, z0, fx, fy, z0
skm.AddToDB = False
skm.Insert3DSketch True
L "3d sketch done err=" & Err.Number & " " & Err.Description
Err.Clear
Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, 0.006, 0.006, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)
L "extrude3d nothing=" & (fe Is Nothing) & " err=" & Err.Number & " " & Err.Description
Err.Clear
doc.EditRebuild3
Set mp = doc.Extension.CreateMassProperty
L "vol=" & Round(mp.Volume * 1000000000, 2)
L "save=" & doc.SaveAs3("D:\MyProg\DOGBOT\cad\优化版\t4.SLDPRT", 0, 2)
L "END"
