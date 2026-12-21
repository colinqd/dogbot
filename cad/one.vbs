Option Explicit
Dim fso, logf
Set fso = CreateObject("Scripting.FileSystemObject")
Set logf = fso.OpenTextFile("D:\MyProg\DOGBOT\cad\one.log", 2, True)
Sub L(s)
  logf.WriteLine s : logf.Close
  Set logf = fso.OpenTextFile("D:\MyProg\DOGBOT\cad\one.log", 8, True)
End Sub
Dim sw, doc, skm, fm, fe, mp
Set sw = CreateObject("SldWorks.Application")
sw.Visible = True
Dim tmpl : tmpl = "C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2026\templates\gb_part.prtdot"
Set doc = sw.NewDocument(tmpl, 0, 0, 0)
L "doc=" & (Not (doc Is Nothing))
Set skm = doc.SketchManager
Set fm = doc.FeatureManager
skm.Insert3DSketch True
skm.AddToDB = True
skm.CreateCircle 0, 0, 0, 0.02, 0, 0
skm.CreateCircle 0, 0, 0, 0.005, 0, 0
skm.AddToDB = False
skm.Insert3DSketch True
L "sketch done"
Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, 0.005, 0.005, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)
L "extrude=" & (Not (fe Is Nothing)) & " err=" & Err.Number
Err.Clear
doc.EditRebuild3
Set mp = doc.Extension.CreateMassProperty
L "vol=" & Round(mp.Volume * 1000000000, 1) & "  (solid 6283, holed 5889)"
L "END"
