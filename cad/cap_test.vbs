' Minimal capability test: can we create a new part, sketch, extrude, and save?
Option Explicit
Dim fso, logf
Set fso = CreateObject("Scripting.FileSystemObject")
Set logf = fso.OpenTextFile("D:\MyProg\DOGBOT\cad\cap_test.log", 2, True)
Sub L(s)
  logf.WriteLine Now & "  " & s
  logf.Close
  Set logf = fso.OpenTextFile("D:\MyProg\DOGBOT\cad\cap_test.log", 8, True)
End Sub

L "start"
Dim sw, errs, warns
Set sw = GetObject("", "SldWorks.Application")
If Err.Number <> 0 Then Set sw = CreateObject("SldWorks.Application")
L "app ok rev=" & sw.RevisionNumber

Dim tmpl
tmpl = "C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2026\templates\gb_part.prtdot"
L "part template=" & tmpl

Dim doc
Set doc = sw.NewDocument(tmpl, 0, 0, 0)
L "newdoc nothing=" & (doc Is Nothing)
If doc Is Nothing Then
  L "trying swDefaultTemplatePart=8 alt"
  WScript.Quit 1
End If
L "title=" & doc.GetTitle()

Dim skm, sk
Set skm = doc.SketchManager
skm.InsertSketch True
L "sketch inserted"
Dim c
Set c = skm.CreateCircle(0, 0, 0, 0.02, 0, 0)
L "circle created=" & (Not (c Is Nothing))
skm.InsertSketch True
L "sketch closed"

Dim fm, fe
Set fm = doc.FeatureManager
Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, 0.005, 0.005, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)
L "extrude=" & (Not (fe Is Nothing))
doc.EditRebuild3
L "rebuild done"
Dim mp
Set mp = doc.Extension.CreateMassProperty()
L "volume mm3=" & Round(mp.Volume * 1000000000, 3)
Dim ok
ok = doc.SaveAs3("D:\MyProg\DOGBOT\cad\cap_test.SLDPRT", 0, 2)
L "save ok=" & ok
sw.CloseDoc doc.GetTitle()
L "done"
logf.Close
