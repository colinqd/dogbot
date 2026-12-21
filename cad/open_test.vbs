Option Explicit
Dim fso, logf
Set fso = CreateObject("Scripting.FileSystemObject")
Set logf = fso.OpenTextFile("D:\MyProg\DOGBOT\cad\open_test.log", 2, True)
Sub L(s)
  logf.WriteLine Now & "  " & s
  logf.Close
  Set logf = fso.OpenTextFile("D:\MyProg\DOGBOT\cad\open_test.log", 8, True)
End Sub

Dim sw, e, w
Set sw = GetObject("", "SldWorks.Application")
If Err.Number <> 0 Then Set sw = CreateObject("SldWorks.Application")
L "app rev=" & sw.RevisionNumber
Dim doc
Set doc = sw.OpenDoc6("D:\MyProg\DOGBOT\cad\test_part.SLDPRT", 1, 1, "", e, w)
L "open e=" & e & " w=" & w & " nothing=" & (doc Is Nothing)
If doc Is Nothing Then WScript.Quit 1
L "title=" & doc.GetTitle()
Dim mp
Set mp = doc.Extension.CreateMassProperty()
L "vol mm3=" & Round(mp.Volume * 1000000000, 2)
Dim f, n
Set f = doc.FirstFeature()
n = 0
Do While (Not (f Is Nothing)) And n < 80
  L n & " | " & f.GetTypeName2() & " | " & f.Name
  Set f = f.GetNextFeature()
  n = n + 1
Loop
L "closed=" & sw.CloseDoc(doc.GetTitle())
L "done"
