Option Explicit
On Error Resume Next
Dim fso, logf
Set fso = CreateObject("Scripting.FileSystemObject")
Set logf = fso.OpenTextFile("D:\MyProg\DOGBOT\cad\open_test3.log", 2, True)
Sub L(s)
  logf.WriteLine Now & "  " & s
  logf.Close
  Set logf = fso.OpenTextFile("D:\MyProg\DOGBOT\cad\open_test3.log", 8, True)
End Sub

Dim sw
Set sw = GetObject("", "SldWorks.Application")
If Err.Number <> 0 Then Set sw = CreateObject("SldWorks.Application")
L "app rev=" & sw.RevisionNumber
Err.Clear
Dim e, w, doc
e = CLng(0) : w = CLng(0)
Set doc = sw.OpenDoc6("D:\MyProg\DOGBOT\cad\test_part.SLDPRT", CLng(1), CLng(1), "", e, w)
L "after opendoc6 err=" & Err.Number & " " & Err.Description & " e=" & e & " w=" & w & " nothing=" & (doc Is Nothing)
If doc Is Nothing Then WScript.Quit 1
L "title=" & doc.GetTitle()
Dim mp
Set mp = doc.Extension.CreateMassProperty()
L "vol mm3=" & Round(mp.Volume * 1000000000, 2)
Dim f, n
Set f = doc.FirstFeature()
n = 0
Do While (Not (f Is Nothing)) And n < 100
  L n & " | " & f.GetTypeName2() & " | " & f.Name
  Set f = f.GetNextFeature()
  n = n + 1
Loop
L "done"
