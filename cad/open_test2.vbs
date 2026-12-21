Option Explicit
On Error Resume Next
Dim fso, logf
Set fso = CreateObject("Scripting.FileSystemObject")
Set logf = fso.OpenTextFile("D:\MyProg\DOGBOT\cad\open_test2.log", 2, True)
Sub L(s)
  logf.WriteLine Now & "  " & s
  logf.Close
  Set logf = fso.OpenTextFile("D:\MyProg\DOGBOT\cad\open_test2.log", 8, True)
End Sub

Dim sw, e, w
Set sw = GetObject("", "SldWorks.Application")
If Err.Number <> 0 Then Set sw = CreateObject("SldWorks.Application")
L "app rev=" & sw.RevisionNumber & " err=" & Err.Number
Err.Clear
Dim doc
Set doc = sw.OpenDoc6("D:\MyProg\DOGBOT\cad\test_part.SLDPRT", 1, 1, "", e, w)
L "after opendoc6 err=" & Err.Number & " " & Err.Description & " e=" & e & " w=" & w
Err.Clear
L "doc nothing=" & (doc Is Nothing)
If doc Is Nothing Then
  L "try silent open"
  Set doc = sw.OpenDoc6("D:\MyProg\DOGBOT\cad\test_part.SLDPRT", 1, 2, "", e, w)
  L "silent err=" & Err.Number & " nothing=" & (doc Is Nothing)
End If
If Not (doc Is Nothing) Then
  L "title=" & doc.GetTitle()
  Dim mp
  Set mp = doc.Extension.CreateMassProperty()
  L "vol mm3=" & Round(mp.Volume * 1000000000, 2)
End If
L "done"
