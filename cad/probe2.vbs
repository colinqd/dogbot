On Error Resume Next
Set sw = GetObject("", "SldWorks.Application")
If Err.Number <> 0 Then
  Err.Clear
  Set sw = CreateObject("SldWorks.Application")
End If
WScript.Echo "obj err=" & Err.Number
Err.Clear
v = sw.RevisionNumber
WScript.Echo "rev=[" & v & "] err=" & Err.Number & " " & Err.Description
Err.Clear
Set doc = sw.OpenDoc6("D:\MyProg\DOGBOT\cad\test_part.SLDPRT", 1, 1, "", e, w)
WScript.Echo "open err=" & e & " warn=" & w & " nothing=" & (doc Is Nothing)
If Not (doc Is Nothing) Then
  WScript.Echo "title=" & doc.GetTitle()
  Set mp = doc.Extension.CreateMassProperty()
  WScript.Echo "vol mm3=" & Round(mp.Volume * 1000000000, 2)
  Set f = doc.FirstFeature()
  n = 0
  Do While (Not (f Is Nothing)) And n < 60
    WScript.Echo n & " | " & f.GetTypeName2() & " | " & f.Name
    Set f = f.GetNextFeature()
    n = n + 1
  Loop
End If
