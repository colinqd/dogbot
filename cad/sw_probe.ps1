$ErrorActionPreference = 'Continue'
$log = 'D:\MyProg\DOGBOT\cad\sw_probe.log'
"=== probe start $(Get-Date -Format o) ===" | Out-File -FilePath $log -Encoding utf8

$sw = New-Object -ComObject SldWorks.Application
Start-Sleep -Seconds 3
try { $sw.Visible = $true } catch { "visible failed: $($_.Exception.Message)" | Out-File $log -Append -Encoding utf8 }
"revision=[" + $sw.RevisionNumber + "]" | Out-File $log -Append -Encoding utf8

$part = 'D:\MyProg\DOGBOT\cad\狐狸_原版\小腿骨.SLDPRT'
$err = 0; $warn = 0
$doc = $sw.OpenDoc6($part, 1, 1, '', [ref]$err, [ref]$warn)
"open err=$err warn=$warn doc=" + ($doc -ne $null) | Out-File $log -Append -Encoding utf8
if ($doc -eq $null) { exit }

"title: " + $doc.GetTitle() | Out-File $log -Append -Encoding utf8
"config: " + $doc.ConfigurationManager.ActiveConfiguration.Name | Out-File $log -Append -Encoding utf8

# bodies / mass
$mp = $doc.Extension.CreateMassProperty()
if ($mp) {
  "volume(mm3)= " + [math]::Round($mp.Volume * 1e9, 2) | Out-File $log -Append -Encoding utf8
  "area(mm2)= " + [math]::Round($mp.SurfaceArea * 1e6, 2) | Out-File $log -Append -Encoding utf8
}

$feat = $doc.FirstFeature()
$i = 0
while ($feat -ne $null -and $i -lt 200) {
  $t = $feat.GetTypeName2()
  $n = $feat.Name
  ("{0,-3} {1,-22} {2}" -f $i, $t, $n) | Out-File $log -Append -Encoding utf8
  # dimensions of the feature
  try {
    $dim = $feat.GetFirstDisplayDimension()
    $k = 0
    while ($dim -ne $null -and $k -lt 20) {
      $d = $dim.GetDimension2(0)
      if ($d) {
        ("      DIM {0} = {1} mm  type={2}" -f $d.FullName, [math]::Round($d.SystemValue * 1000, 3), $dim.Type2) | Out-File $log -Append -Encoding utf8
      }
      $dim = $dim.GetNext3()
      $k++
    }
  } catch { }
  $feat = $feat.GetNextFeature()
  $i++
}
"--- sketches ---" | Out-File $log -Append -Encoding utf8
$feat = $doc.FirstFeature()
while ($feat -ne $null) {
  if ($feat.GetTypeName2() -eq 'ProfileFeature' -or $feat.GetTypeName2() -eq 'Sketch') {
    $sk = $feat.GetSpecificFeature2()
    ("SKETCH {0}: segs={1}" -f $feat.Name, $sk.GetSketchSegments().Count) | Out-File $log -Append -Encoding utf8
  }
  $feat = $feat.GetNextFeature()
}
$sw.CloseDoc($doc.GetTitle())
"=== probe end ===" | Out-File $log -Append -Encoding utf8
