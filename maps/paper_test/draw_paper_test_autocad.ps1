# Draws the paper test floor plan in the running AutoCAD (COM), then saves paper_test.dwg
# (the master) and exports paper_test.dxf for the converter. Claude-written, 2026-11-21.
# Sheet 2.0 x 0.88 m (2026-11-23: fits a 36 in = 914 mm paper roll, 17 mm spare each side; the
# 2.0 m runs along the roll), four 102 x 133 x 175 mm boxes, lines L1..L4, dock, R1..R4.
# Was 2.0 x 1.5 m.
#   powershell -ExecutionPolicy Bypass -File draw_paper_test_autocad.ps1
# AutoCAD must be running with no dialog open. It draws into the active drawing and clears
# its model space first: run it on a new drawing.
$ErrorActionPreference = "Stop"
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$acad = [Runtime.InteropServices.Marshal]::GetActiveObject("AutoCAD.Application")

function Invoke-Retry([scriptblock]$Call) {        # AutoCAD rejects COM calls while busy
    for ($i = 0; $i -lt 30; $i++) {
        try { return ,(& $Call) } catch [System.Runtime.InteropServices.COMException] {   # "," keeps collections whole
            if ($_.Exception.HResult -ne -2147418111) { throw }   # RPC_E_CALL_REJECTED only
            Start-Sleep -Milliseconds 500 }
    }
    throw "AutoCAD stayed busy"
}
function P3([double]$x, [double]$y) { return ,([double[]]@($x, $y, 0.0)) }   # "," keeps it a double[]
function Set-Tag($ent, [string]$app, $code, $value) {
    [int16[]]$t = @(1001, $code)
    [object[]]$v = @($app, $value)
    Invoke-Retry { $ent.SetXData($t, $v) } | Out-Null
}

$doc = Invoke-Retry { $acad.ActiveDocument }
$ms = $null                                          # a collection: read it directly, or
for ($i = 0; $i -lt 30 -and -not $ms; $i++) {        # PowerShell unrolls it in a pipeline
    try { $ms = $doc.ModelSpace } catch { Start-Sleep -Milliseconds 500 }
}
# Start from an empty model space (the script is meant for a new drawing; re-running redraws)
while ($ms.Count -gt 0) { Invoke-Retry { $ms.Item(0).Delete() } }
Invoke-Retry { $doc.SetVariable("INSUNITS", 6) }   # meters ($INSUNITS 6), as the converter requires
foreach ($app in "LINEMARK", "OBJHEIGHT") { Invoke-Retry { $doc.RegisteredApplications.Add($app) } | Out-Null }

$layers = [ordered]@{ BOUNDARY = 4; WALLS = 7; EQUIPMENT = 5; COLUMNS = 8; ROBOT_START = 3;
                      PLANNED_MARKING = 6; REFERENCE_MARKS = 1; ANNOTATION = 7 }
foreach ($name in $layers.Keys) {
    $l = Invoke-Retry { $doc.Layers.Add($name) }
    Invoke-Retry { $l.Color = $layers[$name] }
}
function On($ent, [string]$layer) { Invoke-Retry { $ent.Layer = $layer }; return $ent }

# Sheet outline (BOUNDARY): 2.0 x 0.88 m, origin at the lower-left corner
$pl = Invoke-Retry { $ms.AddLightWeightPolyline([double[]]@(0, 0, 2.0, 0, 2.0, 0.88, 0, 0.88)) }
Invoke-Retry { $pl.Closed = $true }; On $pl "BOUNDARY" | Out-Null

# Boxes (EQUIPMENT): id, centre x, y, size along x, along y, rotation deg; 0.175 m tall
$boxes = @(@("BOX1", 0.17, 0.73, 0.133, 0.102, 20.0), @("BOX2", 1.83, 0.73, 0.133, 0.102, 25.0),
           @("BOX3", 1.85, 0.15, 0.102, 0.133, 0.0),  @("BOX4", 0.17, 0.15, 0.133, 0.102, 0.0))
foreach ($b in $boxes) {
    $id, $cx, $cy, $sx, $sy, $deg = $b
    $c = [math]::Cos($deg * [math]::PI / 180); $s = [math]::Sin($deg * [math]::PI / 180)
    $pts = New-Object System.Collections.Generic.List[double]
    foreach ($d in @(@(-1, -1), @(1, -1), @(1, 1), @(-1, 1))) {
        $dx = $d[0] * $sx / 2; $dy = $d[1] * $sy / 2
        $pts.Add($cx + $c * $dx - $s * $dy); $pts.Add($cy + $s * $dx + $c * $dy)
    }
    $box = Invoke-Retry { $ms.AddLightWeightPolyline($pts.ToArray()) }
    Invoke-Retry { $box.Closed = $true }; On $box "EQUIPMENT" | Out-Null
    Set-Tag $box "LINEMARK" 1000 $id
    Set-Tag $box "OBJHEIGHT" 1040 ([double]0.175)
    $t = Invoke-Retry { $ms.AddText($id, (P3 $cx $cy), 0.03) }
    Invoke-Retry { $t.Alignment = 10; $t.TextAlignmentPoint = (P3 $cx $cy) }   # middle centre
    On $t "ANNOTATION" | Out-Null
}

# Lines to draw (PLANNED_MARKING), pen-tip coordinates
$lines = @(@("L1", 0.45, 0.25, 1.05, 0.25), @("L2", 0.40, 0.65, 0.80, 0.65),
           @("L3", 1.38, 0.26, 1.72, 0.50), @("L4", 1.20, 0.42, 1.20, 0.73))   # L4 moved 2026-11-29, see make_paper_test.py
foreach ($ln in $lines) {
    $e = Invoke-Retry { $ms.AddLine((P3 $ln[1] $ln[2]), (P3 $ln[3] $ln[4])) }
    On $e "PLANNED_MARKING" | Out-Null; Set-Tag $e "LINEMARK" 1000 $ln[0]
}

# Dock (ROBOT_START): circle = position, line = heading +x
$dock = Invoke-Retry { $ms.AddCircle((P3 0.22 0.44), 0.05) }
On $dock "ROBOT_START" | Out-Null; Set-Tag $dock "LINEMARK" 1000 "START"
$hd = Invoke-Retry { $ms.AddLine((P3 0.22 0.44), (P3 0.34 0.44)) }
On $hd "ROBOT_START" | Out-Null; Set-Tag $hd "LINEMARK" 1000 "START_HEADING"

# Reference marks R1..R4 (REFERENCE_MARKS): a point plus a 4 cm cross, 5 cm in from each corner
$marks = @(@("R1", 0.05, 0.05), @("R2", 1.95, 0.05), @("R3", 1.95, 0.83), @("R4", 0.05, 0.83))
foreach ($m in $marks) {
    $p = Invoke-Retry { $ms.AddPoint((P3 $m[1] $m[2])) }
    On $p "REFERENCE_MARKS" | Out-Null; Set-Tag $p "LINEMARK" 1000 $m[0]
    $h = Invoke-Retry { $ms.AddLine((P3 ($m[1] - 0.02) $m[2]), (P3 ($m[1] + 0.02) $m[2])) }
    $v = Invoke-Retry { $ms.AddLine((P3 $m[1] ($m[2] - 0.02)), (P3 $m[1] ($m[2] + 0.02))) }
    On $h "REFERENCE_MARKS" | Out-Null; On $v "REFERENCE_MARKS" | Out-Null
}

Invoke-Retry { $acad.ZoomExtents() }
$dwg = Join-Path $here "paper_test.dwg"
$dxf = Join-Path $here "paper_test.dxf"
Invoke-Retry { $doc.SaveAs($dwg) }                  # the master drawing
Invoke-Retry { $doc.SaveAs($dxf, 61) }              # 61 = acR2018_dxf: the converter's input
# (AutoCAD keeps the DXF as the open document after this; reopen the DWG to edit)
"entities: $(Invoke-Retry { $ms.Count }); saved $dwg and $dxf"
