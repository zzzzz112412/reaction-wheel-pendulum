param([string]$job, [string]$out)
$ErrorActionPreference = 'Stop'
$redist = 'D:\SolidWork\SOLIDWORKS\api\redist'
[Reflection.Assembly]::LoadFrom("$redist\SolidWorks.Interop.sldworks.dll") | Out-Null
[Reflection.Assembly]::LoadFrom("$redist\SolidWorks.Interop.swconst.dll") | Out-Null
$dir = Split-Path -Parent $MyInvocation.MyCommand.Path
$src = [IO.File]::ReadAllText("$dir\SwH.cs") + "`n" + [IO.File]::ReadAllText($job)
Add-Type -TypeDefinition $src -ReferencedAssemblies @("$redist\SolidWorks.Interop.sldworks.dll", "$redist\SolidWorks.Interop.swconst.dll", "System.Core") -Language CSharp
try { [Job]::Run() } catch { [SwH]::P("EXCEPTION: " + $_.Exception.ToString()) }
[SwH]::Flush($out)
Get-Content $out -Encoding UTF8
